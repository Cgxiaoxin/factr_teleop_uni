# SPDX-License-Identifier: Apache-2.0
"""Time-based linear interpolation of absolute joint action chunks.

Knots live on a policy time axis (typically hz=30). sample_* is rate-agnostic:
the same (chunk, t0, hz, now) always yields the same q_ref.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

DOF = 7


@dataclass(frozen=True)
class PreparedChunk:
    left: tuple[float, ...]
    right: tuple[float, ...]
    t0_mono: float
    hz: float
    H: int


def sample_arm(
    knots: Sequence[float],
    t0: float,
    hz: float,
    now: float,
    dof: int = DOF,
) -> tuple[float, ...]:
    """Linearly interpolate one arm's flat H*dof knot vector at ``now``."""
    if hz <= 0.0 or not math.isfinite(hz) or not math.isfinite(t0) or not math.isfinite(now):
        raise ValueError("t0/hz/now must be finite; hz > 0")
    n = len(knots)
    if n < dof or n % dof != 0:
        raise ValueError(f"knots length {n} is not a multiple of dof={dof}")
    h = n // dof
    if h == 1:
        return tuple(float(knots[i]) for i in range(dof))

    x = (now - t0) * hz
    if x <= 0.0:
        return tuple(float(knots[i]) for i in range(dof))
    if x >= float(h - 1):
        base = (h - 1) * dof
        return tuple(float(knots[base + i]) for i in range(dof))

    i = int(x)
    f = x - i
    b0 = i * dof
    b1 = (i + 1) * dof
    return tuple(
        (1.0 - f) * float(knots[b0 + j]) + f * float(knots[b1 + j])
        for j in range(dof)
    )


def sample_dual(chunk: PreparedChunk, now: float) -> tuple[tuple[float, ...], tuple[float, ...]]:
    left = sample_arm(chunk.left, chunk.t0_mono, chunk.hz, now)
    right = sample_arm(chunk.right, chunk.t0_mono, chunk.hz, now)
    return left, right


def _clamp_knots(
    knots: Sequence[float],
    minimum: Sequence[float],
    maximum: Sequence[float],
    dof: int,
) -> list[float]:
    h = len(knots) // dof
    out = [0.0] * len(knots)
    for step in range(h):
        base = step * dof
        for j in range(dof):
            v = float(knots[base + j])
            out[base + j] = min(max(v, float(minimum[j])), float(maximum[j]))
    return out


def _adjacent_delta_ok(
    knots: Sequence[float], max_delta: float, dof: int
) -> bool:
    if max_delta <= 0.0:
        return True
    h = len(knots) // dof
    for step in range(h - 1):
        b0 = step * dof
        b1 = (step + 1) * dof
        for j in range(dof):
            if abs(float(knots[b1 + j]) - float(knots[b0 + j])) > max_delta:
                return False
    return True


def prepare_chunk(
    left: Sequence[float],
    right: Sequence[float],
    *,
    chunk_size: int,
    dt: float,
    minimum_l: Sequence[float],
    maximum_l: Sequence[float],
    minimum_r: Sequence[float],
    maximum_r: Sequence[float],
    max_delta: float,
    t0_mono: float,
    dof: int = DOF,
) -> PreparedChunk | None:
    """Clamp hard limits; reject on bad shape / non-finite / oversized step Δ."""
    if chunk_size < 1 or not math.isfinite(dt) or dt <= 0.0:
        return None
    if not math.isfinite(t0_mono):
        return None
    n = chunk_size * dof
    if len(left) != n or len(right) != n:
        return None
    if not all(math.isfinite(float(v)) for v in left):
        return None
    if not all(math.isfinite(float(v)) for v in right):
        return None
    if len(minimum_l) != dof or len(maximum_l) != dof:
        return None
    if len(minimum_r) != dof or len(maximum_r) != dof:
        return None

    left_c = _clamp_knots(left, minimum_l, maximum_l, dof)
    right_c = _clamp_knots(right, minimum_r, maximum_r, dof)
    if not _adjacent_delta_ok(left_c, max_delta, dof):
        return None
    if not _adjacent_delta_ok(right_c, max_delta, dof):
        return None

    return PreparedChunk(
        left=tuple(left_c),
        right=tuple(right_c),
        t0_mono=float(t0_mono),
        hz=1.0 / float(dt),
        H=int(chunk_size),
    )
