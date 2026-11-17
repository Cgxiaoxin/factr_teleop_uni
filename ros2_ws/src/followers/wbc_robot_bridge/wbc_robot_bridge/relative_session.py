# SPDX-License-Identifier: Apache-2.0
"""Relative teleop session matching teleop_mapping C++ relative formula."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Sequence

from teleop_mapping import JointMapping

N = 7
PI = math.pi


def _finite7(values: Sequence[float]) -> tuple[float, ...]:
    out = tuple(float(v) for v in values)
    if len(out) != N or not all(math.isfinite(x) for x in out):
        raise ValueError("expected 7 finite joint values")
    return out


def unwrap_delta(now: float, prev: float) -> float:
    d = now - prev
    if d > PI:
        d -= 2.0 * PI
    elif d < -PI:
        d += 2.0 * PI
    return d


def apply_relative(
    leader_now: Sequence[float],
    leader_prev: Sequence[float],
    leader_continuous: list[float],
    leader_cont_ref: Sequence[float],
    follower_ref: Sequence[float],
    order: Sequence[int],
    signs: Sequence[float],
) -> tuple[float, ...]:
    """follower[i] = follower_ref[i] + signs[i] * (leader_cont[order[i]] - ref)."""
    leader_now = _finite7(leader_now)
    leader_prev = _finite7(leader_prev)
    for i in range(N):
        leader_continuous[i] += unwrap_delta(leader_now[i], leader_prev[i])
    mapped = [0.0] * N
    for out, (src, sign) in enumerate(zip(order, signs)):
        mapped[out] = follower_ref[out] + float(sign) * (
            leader_continuous[int(src)] - leader_cont_ref[int(src)]
        )
    return tuple(mapped)


def clamp_to_limits(
    target: Sequence[float], minimum: Sequence[float], maximum: Sequence[float]
) -> tuple[float, ...]:
    return tuple(
        min(max(t, lo), hi) for t, lo, hi in zip(_finite7(target), minimum, maximum)
    )


def limit_delta(
    desired: Sequence[float], previous: Sequence[float], max_delta: float
) -> tuple[float, ...]:
    if max_delta <= 0:
        return _finite7(desired)
    out = []
    for d, p in zip(_finite7(desired), _finite7(previous)):
        delta = d - p
        if abs(delta) > max_delta:
            d = p + math.copysign(max_delta, delta)
        out.append(d)
    return tuple(out)


@dataclass
class ArmSession:
    """Per-arm teleop mapping state."""

    order: tuple[int, ...] = tuple(range(N))
    signs: tuple[float, ...] = (1.0,) * N
    offsets: tuple[float, ...] = (0.0,) * N
    mode: str = "relative"  # relative | absolute
    minimum: tuple[float, ...] = (-math.pi,) * N
    maximum: tuple[float, ...] = (math.pi,) * N
    max_delta_per_cycle: float = 0.2
    leader_prev: tuple[float, ...] | None = None
    leader_continuous: list[float] = field(default_factory=lambda: [0.0] * N)
    leader_cont_ref: tuple[float, ...] | None = None
    follower_ref: tuple[float, ...] | None = None
    last_command: tuple[float, ...] | None = None
    _abs_map: JointMapping | None = field(default=None, repr=False)

    def __post_init__(self) -> None:
        self.order = tuple(int(x) for x in self.order)
        self.signs = tuple(float(x) for x in self.signs)
        self.offsets = tuple(float(x) for x in self.offsets)
        self.minimum = _finite7(self.minimum)
        self.maximum = _finite7(self.maximum)
        if self.mode not in ("relative", "absolute"):
            raise ValueError("mode must be relative or absolute")
        self._abs_map = JointMapping(self.order, self.signs, self.offsets)

    def reset(self) -> None:
        self.leader_prev = None
        self.leader_continuous = [0.0] * N
        self.leader_cont_ref = None
        self.follower_ref = None
        self.last_command = None

    def map_leader(
        self, leader: Sequence[float], follower_feedback: Sequence[float] | None
    ) -> tuple[float, ...]:
        leader = _finite7(leader)
        if self.mode == "absolute":
            mapped = self._abs_map.forward(leader)
            if self.last_command is None:
                seed = (
                    _finite7(follower_feedback)
                    if follower_feedback is not None
                    else mapped
                )
                self.last_command = seed
            mapped = clamp_to_limits(mapped, self.minimum, self.maximum)
            mapped = limit_delta(mapped, self.last_command, self.max_delta_per_cycle)
            mapped = clamp_to_limits(mapped, self.minimum, self.maximum)
            self.last_command = mapped
            return mapped

        if follower_feedback is None and self.follower_ref is None:
            raise RuntimeError("relative teleop requires follower feedback to seed")
        if self.follower_ref is None:
            feedback = clamp_to_limits(
                follower_feedback, self.minimum, self.maximum
            )
            self.leader_prev = leader
            self.leader_continuous = list(leader)
            self.leader_cont_ref = leader
            self.follower_ref = feedback
            self.last_command = feedback
            return feedback

        assert self.leader_prev is not None and self.leader_cont_ref is not None
        mapped = apply_relative(
            leader,
            self.leader_prev,
            self.leader_continuous,
            self.leader_cont_ref,
            self.follower_ref,
            self.order,
            self.signs,
        )
        self.leader_prev = leader
        mapped = clamp_to_limits(mapped, self.minimum, self.maximum)
        assert self.last_command is not None
        mapped = limit_delta(mapped, self.last_command, self.max_delta_per_cycle)
        mapped = clamp_to_limits(mapped, self.minimum, self.maximum)
        self.last_command = mapped
        return mapped

    def accept_absolute(self, follower_abs: Sequence[float]) -> tuple[float, ...]:
        """Passthrough absolute follower command (policy path); no leader map."""
        mapped = clamp_to_limits(follower_abs, self.minimum, self.maximum)
        if self.last_command is None:
            self.last_command = mapped
        else:
            mapped = limit_delta(mapped, self.last_command, self.max_delta_per_cycle)
            mapped = clamp_to_limits(mapped, self.minimum, self.maximum)
        self.last_command = mapped
        # Absolute stream owns the command; clear relative refs so teleop re-seeds.
        self.leader_prev = None
        self.leader_cont_ref = None
        self.follower_ref = None
        return mapped
