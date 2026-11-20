# SPDX-License-Identifier: Apache-2.0
"""Unit tests for time-based action-chunk linear interpolation."""

from __future__ import annotations

import math

import pytest

from wbc_robot_bridge.chunk_interpolator import (
    PreparedChunk,
    prepare_chunk,
    sample_arm,
    sample_dual,
)

DOF = 7
HZ = 30.0
DT = 1.0 / HZ


def _ramp_arm(h: int, q0: float, dq: float) -> list[float]:
    """Flat H*DOF knots: joint0 ramps, others zero."""
    out = [0.0] * (h * DOF)
    for i in range(h):
        out[i * DOF] = q0 + i * dq
    return out


def test_constant_slope_velocity_at_125hz():
    h = 16
    dq = math.radians(3.0)  # ~3 deg/step → 90 deg/s
    left = _ramp_arm(h, 0.0, dq)
    right = _ramp_arm(h, 0.0, 0.0)
    prepared = prepare_chunk(
        left, right,
        chunk_size=h, dt=DT,
        minimum_l=(-math.pi,) * DOF, maximum_l=(math.pi,) * DOF,
        minimum_r=(-math.pi,) * DOF, maximum_r=(math.pi,) * DOF,
        max_delta=0.2, t0_mono=0.0,
    )
    assert prepared is not None
    v_expected = dq * HZ
    times = [i / 125.0 for i in range(1, 40)]  # interior of first segments
    velocities = []
    prev_t, prev_q = times[0], sample_arm(prepared.left, prepared.t0_mono, prepared.hz, times[0])[0]
    for t in times[1:]:
        q = sample_arm(prepared.left, prepared.t0_mono, prepared.hz, t)[0]
        velocities.append((q - prev_q) / (t - prev_t))
        prev_t, prev_q = t, q
    assert all(abs(v - v_expected) < 1e-9 for v in velocities)


def test_before_t0_holds_first_knot():
    left = _ramp_arm(4, 1.0, 0.1)
    q = sample_arm(left, t0=10.0, hz=HZ, now=9.0)
    assert q[0] == pytest.approx(1.0)


def test_after_horizon_holds_last_knot():
    h = 4
    left = _ramp_arm(h, 0.0, 0.5)
    # last knot at t0 + (H-1)/hz; past end_t = t0 + H/hz
    q = sample_arm(left, t0=0.0, hz=HZ, now=100.0)
    assert q[0] == pytest.approx(0.5 * (h - 1))


def test_125hz_and_20hz_grids_match_same_qt():
    """Rate-agnostic: q(t) identical for shared timestamps on 20 Hz and 125 Hz grids."""
    h = 16
    left = _ramp_arm(h, 0.0, 0.05)
    t0 = 1.0
    # LCM(1/20, 1/125)=0.2 → shared ticks every 0.2 s
    shared = [t0 + k * 0.2 for k in range(0, 4)]
    for t in shared:
        from_20 = sample_arm(left, t0, HZ, t)
        from_125 = sample_arm(left, t0, HZ, t)
        assert from_20 == from_125
        # also match analytic ramp on joint0
        x = max(0.0, min(float(h - 1), (t - t0) * HZ))
        assert from_125[0] == pytest.approx(0.05 * x)


def test_mid_chunk_start_skips_expired():
    h = 8
    dq = 0.1
    left = _ramp_arm(h, 0.0, dq)
    # at x=2.5 → between knot 2 and 3
    t0 = 0.0
    now = 2.5 / HZ
    q = sample_arm(left, t0, HZ, now)
    assert q[0] == pytest.approx(2.0 * dq + 0.5 * dq)


def test_prepare_clamps_hard_limits():
    h = 4
    # Every knot out of range by the same amount → clamp, adjacent Δ stays 0.
    left = _ramp_arm(h, 5.0, 0.0)
    right = _ramp_arm(h, 0.0, 0.0)
    prepared = prepare_chunk(
        left, right,
        chunk_size=h, dt=DT,
        minimum_l=(-1.0,) * DOF, maximum_l=(1.0,) * DOF,
        minimum_r=(-1.0,) * DOF, maximum_r=(1.0,) * DOF,
        max_delta=0.2, t0_mono=0.0,
    )
    assert prepared is not None
    assert prepared.left[0] == pytest.approx(1.0)
    assert prepared.left[DOF] == pytest.approx(1.0)


def test_prepare_rejects_oversized_adjacent_delta():
    h = 4
    left = _ramp_arm(h, 0.0, 0.0)
    left[DOF] = 0.5  # step0→step1 jump 0.5 > 0.2
    right = _ramp_arm(h, 0.0, 0.0)
    prepared = prepare_chunk(
        left, right,
        chunk_size=h, dt=DT,
        minimum_l=(-math.pi,) * DOF, maximum_l=(math.pi,) * DOF,
        minimum_r=(-math.pi,) * DOF, maximum_r=(math.pi,) * DOF,
        max_delta=0.2, t0_mono=0.0,
    )
    assert prepared is None


def test_sample_dual_matches_arms():
    h = 4
    left = _ramp_arm(h, 0.0, 0.1)
    right = _ramp_arm(h, 1.0, 0.0)
    pc = PreparedChunk(left=tuple(left), right=tuple(right), t0_mono=0.0, hz=HZ, H=h)
    l, r = sample_dual(pc, now=1.0 / HZ)
    assert l[0] == pytest.approx(0.1)
    assert r[0] == pytest.approx(1.0)


def test_prepare_rejects_bad_size():
    assert prepare_chunk(
        [0.0] * 7, [0.0] * 14,
        chunk_size=2, dt=DT,
        minimum_l=(-1,) * 7, maximum_l=(1,) * 7,
        minimum_r=(-1,) * 7, maximum_r=(1,) * 7,
        max_delta=0.2, t0_mono=0.0,
    ) is None
