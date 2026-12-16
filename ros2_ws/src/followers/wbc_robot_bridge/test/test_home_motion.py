# SPDX-License-Identifier: Apache-2.0
import math

import pytest

from wbc_robot_bridge.home_motion import (
    ConvergenceMonitor,
    HomePlan,
    check_within_limits,
    clamp_scale,
    load_home_pose,
    min_jerk,
    plan_duration,
)

Z = (0.0,) * 7
LIMIT = {"left": (math.pi,) * 7, "right": (math.pi,) * 7}


def _write(tmp_path, left, right):
    path = tmp_path / "home.yaml"
    path.write_text(f"home_pose_deg:\n  left: {left}\n  right: {right}\n")
    return str(path)


def test_load_converts_deg_to_rad(tmp_path):
    pose = load_home_pose(_write(tmp_path, [90, 0, 0, 0, 0, 0, -180], [0] * 7))
    assert pose["left"][0] == pytest.approx(math.pi / 2)
    assert pose["left"][6] == pytest.approx(-math.pi)
    assert pose["right"] == Z


@pytest.mark.parametrize("left", [[0] * 6, [0] * 8, "x", [0, 0, 0, 0, 0, 0, "a"]])
def test_load_rejects_bad_shape(tmp_path, left):
    with pytest.raises(ValueError):
        load_home_pose(_write(tmp_path, left, [0] * 7))


def test_load_preset(tmp_path):
    path = tmp_path / "h.yaml"
    path.write_text(
        "home_poses_deg:\n"
        "  left_load:\n    left: [90,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,0]\n"
        "  right_unload:\n    left: [0,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,45]\n"
    )
    assert load_home_pose(str(path), "left_load")["left"][0] == pytest.approx(math.pi / 2)
    assert load_home_pose(str(path), "right_unload")["right"][6] == pytest.approx(math.pi / 4)
    with pytest.raises(ValueError):
        load_home_pose(str(path), "nope")


def test_shipped_presets_valid():
    import pathlib

    cfg = pathlib.Path(__file__).resolve().parents[1] / "config" / "home_pose.yaml"
    for preset in ("left_load", "left_unload", "right_load", "right_unload"):
        pose = load_home_pose(str(cfg), preset)
        assert len(pose["left"]) == len(pose["right"]) == 7


def test_load_requires_section(tmp_path):
    path = tmp_path / "h.yaml"
    path.write_text("other: 1\n")
    with pytest.raises(ValueError):
        load_home_pose(str(path))


def test_limits_check():
    lo = {"left": (-1.0,) * 7, "right": (-1.0,) * 7}
    hi = {"left": (1.0,) * 7, "right": (1.0,) * 7}
    ok = {"left": Z, "right": Z}
    assert check_within_limits(ok, lo, hi) is None
    bad = {"left": Z, "right": (0, 0, 2.0, 0, 0, 0, 0)}
    assert "right joint3" in check_within_limits(bad, lo, hi)


def test_clamp_scale():
    assert clamp_scale(0.5, 0.05, 0.10) == 0.10
    assert clamp_scale(0.01, 0.05, 0.10) == 0.05
    assert clamp_scale(float("nan"), 0.05, 0.10) == 0.05
    assert clamp_scale(0.08, 0.05, 0.10) == 0.08


def test_duration_scales_with_largest_joint_and_speed():
    start = {"left": Z, "right": Z}
    goal = {"left": (1.0, 0, 0, 0, 0, 0, 0), "right": (0, 0, 0, 0, 0, 0, -0.5)}
    d = plan_duration(start, goal, LIMIT, 0.08)
    assert d == pytest.approx(1.875 * 1.0 / (math.pi * 0.08))
    assert plan_duration(start, goal, LIMIT, 0.04) == pytest.approx(2 * d)


def test_duration_has_minimum():
    start = {"left": Z, "right": Z}
    assert plan_duration(start, start, LIMIT, 0.08, min_duration=1.5) == 1.5


def test_plan_peak_speed_within_limit():
    start = {"left": Z, "right": Z}
    goal = {"left": (1.2,) * 7, "right": (-0.7,) * 7}
    scale = 0.08
    plan = HomePlan(start, goal, plan_duration(start, goal, LIMIT, scale))
    dt = 0.004
    peak = 0.0
    prev = plan.sample(0.0)
    t = dt
    while t <= plan.duration:
        cur = plan.sample(t)
        for side in ("left", "right"):
            for a, b in zip(prev[side], cur[side]):
                peak = max(peak, abs(b - a) / dt)
        prev = cur
        t += dt
    assert peak <= math.pi * scale * 1.01


def test_plan_endpoints_and_progress():
    start = {"left": Z, "right": Z}
    goal = {"left": (1.0,) * 7, "right": (-1.0,) * 7}
    plan = HomePlan(start, goal, 4.0)
    assert plan.sample(0.0) == start
    assert plan.sample(4.0)["left"] == pytest.approx(goal["left"])
    assert plan.sample(99.0)["right"] == pytest.approx(goal["right"])
    assert plan.progress(2.0) == pytest.approx(0.5)
    assert plan.timeout() == pytest.approx(9.0)
    assert min_jerk(0.5) == pytest.approx(0.5)


def test_convergence_needs_hold_and_resets_on_excursion():
    goal = {"left": Z, "right": Z}
    near = {"left": (0.02,) + Z[1:], "right": Z}
    far = {"left": (0.05,) + Z[1:], "right": Z}
    mon = ConvergenceMonitor(tol_rad=0.025, hold_s=0.5)
    assert not mon.update(0.0, near, goal)
    assert not mon.update(0.4, near, goal)
    assert mon.update(0.5, near, goal)
    assert not mon.update(0.6, far, goal)
    assert not mon.update(0.7, near, goal)
    assert not mon.update(1.1, near, goal)
    assert mon.update(1.2, near, goal)
