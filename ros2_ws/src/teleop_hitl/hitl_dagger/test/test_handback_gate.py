import math

from hitl_dagger.handback_gate import DEFAULT_THRESHOLD_RAD, evaluate_handback

_NAMES = ["Joint1_R", "Joint2_R"]
_INTENTION = [0.0, 0.0]


def test_missing_intention_not_ready():
    out = evaluate_handback(["Joint1_R"], [0.0], None, None)
    assert out["ready"] is False
    assert out["reason"] == "no_policy_intention"
    assert out["joints"] == []


def test_missing_intention_empty_names():
    out = evaluate_handback(["Joint1_R"], [0.0], [], [])
    assert out["ready"] is False
    assert out["reason"] == "no_policy_intention"


def test_threshold_boundary_not_over_at_exact_limit():
    t = DEFAULT_THRESHOLD_RAD
    out = evaluate_handback(
        _NAMES,
        [t, 0.0],
        _NAMES,
        [0.0, 0.0],
        threshold_rad=t,
    )
    assert out["ready"] is True
    assert out["joints"][0]["over"] is False
    assert abs(out["joints"][0]["err_rad"] - t) < 1e-12


def test_threshold_boundary_over_just_above():
    t = DEFAULT_THRESHOLD_RAD
    eps = 1e-6
    out = evaluate_handback(
        _NAMES,
        [t + eps, 0.0],
        _NAMES,
        [0.0, 0.0],
        threshold_rad=t,
    )
    assert out["ready"] is False
    assert out["joints"][0]["over"] is True


def test_primary_error_cmd_minus_intention():
    out = evaluate_handback(
        _NAMES,
        [0.5, -0.1],
        _NAMES,
        [0.2, -0.1],
    )
    assert out["ready"] is False
    assert abs(out["joints"][0]["err_rad"] - 0.3) < 1e-12
    assert out["max_abs_err"] == 0.3


def test_tracking_ok_false_does_not_force_ready_false():
    t = math.radians(1.0)
    out = evaluate_handback(
        _NAMES,
        [0.0, 0.0],
        _NAMES,
        [0.0, 0.0],
        follower_names=_NAMES,
        follower_pos=[0.5, 0.0],
        threshold_rad=math.radians(10),
        tracking_threshold_rad=t,
    )
    assert out["ready"] is True
    assert out["tracking_ok"] is False