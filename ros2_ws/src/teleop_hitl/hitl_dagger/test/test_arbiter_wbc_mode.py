from hitl_dagger.wbc_mode_policy import (
    JOINT_DIRECT,
    POLICY_EXEC_BRIDGE_CHUNK,
    POLICY_EXEC_MPC_TRAJECTORY,
    TRAJECTORY,
    desired_control_mode,
    normalize_policy_exec_mode,
    policy_chunk_forward_enabled,
    switch_request_fields,
)


def test_desired_control_mode_autonomous_is_trajectory():
    assert desired_control_mode("AUTONOMOUS") == TRAJECTORY


def test_desired_control_mode_handover_paths_joint_direct():
    for name in ("IDLE", "HANDOVER_SYNC", "HUMAN", "FAULT"):
        assert desired_control_mode(name) == JOINT_DIRECT


def test_desired_control_mode_unknown_returns_none():
    assert desired_control_mode("UNKNOWN") is None


def test_policy_exec_mode_default_and_bridge_chunk():
    assert normalize_policy_exec_mode("bad") == POLICY_EXEC_MPC_TRAJECTORY
    assert not policy_chunk_forward_enabled(POLICY_EXEC_MPC_TRAJECTORY)
    assert policy_chunk_forward_enabled(POLICY_EXEC_BRIDGE_CHUNK)


def test_switch_request_fields_defaults():
    fields = switch_request_fields(TRAJECTORY)
    assert fields == {
        "control_mode": 0,
        "servoing_mode": "impedance",
        "rt_group": "AB",
        "arm": "",
    }