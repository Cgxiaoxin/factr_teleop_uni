import numpy as np

from policy_mpc_client.trajectory_builder import ARM_NAMES, build_inference_joint_trajectory


def test_trajectory_time_offsets():
    action = np.zeros(16, np.float32)
    future = [(1, np.ones(16, np.float32)), (2, np.full(16, 2.0, np.float32))]
    msg = build_inference_joint_trajectory(
        action=action, future=future, action_hz=30.0, include_gripper=True
    )
    assert msg["source"] == "INFERENCE"
    assert len(msg["joint_names"]) == 15  # 14 joints + gripper_R
    assert msg["points"][0]["time_from_start_s"] == 0.0
    assert abs(msg["points"][1]["time_from_start_s"] - 1 / 30) < 1e-9


def test_arm_names_order():
    assert ARM_NAMES == [f"Joint{i}_{side}" for side in ("L", "R") for i in range(1, 8)]
    assert len(ARM_NAMES) == 14


def test_joint_deg_to_rad():
    action = np.zeros(16, np.float32)
    action[0] = 90.0
    msg = build_inference_joint_trajectory(
        action=action, future=[], action_hz=30.0, include_gripper=False
    )
    assert len(msg["joint_names"]) == 14
    assert abs(msg["points"][0]["positions_rad"][0] - np.pi / 2) < 1e-6


def test_gripper_mapping_appended():
    action = np.zeros(16, np.float32)
    action[15] = 0.5
    msg = build_inference_joint_trajectory(
        action=action, future=[], action_hz=30.0, include_gripper=True
    )
    assert len(msg["points"][0]["positions_rad"]) == 15
    grip = msg["points"][0]["positions_rad"][-1]
    assert 0.0 <= grip <= 1.0