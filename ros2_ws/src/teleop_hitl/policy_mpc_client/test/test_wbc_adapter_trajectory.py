import numpy as np
import pytest

from policy_mpc_client.trajectory_builder import ARM_NAMES
from policy_mpc_client.wbc_adapter import plan_inference_trajectory, trajectory_dict_to_msg


def test_plan_inference_matches_joint_names_per_point():
    action = np.linspace(0.0, 15.0, 16, dtype=np.float32)
    future = [(1, np.ones(16, np.float32)), (3, np.full(16, 2.0, np.float32))]
    spec = plan_inference_trajectory(action=action, future=future, action_hz=30.0)
    assert spec["source"] == "INFERENCE"
    assert spec["joint_names"] == ARM_NAMES + ["gripper_R"]
    assert len(spec["points"]) == 3
    for point in spec["points"]:
        assert len(point["positions_rad"]) == len(spec["joint_names"])
        assert all(np.isfinite(point["positions_rad"]))


def test_publish_action_future_offset_pattern():
    """Mirror wired set_future_actions + publish consume (pure path)."""
    action = np.zeros(16, np.float32)
    future_queue = [(1, np.zeros(16, np.float32)), (2, np.zeros(16, np.float32))]
    spec = plan_inference_trajectory(action=action, future=future_queue, action_hz=10.0)
    assert spec["points"][0]["time_from_start_s"] == 0.0
    assert abs(spec["points"][1]["time_from_start_s"] - 0.1) < 1e-9
    assert abs(spec["points"][2]["time_from_start_s"] - 0.2) < 1e-9


def test_trajectory_dict_to_msg_without_ros_init():
    pytest.importorskip("builtin_interfaces")
    pytest.importorskip("robot_msgs")
    action = np.zeros(16, np.float32)
    spec = plan_inference_trajectory(action=action, future=[], action_hz=30.0, include_gripper=False)
    msg = trajectory_dict_to_msg(spec)
    assert msg.joint_names == spec["joint_names"]
    assert len(msg.points) == 1
    assert len(msg.points[0].joint_point.positions) == 14