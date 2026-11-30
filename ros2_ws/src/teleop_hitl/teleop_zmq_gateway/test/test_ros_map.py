# SPDX-License-Identifier: Apache-2.0
import numpy as np

from teleop_zmq_gateway.protocol import encode_cmd, decode_cmd
from teleop_zmq_gateway.ros_map import (
    arm_joint_state_to_cmd_parts,
    cmd_to_arm_joint_state,
    cmd_to_gripper_joint_state,
    default_arm_names,
    joint_state_to_state_frame,
    state_frame_to_joint_state,
)


def test_cmd_to_joint_states():
    q = np.linspace(0.1, 0.7, 7, dtype=np.float32)
    fr = decode_cmd(encode_cmd("left", 1_500_000_001, q, 0.25))
    arm = cmd_to_arm_joint_state(fr)
    assert arm.names == default_arm_names("left")
    assert arm.stamp_sec == 1 and arm.stamp_nanosec == 500_000_001
    np.testing.assert_allclose(arm.positions, q)
    grip = cmd_to_gripper_joint_state(fr)
    assert grip.positions == [0.25]


def test_joint_state_state_roundtrip_fields():
    names = default_arm_names("right")
    pos = [0.0] * 7
    sf = joint_state_to_state_frame("right", names, pos, 2, 3)
    js = state_frame_to_joint_state(sf)
    assert js.names == names
    assert js.stamp_sec == 2 and js.stamp_nanosec == 3


def test_arm_joint_state_to_cmd_parts():
    side, t_ns, q, g = arm_joint_state_to_cmd_parts(
        "left", list(range(7)), 0.9, 0, 10
    )
    assert side == "left" and t_ns == 10 and g == 0.9 and q.shape == (7,)
