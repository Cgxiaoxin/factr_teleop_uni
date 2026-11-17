# SPDX-License-Identifier: Apache-2.0
"""Callback-level smoke: relative/absolute paths publish JointCommand payloads."""

from __future__ import annotations

import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from robot_msgs.msg import JointCommand

from wbc_robot_bridge.bridge_node import WbcRobotBridge
from wbc_robot_bridge.naming import LEFT_WBC_JOINTS, RIGHT_WBC_JOINTS


@pytest.fixture
def ros_context():
    rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def test_relative_and_absolute_emit_joint_command(ros_context):
    received: list[JointCommand] = []

    bridge = WbcRobotBridge()
    bridge._mode_ready = True
    bridge._joint_cmd_pub.publish = received.append  # type: ignore[method-assign]

    stamp = bridge.get_clock().now().to_msg()
    feedback = JointState(header=Header(stamp=stamp))
    feedback.name = list(LEFT_WBC_JOINTS) + list(RIGHT_WBC_JOINTS)
    feedback.position = [0.0] * 14
    bridge._on_joint_states(feedback)

    bridge._on_leader_command("left", JointState(header=Header(stamp=stamp), position=[0.0] * 7))
    bridge._on_leader_command(
        "left", JointState(header=Header(stamp=stamp), position=[0.12] + [0.0] * 6)
    )
    bridge._tick()

    assert received, "expected JointCommand from relative teleop path"
    first = received[-1]
    idx = first.name.index("Joint1_L")
    assert first.position[idx] == pytest.approx(0.12, abs=1e-3)

    received.clear()
    bridge._on_absolute_command(
        "right",
        JointState(header=Header(stamp=stamp), position=[0.0, 0.25] + [0.0] * 5),
    )
    bridge._tick()
    assert received, "expected JointCommand from absolute path"
    last = received[-1]
    ridx = last.name.index("Joint2_R")
    assert last.position[ridx] == pytest.approx(0.25, abs=1e-3)

    bridge.destroy_node()
