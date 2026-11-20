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


def test_active_chunk_interpolates_on_tick(ros_context):
    """Bridge samples PreparedChunk on _tick (no ROS msg import required)."""
    import math
    import time

    from wbc_robot_bridge.chunk_interpolator import prepare_chunk

    received: list[JointCommand] = []
    bridge = WbcRobotBridge()
    bridge._mode_ready = True
    bridge._interpolate_chunk = True
    bridge._joint_cmd_pub.publish = received.append  # type: ignore[method-assign]

    h = 8
    dq = 0.05
    left = [0.0] * (h * 7)
    right = [0.0] * (h * 7)
    for i in range(h):
        left[i * 7] = i * dq
    t0 = time.monotonic()
    prepared = prepare_chunk(
        left, right,
        chunk_size=h, dt=1.0 / 30.0,
        minimum_l=(-math.pi,) * 7, maximum_l=(math.pi,) * 7,
        minimum_r=(-math.pi,) * 7, maximum_r=(math.pi,) * 7,
        max_delta=0.2, t0_mono=t0,
    )
    assert prepared is not None
    bridge._active_chunk = prepared
    bridge._tick()
    assert received
    idx = received[-1].name.index("Joint1_L")
    # Shortly after t0, joint1 should still be near 0 and rising on later ticks.
    q0 = received[-1].position[idx]
    time.sleep(1.0 / 30.0)
    bridge._tick()
    q1 = received[-1].position[idx]
    assert q1 > q0
    bridge.destroy_node()
