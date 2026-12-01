# SPDX-License-Identifier: Apache-2.0
import numpy as np
import pytest

from teleop_zmq_gateway.protocol import TopicFrame, decode_cmd, encode_cmd
from teleop_zmq_gateway.ros_map import (
    TOPIC_MODE_SWITCH_SYNC,
    TOPIC_MODE_SWITCH_TELEOP,
    TOPIC_SYNC_PROGRESS,
    TOPIC_TELEOP_STATE,
    arm_joint_state_to_cmd_parts,
    choose_publish_stamp_ns,
    choose_state_wire_t_ns,
    cmd_to_arm_joint_state,
    cmd_to_gripper_joint_state,
    default_arm_names,
    dispatch_pc_inbound_mode_topic,
    dispatch_thor_inbound_topic,
    TOPIC_MODE_SWITCH_STOP,
    joint_state_to_state_frame,
    ros_path_to_topic_id,
    state_frame_to_joint_state,
    topic_id_to_ros_path,
)


def test_wire_t_ns_uses_send_clock_not_source_stamp():
    source_stamp_ns = 1_000
    send_ns = 5_000_000_000
    assert choose_state_wire_t_ns(source_stamp_ns, send_ns) == send_ns


def test_publish_stamp_uses_local_now():
    frame_t_ns = 5_000_000_000
    local_now = 5_000_100_000
    assert choose_publish_stamp_ns(frame_t_ns, local_now) == local_now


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


def test_mode_sync_path():
    assert topic_id_to_ros_path(TOPIC_MODE_SWITCH_SYNC, "left") == "/mode/switch_sync"
    assert ros_path_to_topic_id("/mode/switch_sync") == (TOPIC_MODE_SWITCH_SYNC, "left")


def test_sync_progress_path():
    assert topic_id_to_ros_path(5, "right") == "/leader_arm/right/sync_progress"


def test_topic_id_ros_path_roundtrip():
    assert topic_id_to_ros_path(TOPIC_MODE_SWITCH_SYNC, "left") == "/mode/switch_sync"
    assert ros_path_to_topic_id("/mode/switch_sync") == (TOPIC_MODE_SWITCH_SYNC, "left")
    assert topic_id_to_ros_path(TOPIC_SYNC_PROGRESS, "right") == (
        "/leader_arm/right/sync_progress"
    )
    assert ros_path_to_topic_id("/leader_arm/left/sync_progress") == (
        TOPIC_SYNC_PROGRESS,
        "left",
    )


def test_dispatch_thor_inbound_teleop_state():
    frame = TopicFrame(side="left", t_ns=1, topic_id=TOPIC_TELEOP_STATE, data="SYNCED")
    assert dispatch_thor_inbound_topic(frame) == ("/teleop/state", "SYNCED")


def test_dispatch_thor_inbound_sync_progress():
    frame = TopicFrame(
        side="right", t_ns=2, topic_id=TOPIC_SYNC_PROGRESS, data='{"ok":true}'
    )
    assert dispatch_thor_inbound_topic(frame) == (
        "/leader_arm/right/sync_progress",
        '{"ok":true}',
    )


def test_dispatch_pc_inbound_mode_switch_stop():
    frame = TopicFrame(
        side="left", t_ns=1, topic_id=TOPIC_MODE_SWITCH_STOP, data="switch_stop"
    )
    assert dispatch_pc_inbound_mode_topic(frame) == ("/mode/switch_stop", "switch_stop")


def test_dispatch_pc_inbound_rejects_teleop_state():
    frame = TopicFrame(side="left", t_ns=2, topic_id=TOPIC_TELEOP_STATE, data="SYNCED")
    with pytest.raises(ValueError, match="unknown inbound mode"):
        dispatch_pc_inbound_mode_topic(frame)


def test_dispatch_thor_inbound_rejects_mode_ids():
    frame = TopicFrame(
        side="left", t_ns=3, topic_id=TOPIC_MODE_SWITCH_TELEOP, data="switch_teleop"
    )
    with pytest.raises(ValueError, match="unknown inbound"):
        dispatch_thor_inbound_topic(frame)


def test_dispatch_thor_inbound_rejects_unknown_id():
    frame = TopicFrame(side="left", t_ns=4, topic_id=99, data="x")
    with pytest.raises(ValueError, match="unknown inbound"):
        dispatch_thor_inbound_topic(frame)