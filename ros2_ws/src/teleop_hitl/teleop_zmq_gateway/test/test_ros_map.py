# SPDX-License-Identifier: Apache-2.0
import pytest

from teleop_zmq_gateway.protocol import TopicFrame
from teleop_zmq_gateway.ros_map import (
    TOPIC_MODE_SWITCH_SYNC,
    TOPIC_MODE_SWITCH_TELEOP,
    TOPIC_SYNC_PROGRESS,
    TOPIC_TELEOP_STATE,
    dispatch_thor_inbound_topic,
    ros_path_to_topic_id,
    topic_id_to_ros_path,
)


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