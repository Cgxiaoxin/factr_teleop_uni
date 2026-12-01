# SPDX-License-Identifier: Apache-2.0
import numpy as np

from teleop_zmq_gateway.protocol import (
    MSG_CMD,
    MSG_HEARTBEAT,
    MSG_STATE,
    MSG_TOPIC,
    TOPIC_MAX_DATA_BYTES,
    decode_cmd,
    decode_heartbeat,
    decode_state,
    decode_topic,
    encode_cmd,
    encode_heartbeat,
    encode_state,
    encode_topic,
)


def test_cmd_roundtrip():
    q = np.linspace(0, 1, 7, dtype=np.float32)
    blob = encode_cmd("left", 123, q, 0.5)
    fr = decode_cmd(blob)
    assert fr.side == "left" and fr.t_ns == 123 and fr.gripper == 0.5
    assert fr.msg_type == MSG_CMD
    np.testing.assert_allclose(fr.q, q)


def test_state_roundtrip():
    pos = np.zeros(7, np.float32)
    blob = encode_state("right", 9, ["j0", "j1", "j2", "j3", "j4", "j5", "j6"], pos)
    fr = decode_state(blob)
    assert fr.side == "right" and fr.t_ns == 9
    assert fr.msg_type == MSG_STATE
    assert list(fr.names) == [f"j{i}" for i in range(7)]
    np.testing.assert_allclose(fr.positions, pos)


def test_heartbeat_roundtrip():
    blob = encode_heartbeat(42)
    fr = decode_heartbeat(blob)
    assert fr.msg_type == MSG_HEARTBEAT and fr.t_ns == 42


def test_topic_roundtrip():
    blob = encode_topic("left", 99, 4, "SYNCED")
    fr = decode_topic(blob)
    assert fr.msg_type == MSG_TOPIC
    assert fr.side == "left" and fr.t_ns == 99 and fr.topic_id == 4
    assert fr.data == "SYNCED"


def test_topic_accepts_multi_kilobyte_payload():
    data = "x" * 2500
    blob = encode_topic("left", 1, 1, data)
    fr = decode_topic(blob)
    assert fr.data == data
    assert len(data.encode("utf-8")) == 2500


def test_topic_rejects_oversized():
    try:
        encode_topic("left", 1, 1, "x" * (TOPIC_MAX_DATA_BYTES + 1))
        assert False, "expected ValueError"
    except ValueError:
        pass


def test_topic_decode_invalid_utf8_raises():
    """decode_topic raises UnicodeDecodeError; gateway nodes catch it."""
    blob = encode_topic("left", 1, 4, "a")
    bad_blob = bytearray(blob)
    bad_blob[-1] = 0xFF
    try:
        decode_topic(bytes(bad_blob))
        assert False, "expected UnicodeDecodeError"
    except UnicodeDecodeError:
        pass