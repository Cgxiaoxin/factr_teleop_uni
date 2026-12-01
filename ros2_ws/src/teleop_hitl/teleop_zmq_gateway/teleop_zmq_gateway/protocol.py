# SPDX-License-Identifier: Apache-2.0
"""Binary framing for teleop_zmq_gateway (v1).

Wire (little-endian)::

    magic[4]="TZG1" | ver:u8 | type:u8 | side:u8 | t_ns:u64
    CMD:       n_q:u8 | q:f32[n_q] | gripper:f32   (n_q must be 7)
    STATE:     n:u8 | positions:f32[n] | names utf-8 joined by '\\0'
    HEARTBEAT: (no body)
    TOPIC:     topic_id:u8 | n:u16 | utf-8[n]  (n max 1024)
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import List, Sequence

import numpy as np

MAGIC = b"TZG1"
VERSION = 1
MSG_CMD = 1
MSG_STATE = 2
MSG_HEARTBEAT = 3
MSG_TOPIC = 4

TOPIC_MAX_DATA_BYTES = 1024

_SIDE_TO_U8 = {"left": 0, "right": 1}
_U8_TO_SIDE = {0: "left", 1: "right"}

_HEADER = struct.Struct("<4sBBBQ")  # magic, ver, type, side, t_ns
_CMD_N = struct.Struct("<B")
_F32 = struct.Struct("<f")
_STATE_N = struct.Struct("<B")
_TOPIC_ID = struct.Struct("<B")
_TOPIC_N = struct.Struct("<H")

CMD_N_Q = 7


@dataclass(frozen=True)
class CmdFrame:
    side: str
    t_ns: int
    q: np.ndarray
    gripper: float
    msg_type: int = MSG_CMD


@dataclass(frozen=True)
class StateFrame:
    side: str
    t_ns: int
    names: List[str]
    positions: np.ndarray
    msg_type: int = MSG_STATE


@dataclass(frozen=True)
class HeartbeatFrame:
    t_ns: int
    side: str = "left"
    msg_type: int = MSG_HEARTBEAT


@dataclass(frozen=True)
class TopicFrame:
    side: str
    t_ns: int
    topic_id: int
    data: str
    msg_type: int = MSG_TOPIC


def _pack_header(msg_type: int, side: str, t_ns: int) -> bytes:
    if side not in _SIDE_TO_U8:
        raise ValueError(f"side must be left|right, got {side!r}")
    return _HEADER.pack(MAGIC, VERSION, int(msg_type), _SIDE_TO_U8[side], int(t_ns))


def _unpack_header(blob: bytes) -> tuple[int, str, int, int]:
    if len(blob) < _HEADER.size:
        raise ValueError("frame too short for header")
    magic, ver, msg_type, side_u8, t_ns = _HEADER.unpack_from(blob, 0)
    if magic != MAGIC:
        raise ValueError(f"bad magic {magic!r}")
    if ver != VERSION:
        raise ValueError(f"unsupported version {ver}")
    if side_u8 not in _U8_TO_SIDE:
        raise ValueError(f"bad side code {side_u8}")
    return msg_type, _U8_TO_SIDE[side_u8], int(t_ns), _HEADER.size


def encode_cmd(side: str, t_ns: int, q: np.ndarray, gripper: float) -> bytes:
    arr = np.asarray(q, dtype=np.float32).reshape(-1)
    if arr.size != CMD_N_Q:
        raise ValueError(f"cmd q must have {CMD_N_Q} elements, got {arr.size}")
    body = _CMD_N.pack(CMD_N_Q) + arr.tobytes(order="C") + _F32.pack(float(gripper))
    return _pack_header(MSG_CMD, side, t_ns) + body


def decode_cmd(blob: bytes) -> CmdFrame:
    msg_type, side, t_ns, off = _unpack_header(blob)
    if msg_type != MSG_CMD:
        raise ValueError(f"expected MSG_CMD, got {msg_type}")
    if len(blob) < off + 1:
        raise ValueError("cmd missing n_q")
    (n_q,) = _CMD_N.unpack_from(blob, off)
    off += 1
    if n_q != CMD_N_Q:
        raise ValueError(f"cmd n_q must be {CMD_N_Q}, got {n_q}")
    nbytes = n_q * 4
    if len(blob) < off + nbytes + 4:
        raise ValueError("cmd truncated")
    q = np.frombuffer(blob, dtype="<f4", count=n_q, offset=off).copy()
    off += nbytes
    (gripper,) = _F32.unpack_from(blob, off)
    return CmdFrame(side=side, t_ns=t_ns, q=q, gripper=float(gripper))


def encode_state(
    side: str, t_ns: int, names: Sequence[str], positions: np.ndarray
) -> bytes:
    pos = np.asarray(positions, dtype=np.float32).reshape(-1)
    name_list = list(names)
    if len(name_list) != pos.size:
        raise ValueError("names length must match positions")
    if pos.size > 255:
        raise ValueError("too many joints for u8 count")
    name_blob = "\0".join(name_list).encode("utf-8")
    body = _STATE_N.pack(pos.size) + pos.tobytes(order="C") + name_blob
    return _pack_header(MSG_STATE, side, t_ns) + body


def decode_state(blob: bytes) -> StateFrame:
    msg_type, side, t_ns, off = _unpack_header(blob)
    if msg_type != MSG_STATE:
        raise ValueError(f"expected MSG_STATE, got {msg_type}")
    if len(blob) < off + 1:
        raise ValueError("state missing n")
    (n,) = _STATE_N.unpack_from(blob, off)
    off += 1
    nbytes = n * 4
    if len(blob) < off + nbytes:
        raise ValueError("state positions truncated")
    positions = np.frombuffer(blob, dtype="<f4", count=n, offset=off).copy()
    off += nbytes
    name_blob = blob[off:]
    if n == 0:
        names: List[str] = []
    else:
        names = name_blob.decode("utf-8").split("\0")
        if len(names) != n:
            raise ValueError(f"expected {n} names, got {len(names)}")
    return StateFrame(side=side, t_ns=t_ns, names=names, positions=positions)


def encode_heartbeat(t_ns: int, side: str = "left") -> bytes:
    return _pack_header(MSG_HEARTBEAT, side, t_ns)


def decode_heartbeat(blob: bytes) -> HeartbeatFrame:
    msg_type, side, t_ns, _off = _unpack_header(blob)
    if msg_type != MSG_HEARTBEAT:
        raise ValueError(f"expected MSG_HEARTBEAT, got {msg_type}")
    return HeartbeatFrame(t_ns=t_ns, side=side)


def encode_topic(side: str, t_ns: int, topic_id: int, data: str) -> bytes:
    payload = data.encode("utf-8")
    if len(payload) > TOPIC_MAX_DATA_BYTES:
        raise ValueError(
            f"topic data utf-8 length must be <= {TOPIC_MAX_DATA_BYTES}, got {len(payload)}"
        )
    if not (0 <= int(topic_id) <= 255):
        raise ValueError(f"topic_id must fit u8, got {topic_id}")
    body = _TOPIC_ID.pack(int(topic_id)) + _TOPIC_N.pack(len(payload)) + payload
    return _pack_header(MSG_TOPIC, side, t_ns) + body


def decode_topic(blob: bytes) -> TopicFrame:
    msg_type, side, t_ns, off = _unpack_header(blob)
    if msg_type != MSG_TOPIC:
        raise ValueError(f"expected MSG_TOPIC, got {msg_type}")
    need = _TOPIC_ID.size + _TOPIC_N.size
    if len(blob) < off + need:
        raise ValueError("topic frame truncated")
    (topic_id,) = _TOPIC_ID.unpack_from(blob, off)
    off += _TOPIC_ID.size
    (n,) = _TOPIC_N.unpack_from(blob, off)
    off += _TOPIC_N.size
    if n > TOPIC_MAX_DATA_BYTES:
        raise ValueError(f"topic n exceeds max {TOPIC_MAX_DATA_BYTES}, got {n}")
    if len(blob) < off + n:
        raise ValueError("topic payload truncated")
    payload = blob[off : off + n]
    text = payload.decode("utf-8")
    return TopicFrame(side=side, t_ns=t_ns, topic_id=int(topic_id), data=text)


def peek_msg_type(blob: bytes) -> int:
    """Return message type without full decode."""
    msg_type, _side, _t_ns, _off = _unpack_header(blob)
    return msg_type
