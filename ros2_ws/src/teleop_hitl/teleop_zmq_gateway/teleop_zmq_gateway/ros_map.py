# SPDX-License-Identifier: Apache-2.0
"""Pure JointState ↔ ZMQ frame mappers (no rclpy) + MSG_TOPIC id table."""

from __future__ import annotations

import re
from dataclasses import dataclass
from typing import List, Optional, Sequence

import numpy as np

from teleop_zmq_gateway.protocol import CMD_N_Q, CmdFrame, StateFrame, TopicFrame

# Direction convention (MSG_TOPIC ids):
#   Thor→PC: ids 1–3 (mode switch commands)
#   PC→Thor: ids 4–5 (teleop state, sync progress)

TOPIC_MODE_SWITCH_SYNC = 1  # /mode/switch_sync
TOPIC_MODE_SWITCH_TELEOP = 2  # /mode/switch_teleop
TOPIC_MODE_SWITCH_STOP = 3  # /mode/switch_stop
TOPIC_TELEOP_STATE = 4  # /teleop/state
TOPIC_SYNC_PROGRESS = 5  # /leader_arm/{side}/sync_progress (side有效)

THOR_INBOUND_TOPIC_IDS = frozenset({TOPIC_TELEOP_STATE, TOPIC_SYNC_PROGRESS})
THOR_OUTBOUND_TOPIC_IDS = frozenset(
    {TOPIC_MODE_SWITCH_SYNC, TOPIC_MODE_SWITCH_TELEOP, TOPIC_MODE_SWITCH_STOP}
)

_MODE_ID_TO_PATH: dict[int, str] = {
    TOPIC_MODE_SWITCH_SYNC: "/mode/switch_sync",
    TOPIC_MODE_SWITCH_TELEOP: "/mode/switch_teleop",
    TOPIC_MODE_SWITCH_STOP: "/mode/switch_stop",
}

_PATH_TO_ID_SIDE: dict[str, tuple[int, str]] = {
    "/mode/switch_sync": (TOPIC_MODE_SWITCH_SYNC, "left"),
    "/mode/switch_teleop": (TOPIC_MODE_SWITCH_TELEOP, "left"),
    "/mode/switch_stop": (TOPIC_MODE_SWITCH_STOP, "left"),
    "/teleop/state": (TOPIC_TELEOP_STATE, "left"),
}

_SYNC_PROGRESS_RE = re.compile(r"^/leader_arm/(left|right)/sync_progress$")


def topic_id_to_ros_path(topic_id: int, side: str) -> str:
    if topic_id in _MODE_ID_TO_PATH:
        return _MODE_ID_TO_PATH[topic_id]
    if topic_id == TOPIC_TELEOP_STATE:
        return "/teleop/state"
    if topic_id == TOPIC_SYNC_PROGRESS:
        if side not in ("left", "right"):
            raise ValueError(f"side must be left|right for sync_progress, got {side!r}")
        return f"/leader_arm/{side}/sync_progress"
    raise ValueError(f"unknown topic_id {topic_id}")


def ros_path_to_topic_id(path: str) -> tuple[int, str]:
    hit = _PATH_TO_ID_SIDE.get(path)
    if hit is not None:
        return hit
    m = _SYNC_PROGRESS_RE.match(path)
    if m is not None:
        return TOPIC_SYNC_PROGRESS, m.group(1)
    raise ValueError(f"unknown ros topic path {path!r}")


def dispatch_thor_inbound_topic(frame: TopicFrame) -> tuple[str, str]:
    """PC→Thor: map MSG_TOPIC frame to (ros_path, payload data)."""
    if frame.topic_id not in THOR_INBOUND_TOPIC_IDS:
        raise ValueError(f"unknown inbound topic_id {frame.topic_id}")
    return topic_id_to_ros_path(frame.topic_id, frame.side), frame.data


def dispatch_pc_inbound_mode_topic(frame: TopicFrame) -> tuple[str, str]:
    """Thor→PC: map MSG_TOPIC mode frame to (ros_path, payload data)."""
    if frame.topic_id not in THOR_OUTBOUND_TOPIC_IDS:
        raise ValueError(f"unknown inbound mode topic_id {frame.topic_id}")
    return topic_id_to_ros_path(frame.topic_id, frame.side), frame.data


def default_arm_names(side: str) -> List[str]:
    prefix = "l" if side == "left" else "r"
    return [f"{prefix}_j{i}" for i in range(1, 8)]


@dataclass(frozen=True)
class JointStateView:
    """Minimal JointState fields used by the gateway."""

    names: List[str]
    positions: List[float]
    stamp_sec: int
    stamp_nanosec: int


def ns_to_stamp(t_ns: int) -> tuple[int, int]:
    t_ns = int(t_ns)
    return t_ns // 1_000_000_000, t_ns % 1_000_000_000


def stamp_to_ns(stamp_sec: int, stamp_nanosec: int) -> int:
    return int(stamp_sec) * 1_000_000_000 + int(stamp_nanosec)


def choose_state_wire_t_ns(source_stamp_ns: int, send_ns: int) -> int:
    """ZMQ STATE header age is transport age; ignore source controller stamp."""
    del source_stamp_ns
    return int(send_ns)


def choose_publish_stamp_ns(frame_t_ns: int, local_now_ns: int) -> int:
    """PC leader freshness uses local ROS/wall stamp, not Thor stamp."""
    del frame_t_ns
    return int(local_now_ns)


def cmd_to_arm_joint_state(
    frame: CmdFrame, names: Optional[Sequence[str]] = None
) -> JointStateView:
    if frame.q.size != CMD_N_Q:
        raise ValueError(f"arm q must be {CMD_N_Q}")
    use_names = list(names) if names is not None else default_arm_names(frame.side)
    if len(use_names) != CMD_N_Q:
        raise ValueError("names must have length 7")
    sec, nsec = ns_to_stamp(frame.t_ns)
    return JointStateView(
        names=use_names,
        positions=[float(x) for x in frame.q.tolist()],
        stamp_sec=sec,
        stamp_nanosec=nsec,
    )


def cmd_to_gripper_joint_state(frame: CmdFrame) -> JointStateView:
    sec, nsec = ns_to_stamp(frame.t_ns)
    return JointStateView(
        names=[],
        positions=[float(frame.gripper)],
        stamp_sec=sec,
        stamp_nanosec=nsec,
    )


def joint_state_to_state_frame(
    side: str,
    names: Sequence[str],
    positions: Sequence[float],
    stamp_sec: int,
    stamp_nanosec: int,
) -> StateFrame:
    pos = np.asarray(positions, dtype=np.float32).reshape(-1)
    name_list = list(names) if names else default_arm_names(side)[: pos.size]
    if len(name_list) != pos.size:
        # Prefer positions length; pad/truncate names to match.
        defaults = default_arm_names(side)
        if pos.size <= len(defaults):
            name_list = list(defaults[: pos.size])
        else:
            name_list = [f"j{i}" for i in range(pos.size)]
    return StateFrame(
        side=side,
        t_ns=stamp_to_ns(stamp_sec, stamp_nanosec),
        names=name_list,
        positions=pos,
    )


def state_frame_to_joint_state(frame: StateFrame) -> JointStateView:
    sec, nsec = ns_to_stamp(frame.t_ns)
    return JointStateView(
        names=list(frame.names),
        positions=[float(x) for x in frame.positions.tolist()],
        stamp_sec=sec,
        stamp_nanosec=nsec,
    )


def arm_joint_state_to_cmd_parts(
    side: str,
    positions: Sequence[float],
    gripper: float,
    stamp_sec: int,
    stamp_nanosec: int,
) -> tuple[str, int, np.ndarray, float]:
    """Pack leader arm+gripper samples into encode_cmd arguments."""
    q = np.asarray(positions, dtype=np.float32).reshape(-1)
    if q.size != CMD_N_Q:
        raise ValueError(f"arm command must have {CMD_N_Q} positions, got {q.size}")
    return side, stamp_to_ns(stamp_sec, stamp_nanosec), q, float(gripper)