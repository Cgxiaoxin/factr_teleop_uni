"""Pure RTC client steps: ZMQ framing, ModeGate hooks, chunk apply.

ROS subscriptions and ``WbcAdapter`` live in ``client_main``. This module stays
importable without rclpy so the gate behavior can be unit-tested.
"""

from __future__ import annotations

import logging
import queue
import threading
import time
import uuid
from typing import Any

import numpy as np

from policy_mpc_client.action_buffer import ActionBuffer
from policy_mpc_client.action_history import ExecutedActionHistory
from policy_mpc_client.mode_gate import ModeGate
from policy_mpc_client.protocol import (
    ACTION_DIM,
    PROTOCOL_VERSION,
    STATE_DIM,
    float32_bytes,
    json_bytes,
    parse_float32,
    parse_json,
)
from policy_mpc_client.trajectory_builder import ARM_NAMES, policy_gripper_to_opening
from policy_mpc_client.units import (
    ACTION_GRIPPER_UNIT,
    POLICY_ARM_UNIT,
    STATE_GRIPPER_UNIT,
    policy_actions_to_robot,
    robot_state_to_policy,
    rtc_prefix_to_policy,
)

LOGGER = logging.getLogger("policy_mpc_client.loop")


class AsyncDealer:
    """Own the DEALER socket in one thread; the control loop only exchanges frames."""

    def __init__(self, server: str, timeout_ms: int) -> None:
        self.server = server
        self.timeout_ms = timeout_ms
        self.outgoing: queue.Queue[list[bytes]] = queue.Queue(maxsize=1)
        self.incoming: queue.Queue[list[bytes] | BaseException] = queue.Queue()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, name="zmq-dealer", daemon=True)
        self.started = False

    def start(self) -> None:
        self.thread.start()
        self.started = True

    def send_latest(self, frames: list[bytes]) -> list[bytes] | None:
        try:
            replaced = self.outgoing.get_nowait()
        except queue.Empty:
            replaced = None
        self.outgoing.put_nowait(frames)
        return replaced

    def _run(self) -> None:
        import zmq

        context = zmq.Context()
        socket = context.socket(zmq.DEALER)
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt(zmq.IDENTITY, f"policy-mpc-{uuid.uuid4()}".encode())
        socket.connect(self.server)
        poller = zmq.Poller()
        poller.register(socket, zmq.POLLIN)
        try:
            while not self.stop_event.is_set():
                newest: list[bytes] | None = None
                while True:
                    try:
                        newest = self.outgoing.get_nowait()
                    except queue.Empty:
                        break
                if newest is not None:
                    socket.send_multipart(newest)
                if socket in dict(poller.poll(timeout=5)):
                    self.incoming.put(socket.recv_multipart())
        except BaseException as exc:
            self.incoming.put(exc)
        finally:
            socket.close()
            context.term()

    def close(self) -> None:
        self.stop_event.set()
        if self.started:
            self.thread.join(timeout=max(1.0, self.timeout_ms / 1000))


def acknowledge_response(
    pending_requests: dict[str, float],
    request_id: str,
) -> tuple[float | None, int]:
    """Retire a response and any older requests it has superseded."""
    responded_at = pending_requests.pop(request_id, None)
    if responded_at is None:
        return None, 0
    superseded = [
        pending_id
        for pending_id, sent_at in pending_requests.items()
        if sent_at <= responded_at
    ]
    for pending_id in superseded:
        pending_requests.pop(pending_id, None)
    return responded_at, len(superseded)


def observation_request_allowed(
    gate: ModeGate,
    *,
    ready: bool,
    request_due: bool,
    pending: int,
    max_pending: int,
    history_advanced: bool,
    must_go: bool,
    queue_len: int,
    observation_timestep: int,
    last_sent_timestep: int,
) -> bool:
    """Wired send predicate; gated when mode disallows policy requests."""
    if not gate.requests_allowed():
        return False
    return (
        ready
        and request_due
        and pending < max_pending
        and (history_advanced or (must_go and queue_len == 0))
        and (must_go or observation_timestep > last_sent_timestep)
    )


def accept_chunk(
    gate: ModeGate,
    actions: ActionBuffer,
    policy_chunk: np.ndarray,
    start_timestep: int,
    action_stride: int,
    *,
    zero_left_gripper: bool = True,
) -> tuple[int, int, str]:
    """Merge a policy chunk only while apply is allowed. Otherwise drop it."""
    if not gate.apply_allowed():
        return 0, 0, "dropped"
    chunk = policy_actions_to_robot(policy_chunk)
    if zero_left_gripper:
        chunk[:, 14] = 0.0
    accepted, stale = actions.merge(chunk, int(start_timestep), int(action_stride))
    return accepted, stale, "merged"


def intention_from_policy_chunk(
    policy_chunk: np.ndarray,
    *,
    zero_left_gripper: bool = True,
) -> tuple[list[str], list[float]]:
    """Follower joint names + positions (rad) from the first action in a policy chunk."""
    chunk = policy_actions_to_robot(policy_chunk)
    if chunk.ndim != 2 or chunk.shape[0] < 1:
        raise ValueError("policy chunk must contain at least one action")
    action = chunk[0].copy()
    if zero_left_gripper:
        action[14] = 0.0
    positions = np.deg2rad(action[:14]).tolist()
    positions.append(policy_gripper_to_opening(float(action[15])))
    return ARM_NAMES + ["gripper_R"], positions


def publish_policy_intention_from_chunk(
    publisher: Any,
    policy_chunk: np.ndarray,
    *,
    zero_left_gripper: bool = True,
) -> tuple[list[str], list[float]]:
    """Publish ``/skye/policy_intention`` when a new policy chunk arrives."""
    names, positions = intention_from_policy_chunk(
        policy_chunk, zero_left_gripper=zero_left_gripper
    )
    publisher.publish_policy_intention(names, positions)
    return names, positions


def consume_mode_edge(gate: ModeGate, actions: ActionBuffer, publisher: Any, *, hold_on_clear: bool) -> bool:
    """On leave-AUTONOMOUS, clear the RTC queue once and optionally hold."""
    if not gate.should_clear_buffer():
        return False
    last = actions.latest_executed
    actions.reset_phase(last_completed_timestep=last)
    if hold_on_clear and publisher is not None:
        publisher.hold(timeout=1.0)
    return True


def project_arm_jump(action: np.ndarray, reference: np.ndarray, hard_deg: float) -> np.ndarray:
    """Scale a bimanual joint step so its largest component stays within ``hard_deg``."""
    command = np.asarray(action, dtype=np.float32).copy()
    ref = np.asarray(reference, dtype=np.float64)
    if command.shape != (ACTION_DIM,) or ref.shape != (ACTION_DIM,):
        raise ValueError("arm-jump projection expects 16D action and reference")
    if not np.isfinite(command).all():
        raise ValueError("action contains NaN or infinity")
    delta = command[:14].astype(np.float64) - ref[:14]
    max_jump = float(np.max(np.abs(delta))) if delta.size else 0.0
    if hard_deg > 0.0 and max_jump > hard_deg:
        command[:14] = (ref[:14] + delta * (hard_deg / max_jump)).astype(np.float32)
    command[14:16] = np.clip(command[14:16], 0.0, 0.9)
    return command


def apply_next(
    gate: ModeGate,
    actions: ActionBuffer,
    publisher: Any,
    *,
    future_horizon: int,
    project=None,
) -> np.ndarray | None:
    """Pop and publish one setpoint only while apply is allowed."""
    if not gate.apply_allowed():
        return None
    nxt = actions.pop_next()
    if nxt is None:
        return None
    _timestep, action = nxt
    command = action if project is None else project(action)
    publisher.set_future_actions(actions.snapshot_future_actions(horizon=future_horizon))
    publisher.publish_action(command, {0, 1})
    return command


def decode_action_chunk(
    meta: dict[str, Any],
    payload: bytes,
    *,
    model_action_hz: float,
    arm_unit: str = POLICY_ARM_UNIT,
    gripper_unit: str = ACTION_GRIPPER_UNIT,
) -> np.ndarray:
    if meta.get("type") != "action_chunk":
        raise RuntimeError(f"invalid server response type={meta.get('type')!r}")
    action_dt_ns = int(meta.get("action_dt_ns", 0))
    if action_dt_ns <= 0:
        raise RuntimeError("policy server response is missing a valid action_dt_ns")
    server_action_hz = 1e9 / action_dt_ns
    if not np.isclose(server_action_hz, model_action_hz, rtol=0.01):
        raise RuntimeError(
            "policy/server action frequency does not match --model-action-hz: "
            f"server={server_action_hz:.3f} Hz, configured={model_action_hz:.3f} Hz"
        )
    action_meta = meta["actions"]
    if action_meta.get("arm_unit") != arm_unit:
        raise RuntimeError(
            f"policy server action arm_unit must be {arm_unit!r}, got {action_meta.get('arm_unit')!r}"
        )
    if action_meta.get("gripper_unit") != gripper_unit:
        raise RuntimeError(
            "policy server action gripper_unit must be "
            f"{gripper_unit!r}, got {action_meta.get('gripper_unit')!r}"
        )
    return parse_float32(payload, action_meta["shape"], expected_last_dim=ACTION_DIM)


def build_observation_frames(
    *,
    state_robot: np.ndarray,
    history: ExecutedActionHistory,
    actions: ActionBuffer,
    images: list[tuple[str, bytes, int, int]],
    timestep: int,
    must_go: bool,
    task: str,
    episode_id: str,
    rtc_action_horizon: int,
    rtc_max_prefix: int,
    arm_unit: str = POLICY_ARM_UNIT,
    state_gripper_unit: str = STATE_GRIPPER_UNIT,
    action_gripper_unit: str = ACTION_GRIPPER_UNIT,
) -> tuple[str, list[bytes]]:
    """Protocol-v5 observation, including the RTC prefix when enabled."""
    request_id = str(uuid.uuid4())
    policy_state = robot_state_to_policy(state_robot)
    history_actions, history_is_pad = history.snapshot()
    rtc_prefix = None
    rtc_is_pad = None
    if rtc_max_prefix > 0:
        prefix_robot, rtc_is_pad = actions.snapshot_rtc_prefix(
            action_horizon=rtc_action_horizon,
            max_prefix=rtc_max_prefix,
        )
        rtc_prefix = rtc_prefix_to_policy(prefix_robot)
    meta: dict[str, Any] = {
        "type": "observation",
        "protocol_version": PROTOCOL_VERSION,
        "request_id": request_id,
        "sequence": timestep,
        "timestamp_ns": time.time_ns(),
        "must_go": must_go,
        "task": task,
        "episode_id": episode_id,
        "state": {
            "dtype": "float32",
            "shape": [STATE_DIM],
            "arm_unit": arm_unit,
            "gripper_unit": state_gripper_unit,
        },
        "history_actions": {
            "dtype": "float32",
            "shape": list(history_actions.shape),
            "arm_unit": arm_unit,
            "gripper_unit": action_gripper_unit,
            "is_pad": history_is_pad.tolist(),
        },
        "images": [
            {"name": name, "encoding": "jpeg", "width": width, "height": height, "channels": 3}
            for name, _jpeg, width, height in images
        ],
    }
    if rtc_prefix is not None:
        meta["rtc_action_prefix"] = {
            "dtype": "float32",
            "shape": list(rtc_prefix.shape),
            "arm_unit": arm_unit,
            "gripper_unit": action_gripper_unit,
            "is_pad": rtc_is_pad.tolist(),
        }
    frames = [
        json_bytes(meta),
        float32_bytes(policy_state, expected_last_dim=STATE_DIM),
        float32_bytes(history_actions, expected_last_dim=ACTION_DIM),
    ]
    if rtc_prefix is not None:
        frames.append(float32_bytes(rtc_prefix, expected_last_dim=ACTION_DIM))
    frames.extend(jpeg for _name, jpeg, _width, _height in images)
    return request_id, frames


def chunk_queue_ready(actions: ActionBuffer, chunk_size_threshold: float) -> bool:
    return len(actions) / max(1, actions.chunk_size) <= chunk_size_threshold


def take_reply(dealer: AsyncDealer) -> list[bytes] | None:
    try:
        reply = dealer.incoming.get_nowait()
    except queue.Empty:
        return None
    if isinstance(reply, BaseException):
        raise RuntimeError("network thread failed") from reply
    return reply


def parse_reply_meta(reply: list[bytes]) -> dict[str, Any]:
    if not reply:
        raise RuntimeError("empty policy reply")
    return parse_json(reply[0])
