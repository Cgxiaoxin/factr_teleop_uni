"""Thor policy MPC client: ZMQ RTC loop gated by ``/skye/control_mode``.

Does not start native WBC and does not call ``/control/switch_control_mode``.
The arbiter already owns ``TRAJECTORY`` while this process publishes
``/control/trajectory``. ``skip_cameras`` is a launch/shell switch: it skips
starting a camera driver. Image topics are still read unless
``--allow-missing-cameras`` is set.
"""

from __future__ import annotations

import argparse
import logging
import signal
import threading
import time
import uuid
from pathlib import Path

import numpy as np

from policy_mpc_client.action_buffer import ActionBuffer
from policy_mpc_client.action_history import ExecutedActionHistory
from policy_mpc_client.client_loop import (
    AsyncDealer,
    accept_chunk,
    acknowledge_response,
    apply_next,
    build_observation_frames,
    chunk_queue_ready,
    consume_mode_edge,
    decode_action_chunk,
    observation_request_allowed,
    parse_reply_meta,
    project_arm_jump,
    publish_policy_intention_from_chunk,
    take_reply,
)
from policy_mpc_client.mode_gate import ModeGate
from policy_mpc_client.ros_cameras import (
    DEFAULT_ROS_CAMERA_TOPICS,
    RosCameraBridge,
    parse_ros_camera_specs,
)
from policy_mpc_client.units import (
    ACTION_GRIPPER_UNIT,
    POLICY_ARM_UNIT,
    STATE_GRIPPER_UNIT,
    robot_action_to_policy,
)
from policy_mpc_client.wbc_adapter import WbcAdapter, opening_to_policy_state

LOGGER = logging.getLogger("policy_mpc_client")

DEFAULT_ENDPOINT = "tcp://192.168.201.253:5557"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="HITL policy MPC client (no second WBC)")
    parser.add_argument("--config", default="", help="YAML defaults; explicit CLI flags win")
    parser.add_argument("--server", default=DEFAULT_ENDPOINT, help="ZMQ DEALER endpoint")
    parser.add_argument("--action-hz", type=float, default=30.0)
    parser.add_argument("--model-action-hz", type=float, default=30.0)
    parser.add_argument("--observation-hz", type=float, default=30.0)
    parser.add_argument("--max-pending-policy-requests", type=int, default=2)
    parser.add_argument("--action-stride", type=int, default=1)
    parser.add_argument("--action-history-horizon", type=int, default=8)
    parser.add_argument("--rtc-action-horizon", type=int, default=50)
    parser.add_argument("--rtc-max-prefix", type=int, default=10)
    parser.add_argument("--timeout-ms", type=int, default=5000)
    parser.add_argument("--startup-timeout-ms", type=int, default=60000)
    parser.add_argument("--chunk-size-threshold", type=float, default=1.0)
    parser.add_argument(
        "--aggregate",
        choices=("weighted_average", "latest", "average", "conservative"),
        default="weighted_average",
    )
    parser.add_argument("--action-ema-weight", type=float, default=0.75)
    parser.add_argument("--hard-arm-jump-deg", type=float, default=20.0)
    parser.add_argument("--jpeg-quality", type=int, default=70)
    parser.add_argument("--camera-wait-timeout", type=float, default=10.0)
    parser.add_argument("--camera-read-timeout", type=float, default=1.0)
    parser.add_argument("--camera-max-age", type=float, default=0.5)
    parser.add_argument("--camera-sync-tolerance", type=float, default=0.15)
    parser.add_argument("--ros-camera", action="append", default=[], metavar="NAME=TOPIC")
    parser.add_argument(
        "--ros-camera-reliability",
        choices=("best_effort", "reliable"),
        default="reliable",
    )
    parser.add_argument("--ros-camera-qos-depth", type=int, default=10)
    parser.add_argument(
        "--allow-missing-cameras",
        action="store_true",
        help="Send observations with no images. Normal runs subscribe to the wired topics.",
    )
    parser.add_argument("--task", default="")
    parser.add_argument("--dry-run", action="store_true", help="Log setpoints instead of publishing")
    parser.add_argument("--control-mode-topic", default="/skye/control_mode")
    parser.add_argument(
        "--hold-on-mode-exit",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Call /control/hold once when leaving AUTONOMOUS",
    )
    parser.add_argument("--wbc-wait-timeout", type=float, default=30.0)
    parser.add_argument("--policy-arm-unit", default=POLICY_ARM_UNIT)
    parser.add_argument("--state-gripper-unit", default=STATE_GRIPPER_UNIT)
    parser.add_argument("--action-gripper-unit", default=ACTION_GRIPPER_UNIT)
    parser.add_argument("--log-level", choices=("DEBUG", "INFO", "WARNING"), default="INFO")
    return parser


def config_overrides(path: str) -> dict:
    import yaml

    data = yaml.safe_load(Path(path).read_text()) or {}
    if not isinstance(data, dict):
        raise ValueError(f"config must be a mapping: {path}")
    mapping = {
        "inference_endpoint": "server",
        "action_hz": "action_hz",
        "model_action_hz": "model_action_hz",
        "observation_hz": "observation_hz",
        "max_pending_policy_requests": "max_pending_policy_requests",
        "action_stride": "action_stride",
        "action_history_horizon": "action_history_horizon",
        "rtc_action_horizon": "rtc_action_horizon",
        "rtc_max_prefix": "rtc_max_prefix",
        "timeout_ms": "timeout_ms",
        "startup_timeout_ms": "startup_timeout_ms",
        "chunk_size_threshold": "chunk_size_threshold",
        "aggregate": "aggregate",
        "action_ema_weight": "action_ema_weight",
        "hard_arm_jump_deg": "hard_arm_jump_deg",
        "jpeg_quality": "jpeg_quality",
        "hold_on_mode_exit": "hold_on_mode_exit",
        "control_mode_topic": "control_mode_topic",
        "task": "task",
    }
    return {mapping[key]: data[key] for key in mapping if key in data}


def validate_runtime_args(args: argparse.Namespace) -> None:
    if args.action_hz <= 0 or args.observation_hz <= 0 or args.model_action_hz <= 0:
        raise ValueError("action, observation, and model rates must be positive")
    if args.action_stride <= 0 or args.action_history_horizon <= 0:
        raise ValueError("action stride and history horizon must be positive")
    if args.rtc_action_horizon <= 0:
        raise ValueError("RTC action horizon must be positive")
    if args.rtc_max_prefix < 0 or args.rtc_max_prefix > args.rtc_action_horizon:
        raise ValueError("RTC max prefix must be in [0, RTC action horizon]")
    if args.rtc_max_prefix > 0 and args.action_stride != 1:
        raise ValueError("RTC requires action stride 1")
    if args.max_pending_policy_requests <= 0:
        raise ValueError("max pending policy requests must be positive")


class ControlModeListener:
    """Prefer ``hitl_dagger/ControlMode.mode``; fall back to ``std_msgs/String``."""

    def __init__(self, node, topic: str) -> None:
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

        self._lock = threading.Lock()
        self._mode: str | None = None
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        message_type, field = _control_mode_type()
        self._field = field
        self._sub = node.create_subscription(message_type, topic, self._on_mode, qos)
        LOGGER.info("Subscribed to %s as %s.%s", topic, message_type.__name__, field)

    def _on_mode(self, message) -> None:
        mode = str(getattr(message, self._field))
        with self._lock:
            self._mode = mode

    def poll(self, gate: ModeGate) -> None:
        with self._lock:
            mode = self._mode
        if mode is not None:
            gate.on_mode(mode)


def _control_mode_type():
    try:
        from hitl_dagger.msg import ControlMode
    except ImportError:
        from std_msgs.msg import String

        LOGGER.warning("hitl_dagger/ControlMode unavailable; subscribing to std_msgs/String")
        return String, "data"
    return ControlMode, "mode"


class _Publisher:
    def __init__(self, robot: WbcAdapter, *, dry_run: bool) -> None:
        self.robot = robot
        self.dry_run = dry_run

    def set_future_actions(self, future) -> None:
        self.robot.set_future_actions(future)

    def publish_action(self, action, enabled_arms=None) -> None:
        if self.dry_run:
            LOGGER.info("dry-run action %s", np.round(np.asarray(action), 3).tolist())
            return
        self.robot.publish_action(action, enabled_arms)

    def hold(self, timeout: float | None = None) -> None:
        if self.dry_run:
            LOGGER.info("dry-run hold")
            return
        self.robot.hold(timeout)

    def publish_policy_intention(self, names, positions) -> None:
        if self.dry_run:
            LOGGER.info("dry-run policy_intention %s", list(zip(names, positions)))
            return
        self.robot.publish_policy_intention(names, positions)


def read_robot_state(robot: WbcAdapter) -> np.ndarray:
    rt = robot.get_rt_dict()
    left = rt["arms"][0]["fb"]["fb_pos"]
    right = rt["arms"][1]["fb"]["fb_pos"]
    with robot.lock:
        gripper = robot.positions.get("gripper_R")
    right_gripper = 0.0 if gripper is None else opening_to_policy_state(gripper.position)
    return np.asarray([*left, *right, 0.0, right_gripper], dtype=np.float32)


def _install_signals(stop_event: threading.Event) -> None:
    def request_stop(signum, _frame) -> None:
        LOGGER.info("stop requested (%s)", signum)
        stop_event.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)


def run_loop(args: argparse.Namespace, robot: WbcAdapter, cameras: RosCameraBridge | None) -> int:
    validate_runtime_args(args)
    gate = ModeGate()
    listener = ControlModeListener(robot.node, args.control_mode_topic)
    publisher = _Publisher(robot, dry_run=args.dry_run)
    actions = ActionBuffer(args.aggregate, args.action_ema_weight)
    history = ExecutedActionHistory(args.action_history_horizon)
    dealer = AsyncDealer(args.server, args.timeout_ms)
    stop_event = threading.Event()
    _install_signals(stop_event)
    pending: dict[str, float] = {}
    must_go = True
    received_first = False
    last_policy_request_at = float("-inf")
    last_sent_timestep = -1
    min_observation_sequence = 0
    latest_observation_timestep = 0
    pending_history: np.ndarray | None = None
    last_accepted = read_robot_state(robot)
    episode_id = str(uuid.uuid4())
    period = 1.0 / args.action_hz
    LOGGER.info(
        "Policy MPC client ready endpoint=%s rtc=%d/%d action_hz=%.1f; "
        "infer in AUTONOMOUS|HANDOVER_SYNC|HUMAN; trajectory only in AUTONOMOUS",
        args.server,
        args.rtc_max_prefix,
        args.rtc_action_horizon,
        args.action_hz,
    )
    try:
        dealer.start()
        while not stop_event.is_set():
            started = time.perf_counter()
            listener.poll(gate)
            try:
                cleared = consume_mode_edge(
                    gate, actions, publisher, hold_on_clear=args.hold_on_mode_exit
                )
            except Exception as exc:
                LOGGER.warning("hold on mode exit failed: %s", exc)
                cleared = True
            if cleared:
                pending.clear()
                history.reset()
                pending_history = None
                must_go = True
                received_first = False
                next_sequence = (
                    max(actions.latest_executed, latest_observation_timestep, last_sent_timestep) + 1
                )
                actions.reset_phase(last_completed_timestep=next_sequence - 1)
                latest_observation_timestep = next_sequence
                min_observation_sequence = next_sequence
                last_sent_timestep = -1
                last_accepted = read_robot_state(robot)
                LOGGER.info(
                    "Left AUTONOMOUS; cleared action buffer (next observation %d)",
                    latest_observation_timestep,
                )

            history_advanced = False
            if pending_history is not None and gate.apply_allowed():
                history.append_policy_action(robot_action_to_policy(pending_history))
                pending_history = None
                latest_observation_timestep = max(actions.latest_executed + 1, 0)
                history_advanced = True

            while True:
                reply = take_reply(dealer)
                if reply is None:
                    break
                if not reply:
                    continue
                meta = parse_reply_meta(reply)
                request_id = str(meta.get("request_id", ""))
                responded_at, _superseded = acknowledge_response(pending, request_id)
                if responded_at is None:
                    continue
                response_type = meta.get("type")
                if response_type == "observation_dropped":
                    continue
                if response_type == "error":
                    raise RuntimeError(f"policy server error: {meta.get('message')}")
                if response_type != "action_chunk" or len(reply) != 2:
                    raise RuntimeError(
                        f"invalid server response: type={response_type}, frames={len(reply)}"
                    )
                observation_sequence = int(meta["observation_sequence"])
                if observation_sequence < min_observation_sequence:
                    LOGGER.warning(
                        "Ignored stale chunk from observation %d (minimum %d)",
                        observation_sequence,
                        min_observation_sequence,
                    )
                    continue
                policy_chunk = decode_action_chunk(
                    meta,
                    reply[1],
                    model_action_hz=args.model_action_hz,
                    arm_unit=args.policy_arm_unit,
                    gripper_unit=args.action_gripper_unit,
                )
                publish_policy_intention_from_chunk(publisher, policy_chunk)
                accepted, stale, status = accept_chunk(
                    gate,
                    actions,
                    policy_chunk,
                    int(meta.get("action_start_sequence", observation_sequence)),
                    args.action_stride,
                )
                if status == "dropped":
                    LOGGER.info(
                        "Infer-only chunk obs=%s (intention published; trajectory gated)",
                        observation_sequence,
                    )
                    received_first = True
                    must_go = True
                    continue
                received_first = True
                must_go = True
                LOGGER.info(
                    "Received chunk obs=%s accepted=%d stale=%d queue=%d",
                    observation_sequence,
                    accepted,
                    stale,
                    len(actions),
                )

            def _project(action, reference=last_accepted):
                return project_arm_jump(action, reference, args.hard_arm_jump_deg)

            command = apply_next(
                gate,
                actions,
                publisher,
                future_horizon=args.rtc_action_horizon,
                project=_project,
            )
            if command is not None:
                last_accepted = command.copy()
                pending_history = command.copy()

            request_clock = time.monotonic()
            should_send = observation_request_allowed(
                gate,
                ready=chunk_queue_ready(actions, args.chunk_size_threshold),
                request_due=request_clock - last_policy_request_at >= 1.0 / args.observation_hz,
                pending=len(pending),
                max_pending=args.max_pending_policy_requests,
                history_advanced=history_advanced,
                must_go=must_go,
                queue_len=len(actions),
                observation_timestep=latest_observation_timestep,
                last_sent_timestep=last_sent_timestep,
            )
            if should_send:
                state = read_robot_state(robot)
                try:
                    images = [] if cameras is None else cameras.read_jpegs(
                        timeout_s=args.camera_read_timeout,
                        max_age_s=args.camera_max_age,
                        sync_tolerance_s=args.camera_sync_tolerance,
                    )
                except TimeoutError as exc:
                    dropped = len(actions)
                    anchor = max(actions.latest_executed, latest_observation_timestep) + 1
                    actions.reset_phase(last_completed_timestep=anchor)
                    pending.clear()
                    history.reset()
                    pending_history = None
                    must_go = True
                    min_observation_sequence = anchor
                    latest_observation_timestep = anchor
                    last_accepted = state
                    LOGGER.warning("Camera hold: %s; dropped %d actions", exc, dropped)
                else:
                    is_must_go = must_go and len(actions) == 0
                    request_id, frames = build_observation_frames(
                        state_robot=state,
                        history=history,
                        actions=actions,
                        images=images,
                        timestep=latest_observation_timestep,
                        must_go=is_must_go,
                        task=args.task,
                        episode_id=episode_id,
                        rtc_action_horizon=args.rtc_action_horizon,
                        rtc_max_prefix=args.rtc_max_prefix,
                        arm_unit=args.policy_arm_unit,
                        state_gripper_unit=args.state_gripper_unit,
                        action_gripper_unit=args.action_gripper_unit,
                    )
                    replaced = dealer.send_latest(frames)
                    if replaced is not None:
                        replaced_meta = parse_reply_meta(replaced)
                        pending.pop(str(replaced_meta.get("request_id", "")), None)
                    pending[request_id] = request_clock
                    last_policy_request_at = request_clock
                    last_sent_timestep = latest_observation_timestep
                    if is_must_go:
                        must_go = False
                    LOGGER.debug(
                        "Sent observation #%d must_go=%s queue=%d",
                        latest_observation_timestep,
                        is_must_go,
                        len(actions),
                    )

            if gate.requests_allowed() and len(actions) == 0 and pending:
                oldest_id, oldest_at = min(pending.items(), key=lambda item: item[1])
                age_ms = (time.monotonic() - oldest_at) * 1000.0
                limit_ms = args.timeout_ms if received_first else args.startup_timeout_ms
                if age_ms > limit_ms:
                    raise TimeoutError(
                        f"policy server watchdog after {age_ms:.0f} ms "
                        f"(limit={limit_ms} ms, request={oldest_id})"
                    )

            time.sleep(max(0.0, period - (time.perf_counter() - started)))
    finally:
        dealer.close()
        try:
            listener_sub = getattr(listener, "_sub", None)
            if listener_sub is not None:
                robot.node.destroy_subscription(listener_sub)
        except Exception:
            LOGGER.debug("control-mode subscription already gone", exc_info=True)
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    # Node launch appends ``--ros-args ...``; ignore unknown so argparse does not exit 2.
    args, _unknown = parser.parse_known_args(argv)
    if args.config:
        parser.set_defaults(**config_overrides(args.config))
        args, _unknown = parser.parse_known_args(argv)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
    )
    validate_runtime_args(args)
    topics = (
        {}
        if args.allow_missing_cameras
        else (parse_ros_camera_specs(args.ros_camera) if args.ros_camera else dict(DEFAULT_ROS_CAMERA_TOPICS))
    )
    robot = WbcAdapter(action_hz=args.action_hz, wait_timeout=args.wbc_wait_timeout)
    cameras = None
    try:
        if topics:
            cameras = RosCameraBridge(
                robot.node,
                topics,
                reliability=args.ros_camera_reliability,
                qos_depth=args.ros_camera_qos_depth,
                jpeg_quality=args.jpeg_quality,
            )
            LOGGER.info(
                "Camera subscriptions (drivers are external when skip_cameras is set): %s",
                topics,
            )
        else:
            LOGGER.warning("allow-missing-cameras: observations will not include images")
        robot.link()
        robot.prepare_policy(args, threading.Event())
        return run_loop(args, robot, cameras)
    finally:
        if cameras is not None:
            cameras.close()
        robot.unlink()


if __name__ == "__main__":
    raise SystemExit(main())
