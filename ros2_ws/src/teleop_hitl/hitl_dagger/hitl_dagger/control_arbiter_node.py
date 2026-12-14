#!/usr/bin/env python3
"""ROS 2 source arbiter for policy chunks and FACTR teleoperation."""

from __future__ import annotations

import json
import time
from typing import Optional, Sequence

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from hitl_dagger.chunk_player import ChunkPlayer
from hitl_dagger.handback_gate import FOLLOWER_JOINT_NAMES, evaluate_handback
from hitl_dagger.policy_abs import apply_joint_mapping
from hitl_dagger.chunk_continuity import (
    chunk_is_fresh,
    max_step0_jump_rad,
    rebase_arm_joints_to_pose,
)
from hitl_dagger.control_mode import ControlArbiterLogic, ControlModeState
from hitl_dagger.msg import ControlMode, PolicyActionChunk
from hitl_dagger.sync_retry import DualArmSyncTracker, SyncRetryPolicy
from hitl_dagger.sync_start_gate import SyncStartDecision, SyncStartGate
from hitl_dagger.teleop_sync import SyncPhase, TeleopHandshake
from hitl_dagger.wbc_mode_policy import (
    JOINT_DIRECT,
    desired_control_mode,
    normalize_policy_exec_mode,
    policy_chunk_forward_enabled,
)

JOINTS_PER_ARM = 7
DEFAULT_JOINT_ORDER = list(range(JOINTS_PER_ARM))
DEFAULT_JOINT_SIGNS = [1.0] * JOINTS_PER_ARM
MODE_COMMANDS = ("switch_sync", "switch_teleop", "switch_stop")
# 默认同步重试间隔时间，单位：秒
DEFAULT_SYNC_BACKOFF_S = [5.0, 10.0, 20.0]


def policy_gripper_value(value: float, invert: bool) -> float:
    """Convert policy motor-space gripper values for the driver input."""
    return 1.0 - value if invert else value


class ControlArbiterNode(Node):
    def __init__(self) -> None:
        super().__init__("control_arbiter")
        self.declare_parameter("gripper_invert_on_driver", True)
        self.declare_parameter("sync_timeout_s", 5.0)
        self.declare_parameter("min_sync_hold_s", 2.0)
        # One takeover → one switch_sync by default; operator re-issues takeover
        # to retry. Set true only if you want timed software republish.
        self.declare_parameter("sync_auto_republish", False)
        self.declare_parameter("sync_backoff_s", DEFAULT_SYNC_BACKOFF_S)
        self.declare_parameter("sync_max_attempts", 3)
        # Align with client HARD_ARM_JUMP (~20°): rebase only on large step0
        # discontinuities so normal 3°@30Hz slews from last_sent are not wiped.
        self.declare_parameter("chunk_start_max_jump_rad", 0.35)
        self.declare_parameter("chunk_freshness_fallback_s", 2.0)
        self.declare_parameter("feedback_stale_s", 0.2)
        # Policy abs publish rate (AUTONOMOUS only). Used for legacy JointState
        # streaming and gripper sampling. Default 30 Hz matches ACTION_HZ.
        self.declare_parameter("policy_abs_rate_hz", 30.0)
        # Forward whole chunks to bridge for 125 Hz interpolation (docs path).
        self.declare_parameter(
            "policy_chunk_forward_topic", "/follower/policy_action_chunk")
        # Debug/compat: stream ZOH JointState abs at policy_abs_rate_hz.
        self.declare_parameter("policy_abs_legacy_jointstate", False)
        self.declare_parameter("gripper_rate_hz", 100.0)
        self.declare_parameter("mode_publish_hz", 5.0)
        self.declare_parameter("return_mode_command", "switch_sync")
        self.declare_parameter("joint_states_topic", "/follower/joint_states")
        self.declare_parameter("hold_current_service", "/follower/hold_current")
        self.declare_parameter("left_joint_order", DEFAULT_JOINT_ORDER)
        self.declare_parameter("right_joint_order", DEFAULT_JOINT_ORDER)
        self.declare_parameter("left_joint_signs", DEFAULT_JOINT_SIGNS)
        self.declare_parameter("right_joint_signs", DEFAULT_JOINT_SIGNS)
        self.declare_parameter(
            "left_joint_offsets", [0.0] * JOINTS_PER_ARM)
        self.declare_parameter(
            "right_joint_offsets", [0.0] * JOINTS_PER_ARM)
        self.declare_parameter("policy_exec_mode", "mpc_trajectory")
        self.declare_parameter("wbc_switch_enable", True)
        self.declare_parameter("wbc_servoing_mode", "impedance")
        self.declare_parameter("wbc_rt_group", "AB")
        self.declare_parameter(
            "wbc_switch_service", "/control/switch_control_mode")
        # After takeover: wait JOINT_DIRECT + continuous /follower freshness
        # before first switch_sync (avoids WBC mode-switch joint_states gap).
        self.declare_parameter("sync_start_fresh_hold_s", 0.4)
        self.declare_parameter("sync_start_max_wait_s", 4.0)
        self.declare_parameter("sync_start_sample_stale_s", 0.05)

        self._invert_gripper = bool(
            self.get_parameter("gripper_invert_on_driver").value)
        self._sync_timeout = float(self.get_parameter("sync_timeout_s").value)
        self._min_sync_hold = max(
            0.0, float(self.get_parameter("min_sync_hold_s").value))
        self._sync_auto_republish = bool(
            self.get_parameter("sync_auto_republish").value)
        backoff_raw = self.get_parameter("sync_backoff_s").value
        self._sync_backoff_s = [
            float(v) for v in (backoff_raw or DEFAULT_SYNC_BACKOFF_S)]
        self._sync_max_attempts = max(
            1, int(self.get_parameter("sync_max_attempts").value))
        if not self._sync_auto_republish:
            # Initial takeover publish still counts as attempt 1; keep policy
            # constructed but never drive timed republish / exhaust-fault.
            self._sync_max_attempts = 1
        self._chunk_start_max_jump = max(
            0.0, float(self.get_parameter("chunk_start_max_jump_rad").value))
        self._freshness_fallback = float(
            self.get_parameter("chunk_freshness_fallback_s").value)
        self._feedback_stale = float(
            self.get_parameter("feedback_stale_s").value)
        policy_abs_rate = max(1.0, float(
            self.get_parameter("policy_abs_rate_hz").value))
        self._policy_chunk_topic = str(
            self.get_parameter("policy_chunk_forward_topic").value)
        self._legacy_abs_jointstate = bool(
            self.get_parameter("policy_abs_legacy_jointstate").value)
        gripper_rate = max(1.0, float(
            self.get_parameter("gripper_rate_hz").value))
        mode_rate = max(0.1, float(self.get_parameter("mode_publish_hz").value))
        self._return_command = str(
            self.get_parameter("return_mode_command").value)
        if self._return_command not in ("switch_sync", "switch_stop"):
            self.get_logger().warning(
                f"return_mode_command={self._return_command} unsupported; "
                "falling back to switch_sync")
            self._return_command = "switch_sync"
        joint_states_topic = str(
            self.get_parameter("joint_states_topic").value)
        hold_service = str(self.get_parameter("hold_current_service").value)
        self._left_order = list(self.get_parameter("left_joint_order").value)
        self._right_order = list(self.get_parameter("right_joint_order").value)
        self._left_signs = [
            float(v) for v in self.get_parameter("left_joint_signs").value]
        self._right_signs = [
            float(v) for v in self.get_parameter("right_joint_signs").value]
        self._left_offsets = [
            float(v) for v in self.get_parameter("left_joint_offsets").value]
        self._right_offsets = [
            float(v) for v in self.get_parameter("right_joint_offsets").value]
        raw_policy_exec = str(self.get_parameter("policy_exec_mode").value)
        self._policy_exec_mode = normalize_policy_exec_mode(raw_policy_exec)
        if self._policy_exec_mode != raw_policy_exec.strip():
            self.get_logger().warning(
                f"policy_exec_mode={raw_policy_exec!r} invalid; "
                f"using {self._policy_exec_mode}")
        self._wbc_switch_enable = bool(
            self.get_parameter("wbc_switch_enable").value)
        self._wbc_servoing_mode = str(
            self.get_parameter("wbc_servoing_mode").value)
        self._wbc_rt_group = str(self.get_parameter("wbc_rt_group").value)
        self._wbc_switch_service = str(
            self.get_parameter("wbc_switch_service").value)
        self._wbc_applied_control_mode: Optional[int] = None
        self._wbc_switch_client = None
        self._SwitchControlMode = None  # lazy import robot_msgs.srv
        self._wbc_switch_inflight = False
        if self._wbc_switch_enable:
            self._ensure_wbc_switch_client()

        self._logic = ControlArbiterLogic()
        self._player = ChunkPlayer()
        self._handshake = TeleopHandshake(min_sync_hold_s=self._min_sync_hold)
        self._sync_retry = SyncRetryPolicy(
            backoff_s=self._sync_backoff_s,
            max_attempts=self._sync_max_attempts)
        self._arm_sync = DualArmSyncTracker()
        self._sync_start_gate = SyncStartGate(
            fresh_hold_s=float(
                self.get_parameter("sync_start_fresh_hold_s").value),
            max_wait_s=float(
                self.get_parameter("sync_start_max_wait_s").value),
            sample_stale_s=float(
                self.get_parameter("sync_start_sample_stale_s").value),
        )
        self._policy_version = ""
        self._last_target: Optional[dict] = None
        self._hold_target: Optional[dict] = None
        self._sync_started: Optional[float] = None
        self._return_time: Optional[float] = None
        self._return_wall_time: Optional[float] = None
        self._chunk_fallback_warned = False
        self._hold_tail_warned = False
        self._joint_feedback: Optional[dict] = None
        self._feedback_received_at: Optional[float] = None
        self._abs_hold_after_teleop_request = False
        self._hold_ack_pending = False
        self._enter_teleop_after_hold = False
        self._sync_hints_logged = False
        self._policy_intention_names: Optional[list[str]] = None
        self._policy_intention_pos: Optional[list[float]] = None
        self._teleop_left: Optional[list[float]] = None
        self._teleop_right: Optional[list[float]] = None
        self._teleop_gripper_right: Optional[float] = None

        cmd_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)
        mode_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)

        # HUMAN teleop → relative path (FACTR leader angles).
        self._left_rel_pub = self.create_publisher(
            JointState, "/leader/left/command", cmd_qos)
        self._right_rel_pub = self.create_publisher(
            JointState, "/leader/right/command", cmd_qos)
        # AUTONOMOUS → forward PolicyActionChunk to bridge (interpolation).
        self._policy_chunk_pub = self.create_publisher(
            PolicyActionChunk, self._policy_chunk_topic, cmd_qos)
        # Legacy ZOH JointState abs (docs: /follower/*/command_absolute).
        self._left_abs_pub = self.create_publisher(
            JointState, "/follower/left/command_absolute", cmd_qos)
        self._right_abs_pub = self.create_publisher(
            JointState, "/follower/right/command_absolute", cmd_qos)
        # HUMAN / policy gripper → bridge (WBC path).
        self._left_gripper_pub = self.create_publisher(
            JointState, "/leader/left/gripper_command", cmd_qos)
        self._right_gripper_pub = self.create_publisher(
            JointState, "/leader/right/gripper_command", cmd_qos)
        self._mode_command_pubs = {
            name: self.create_publisher(String, f"/mode/{name}", 10)
            for name in MODE_COMMANDS
        }
        self._mode_pub = self.create_publisher(
            ControlMode, "/skye/control_mode", mode_qos)
        self._handback_status_pub = self.create_publisher(
            String, "/skye/handback_status", state_qos)
        self._hold_client = self.create_client(Trigger, hold_service)

        self.create_subscription(
            PolicyActionChunk, "/skye/policy_action", self._policy_callback,
            cmd_qos)
        self.create_subscription(
            JointState, "/skye/policy_intention", self._policy_intention_callback,
            cmd_qos)
        self.create_subscription(
            JointState, "/skye/teleop_action_left",
            lambda msg: self._teleop_joint_callback(
                msg, self._left_rel_pub, side="left"),
            cmd_qos)
        self.create_subscription(
            JointState, "/skye/teleop_action_right",
            lambda msg: self._teleop_joint_callback(
                msg, self._right_rel_pub, side="right"),
            cmd_qos)
        self.create_subscription(
            JointState, "/skye/teleop_gripper_left",
            lambda msg: self._teleop_gripper_callback(
                msg, self._left_gripper_pub, side="left"), cmd_qos)
        self.create_subscription(
            JointState, "/skye/teleop_gripper_right",
            lambda msg: self._teleop_gripper_callback(
                msg, self._right_gripper_pub, side="right"), cmd_qos)
        self.create_subscription(
            String, "/skye/intervention_cmd", self._intervention_callback, 10)
        self.create_subscription(
            String, "/mode/switch_stop", self._switch_stop_callback, 10)
        self.create_subscription(
            JointState, joint_states_topic, self._joint_states_callback,
            state_qos)
        teleop_state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            String, "/teleop/state", self._state_callback, teleop_state_qos)
        progress_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for side in DualArmSyncTracker.SIDES:
            self.create_subscription(
                String, f"/leader_arm/{side}/sync_progress",
                lambda msg, s=side: self._sync_progress_callback(s, msg),
                progress_qos)

        self.create_timer(
            1.0 / policy_abs_rate, self._joint_timer_callback)
        self.create_timer(1.0 / gripper_rate, self._gripper_timer_callback)
        self.create_timer(0.05, self._sync_timer_callback)
        self.create_timer(1.0 / mode_rate, self._publish_mode)
        self._publish_mode()

    def _now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _policy_callback(self, msg: PolicyActionChunk) -> None:
        if not policy_chunk_forward_enabled(self._policy_exec_mode):
            self._policy_version = msg.policy_version
            return
        if self._logic.mode() != ControlModeState.AUTONOMOUS:
            self._policy_version = msg.policy_version
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        received_at = time.monotonic()
        fresh_by_stamp = self._return_time is None or (
            stamp > 0.0 and stamp >= self._return_time)
        if not chunk_is_fresh(
                stamp, self._return_time, received_at, self._return_wall_time,
                received_at, self._freshness_fallback):
            self.get_logger().warning(
                "discarding policy chunk stamped before the last return to "
                "AUTONOMOUS; holding pose until a fresh chunk arrives",
                throttle_duration_sec=1.0)
            return
        if not fresh_by_stamp and not self._chunk_fallback_warned:
            self.get_logger().warning(
                "no fresh stamped policy chunk after return; "
                "using receive time for freshness")
            self._chunk_fallback_warned = True
        t0 = stamp if fresh_by_stamp else self._now_seconds()
        left_joints = list(msg.left_joints)
        right_joints = list(msg.right_joints)
        if self._feedback_is_recent() and self._joint_feedback is not None:
            jump = max_step0_jump_rad(
                left_joints, right_joints,
                self._joint_feedback["left"], self._joint_feedback["right"])
            if jump > self._chunk_start_max_jump:
                left_joints = rebase_arm_joints_to_pose(
                    left_joints, self._joint_feedback["left"], msg.chunk_size)
                right_joints = rebase_arm_joints_to_pose(
                    right_joints, self._joint_feedback["right"], msg.chunk_size)
                self.get_logger().warning(
                    f"policy chunk step0 jump {jump:.3f} rad > "
                    f"{self._chunk_start_max_jump:.3f}; rebased to current "
                    "follower pose to avoid discontinuity")
        if not self._player.load(
                msg.chunk_size, msg.dt, t0, left_joints, right_joints,
                msg.left_gripper, msg.right_gripper):
            self.get_logger().error("rejecting invalid policy action chunk")
            return
        self._forward_policy_chunk(
            msg, t0, left_joints, right_joints)
        self._return_time = None
        self._return_wall_time = None
        self._chunk_fallback_warned = False
        self._hold_tail_warned = False
        self._hold_target = None
        self._policy_version = msg.policy_version

    def _intervention_callback(self, msg: String) -> None:
        if msg.data in ("start_policy", "start_inference") and (
                self._logic.request_start_policy()):
            self._publish_mode()
            self.get_logger().info(
                "event=start_policy state=AUTONOMOUS; policy trajectory enabled")
        elif msg.data == "takeover" and self._logic.request_takeover():
            self._abs_hold_after_teleop_request = False
            self._hold_ack_pending = False
            self._enter_teleop_after_hold = False
            self._sync_hints_logged = False
            self._sync_started = time.monotonic()
            sampled = self._player.sample(self._now_seconds())
            if sampled is not None:
                self._last_target = sampled
            # Freeze follower once; do not stream abs hold during sync (that
            # nudges /follower and can push targets past leader safe bounds).
            self._hold_target = None
            self._player.clear()
            self._arm_sync.reset()
            self._sync_retry.reset()
            self._sync_start_gate.arm(time.monotonic())
            self._call_hold_current(require_ack_before_teleop=False)
            self._publish_mode()
            republish = (
                "auto_republish=on" if self._sync_auto_republish
                else "auto_republish=off (re-takeover to retry)")
            self.get_logger().info(
                "event=takeover state=HANDOVER_SYNC; "
                f"{republish}; follower quiet (hold_current); "
                "sync_start_gate armed (wait JOINT_DIRECT + follower fresh "
                "before switch_sync)")
        elif msg.data == "enter_teleop" and self._logic.request_enter_teleop():
            if not self._handshake.aligned_ready():
                self.get_logger().warning(
                    "enter_teleop before SYNCED hold complete; will switch_"
                    "teleop once alignment is ready and hold_current acks")
            self._begin_enter_teleop()
            self._publish_mode()
        elif msg.data == "return" and self._logic.request_return():
            self._cancel_handover(publish_command=self._return_command)
        elif msg.data == "stop":
            self._handle_stop(source="intervention_cmd")

    def _switch_stop_callback(self, msg: String) -> None:
        if msg.data != "switch_stop":
            return
        self._handle_stop(source="mode/switch_stop")

    def _handle_stop(self, *, source: str) -> None:
        """Full-semantic stop: arbiter → IDLE + leaders switch_stop."""
        already_idle = (
            self._logic.mode() == ControlModeState.IDLE
            and self._handshake.phase() is SyncPhase.IDLE
            and self._sync_started is None
            and not self._enter_teleop_after_hold
            and not self._hold_ack_pending)
        self._logic.request_stop()
        if already_idle:
            # Avoid publish↔subscribe echo loops on /mode/switch_stop.
            self.get_logger().info(
                f"event=stop source={source} state=IDLE (noop)")
            return
        self._cancel_handover(publish_command="switch_stop")
        self.get_logger().info(
            f"event=stop source={source} state=IDLE "
            "cmd=switch_stop (idempotent)")

    def _cancel_handover(self, *, publish_command: str) -> None:
        self._abs_hold_after_teleop_request = False
        self._hold_ack_pending = False
        self._enter_teleop_after_hold = False
        self._sync_hints_logged = False
        self._sync_started = None
        self._handshake.reset()
        self._arm_sync.reset()
        self._sync_retry.reset()
        self._sync_start_gate.reset()
        self._player.clear()
        self._return_time = self._now_seconds()
        self._return_wall_time = time.monotonic()
        self._chunk_fallback_warned = False
        feedback = self._feedback_target() if self._feedback_is_recent() else None
        self._hold_target = feedback
        self._last_target = feedback
        self._publish_mode_command(publish_command)
        self._publish_mode()

    def _begin_enter_teleop(self) -> None:
        """Hold pose with ack, then request FACTR teleop (explicit handshake)."""
        self._abs_hold_after_teleop_request = True
        self._enter_teleop_after_hold = True
        self._sync_started = time.monotonic()
        self._call_hold_current(require_ack_before_teleop=True)

    def _publish_switch_teleop_if_ready(self) -> None:
        if self._hold_ack_pending or not self._enter_teleop_after_hold:
            return
        if not self._logic.teleop_requested():
            return
        if not self._handshake.aligned_ready():
            self.get_logger().info(
                "enter_teleop: hold_current acked; waiting for SYNCED before "
                "switch_teleop")
            return
        if self._handshake.pending_command() == "switch_teleop":
            return
        self._publish_mode_command("switch_teleop")
        self._handshake.start_teleop()
        self._sync_started = time.monotonic()
        self.get_logger().info(
            "event=enter_teleop state=HANDOVER_SYNC cmd=switch_teleop "
            "after hold_current ack")

    def _call_hold_current(self, *, require_ack_before_teleop: bool) -> None:
        """Clear abs/relative streaming and freeze arms at current pose."""
        if not self._hold_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().warning(
                "hold_current service unavailable; continuing without reset")
            self._hold_ack_pending = False
            if require_ack_before_teleop:
                self._publish_switch_teleop_if_ready()
            return
        self._hold_ack_pending = True
        future = self._hold_client.call_async(Trigger.Request())

        def _done(fut) -> None:
            self._hold_ack_pending = False
            try:
                result = fut.result()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(f"hold_current failed: {exc}")
                if require_ack_before_teleop:
                    self._publish_switch_teleop_if_ready()
                return
            if result is None or not result.success:
                msg = getattr(result, "message", "")
                self.get_logger().warning(f"hold_current rejected: {msg}")
            else:
                self.get_logger().info(
                    "hold_current ok; relative session reset (ack)")
            if require_ack_before_teleop:
                self._publish_switch_teleop_if_ready()

        future.add_done_callback(_done)

    def _joint_states_callback(self, msg: JointState) -> None:
        positions = list(msg.position)
        if len(positions) < 2 * JOINTS_PER_ARM:
            return
        self._joint_feedback = {
            "left": [float(v) for v in positions[:JOINTS_PER_ARM]],
            "right": [float(v) for v in
                      positions[JOINTS_PER_ARM:2 * JOINTS_PER_ARM]],
        }
        self._feedback_received_at = time.monotonic()
        self._sync_start_gate.note_feedback(self._feedback_received_at)
        if self._logic.mode() in (
                ControlModeState.HUMAN, ControlModeState.HANDOVER_SYNC):
            self._publish_handback_status()
        if (self._logic.mode() == ControlModeState.AUTONOMOUS
                and self._return_time is not None):
            self._hold_target = self._feedback_target()
            self._last_target = self._hold_target

    def _feedback_is_recent(self) -> bool:
        return (self._feedback_received_at is not None
                and time.monotonic() - self._feedback_received_at
                <= self._feedback_stale)

    def _feedback_target(self) -> Optional[dict]:
        """Build a hold target from the follower feedback pose."""
        if self._joint_feedback is None:
            return None
        previous = self._last_target or {}
        return {
            "left": list(self._joint_feedback["left"]),
            "right": list(self._joint_feedback["right"]),
            "left_gripper": previous.get("left_gripper", 0.0),
            "right_gripper": previous.get("right_gripper", 0.0),
            "holding_tail": True,
        }

    def _state_callback(self, msg: String) -> None:
        previous_ready = self._handshake.aligned_ready()
        self._handshake.on_state(msg.data)
        if (not previous_ready and self._handshake.aligned_ready()
                and self._logic.mode() == ControlModeState.HANDOVER_SYNC):
            self.get_logger().info(
                f"event=sync_ok state={self._handshake.state()} "
                "aligned_ready=1; stop switch_sync republish")
            self._log_arm_sync_hints()
            if self._logic.teleop_requested():
                self._publish_switch_teleop_if_ready()

    def _sync_progress_callback(self, side: str, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except (TypeError, json.JSONDecodeError):
            return
        outcome = payload.get("outcome")
        text = payload.get("text") or ""
        classified = self._arm_sync.on_progress(side, outcome, text)
        self.get_logger().info(
            f"event=sync_progress side={side} outcome={classified.name} "
            f"text={text[:160]}",
            throttle_duration_sec=1.0)
        if (self._logic.mode() == ControlModeState.HANDOVER_SYNC
                and self._arm_sync.all_deterministic_failed()):
            self._enter_sync_fault(
                "both arms rejected sync (deterministic); "
                + "; ".join(self._arm_sync.operator_hints()))

    def _log_arm_sync_hints(self) -> None:
        for hint in self._arm_sync.operator_hints():
            self.get_logger().error(
                f"sync arm fault (non-blocking for sibling): {hint}")

    def _enter_sync_fault(self, reason: str) -> None:
        if not self._logic.report_sync_fault(reason):
            return
        self._abs_hold_after_teleop_request = False
        self._hold_ack_pending = False
        self._enter_teleop_after_hold = False
        self._sync_started = None
        self._handshake.reset()
        self._sync_retry.reset()
        self._sync_start_gate.reset()
        self._hold_target = None
        self._publish_mode()
        self.get_logger().error(f"event=sync_fail state=FAULT reason={reason}")

    def _wbc_ready_for_sync_start(self) -> bool:
        if not self._wbc_switch_enable:
            return True
        return self._wbc_applied_control_mode == JOINT_DIRECT

    def _fire_initial_switch_sync(self, now: float) -> None:
        self._publish_mode_command("switch_sync")
        self._sync_retry.note_sync_published(now)
        self._handshake.start_sync()
        self._sync_start_gate.mark_fired()
        self._sync_started = now
        self.get_logger().info(
            "event=sync_start_ready state=HANDOVER_SYNC cmd=switch_sync; "
            "waiting for SYNCED then enter_teleop")

    def _poll_sync_start_gate(self, now: float) -> bool:
        """True if still waiting on the gate (caller should not republish)."""
        if not self._sync_start_gate.pending:
            return False
        decision = self._sync_start_gate.evaluate(
            now, wbc_ready=self._wbc_ready_for_sync_start())
        if decision is SyncStartDecision.READY:
            self._fire_initial_switch_sync(now)
            return False
        if decision is SyncStartDecision.TIMEOUT:
            self.get_logger().warning(
                "event=sync_start_timeout state=HANDOVER_SYNC; "
                "JOINT_DIRECT/follower fresh not met; "
                "return then takeover to retry (no switch_sync sent)")
            return False
        return True

    def _sync_timer_callback(self) -> None:
        if self._logic.mode() != ControlModeState.HANDOVER_SYNC:
            return

        now = time.monotonic()
        if self._poll_sync_start_gate(now):
            return

        aligned = self._handshake.aligned_ready()
        dual_terminal = self._arm_sync.dual_terminal()

        # Phase A: sync only — never auto-enter teleop.
        if not self._logic.teleop_requested():
            if aligned or dual_terminal:
                if dual_terminal and not aligned and not self._sync_hints_logged:
                    self._log_arm_sync_hints()
                    self._sync_hints_logged = True
                return
            if not self._sync_auto_republish:
                # Wait for SYNCED / deterministic dual failure / operator
                # re-takeover; do not re-fire switch_sync or exhaust→FAULT.
                return
            if self._sync_retry.exhausted():
                self._enter_sync_fault(
                    "sync republish exhausted without SYNCED; "
                    + "; ".join(self._arm_sync.operator_hints()
                                or ["check leader bounds / domain"]))
                return
            if self._sync_retry.should_republish_sync(
                    now, aligned_ready=False, dual_terminal=False):
                self.get_logger().warning(
                    f"event=sync_retry attempt={self._sync_retry.attempts + 1} "
                    f"state={self._handshake.state()} cmd=switch_sync "
                    f"backoff_s={self._sync_retry.next_backoff_s()}")
                self._publish_mode_command("switch_sync")
                self._sync_retry.note_sync_published(now)
                self._sync_started = now
            return

        # Phase B: operator requested enter_teleop.
        if self._handshake.teleop_ready():
            self._complete_sync()
            return
        self._publish_switch_teleop_if_ready()
        if (self._sync_started is not None
                and now - self._sync_started >= self._sync_timeout):
            pending = self._handshake.pending_command()
            if pending == "switch_teleop" and not self._hold_ack_pending:
                self.get_logger().warning(
                    f"event=teleop_retry state={self._handshake.state()} "
                    f"cmd={pending}")
                self._publish_mode_command(pending)
                self._sync_started = now

    def _complete_sync(self) -> None:
        if self._logic.sync_completed():
            self._abs_hold_after_teleop_request = False
            self._enter_teleop_after_hold = False
            self._hold_ack_pending = False
            self._handshake.reset()
            self._sync_retry.reset()
            self._sync_started = None
            self._publish_mode()
            self.get_logger().info(
                "event=enter_teleop_ok state=HUMAN source=teleop; "
                "relative forwarding on (driver seeds on first/cached frame)")

    def _joint_timer_callback(self) -> None:
        # Sync/teleop/fault: no abs writes (leaders read follower only).
        if not self._logic.should_publish_policy_abs():
            return
        # After return-to-auto: stream hold pose on command_absolute so bridge
        # clears any interpolated chunk and freezes until a fresh chunk arrives.
        if self._return_time is not None:
            if self._hold_target is not None:
                self._publish_policy_abs(
                    self._hold_target["left"], self._hold_target["right"])
            return
        sampled = self._player.sample(self._now_seconds())
        if sampled is not None:
            self._last_target = sampled
            if sampled["holding_tail"]:
                if not self._hold_tail_warned:
                    self.get_logger().warning(
                        "policy chunk ended; holding final joint target")
                    self._hold_tail_warned = True
            else:
                self._hold_tail_warned = False
            if self._legacy_abs_jointstate:
                self._publish_policy_abs(sampled["left"], sampled["right"])
        elif self._last_target is not None and self._legacy_abs_jointstate:
            self._publish_policy_abs(
                self._last_target["left"], self._last_target["right"])

    def _gripper_timer_callback(self) -> None:
        if not self._logic.should_publish_policy_abs():
            return
        if self._return_time is not None:
            return
        sampled = self._player.sample(self._now_seconds())
        if sampled is None:
            sampled = self._last_target
        if sampled is None or "left_gripper" not in sampled:
            return
        self._publish_gripper(
            policy_gripper_value(sampled["left_gripper"], self._invert_gripper),
            policy_gripper_value(
                sampled["right_gripper"], self._invert_gripper))

    def _policy_intention_callback(self, msg: JointState) -> None:
        if not msg.name or len(msg.name) != len(msg.position):
            return
        self._policy_intention_names = [str(n) for n in msg.name]
        self._policy_intention_pos = [float(p) for p in msg.position]
        self._publish_handback_status()

    def _teleop_joint_callback(
            self, msg: JointState, publisher, *, side: str) -> None:
        if len(msg.position) >= JOINTS_PER_ARM:
            leader = [float(v) for v in msg.position[:JOINTS_PER_ARM]]
            if side == "left":
                self._teleop_left = leader
            else:
                self._teleop_right = leader
        if self._logic.mode() == ControlModeState.HUMAN:
            publisher.publish(msg)
            self._publish_handback_status()

    def _teleop_gripper_callback(
            self, msg: JointState, publisher, *, side: str) -> None:
        if side == "right" and msg.position:
            self._teleop_gripper_right = float(msg.position[0])
        if self._logic.mode() == ControlModeState.HUMAN:
            publisher.publish(msg)
            if side == "right":
                self._publish_handback_status()

    def _follower_feedback_snapshot(
            self) -> tuple[Optional[list[str]], Optional[list[float]]]:
        if self._joint_feedback is None:
            return None, None
        pos = (
            list(self._joint_feedback["left"])
            + list(self._joint_feedback["right"]))
        return list(FOLLOWER_JOINT_NAMES), pos

    def _follower_cmd_snapshot(
            self) -> tuple[Optional[list[str]], Optional[list[float]]]:
        mode = self._logic.mode()
        if mode not in (
                ControlModeState.HUMAN, ControlModeState.HANDOVER_SYNC):
            return None, None

        if mode == ControlModeState.HUMAN and (
                self._teleop_left is not None
                and self._teleop_right is not None):
            left_f = apply_joint_mapping(
                self._teleop_left, self._left_signs, self._left_order,
                self._left_offsets)
            right_f = apply_joint_mapping(
                self._teleop_right, self._right_signs, self._right_order,
                self._right_offsets)
        elif self._joint_feedback is not None:
            left_f = list(self._joint_feedback["left"])
            right_f = list(self._joint_feedback["right"])
        else:
            return None, None

        names = list(FOLLOWER_JOINT_NAMES)
        positions = list(left_f) + list(right_f)
        intention = self._policy_intention_names or []
        if "gripper_R" in intention:
            names.append("gripper_R")
            grip = self._teleop_gripper_right
            if grip is None and self._last_target is not None:
                grip = self._last_target.get("right_gripper")
            if grip is not None:
                positions.append(float(grip))
            else:
                return names[:-1], positions
        return names, positions

    def _publish_handback_status(self) -> None:
        if self._logic.mode() not in (
                ControlModeState.HUMAN, ControlModeState.HANDOVER_SYNC):
            return
        cmd_names, cmd_pos = self._follower_cmd_snapshot()
        fb_names, fb_pos = self._follower_feedback_snapshot()
        if cmd_names is None:
            status = evaluate_handback(
                None, None,
                self._policy_intention_names,
                self._policy_intention_pos,
            )
        else:
            status = evaluate_handback(
                cmd_names, cmd_pos,
                self._policy_intention_names,
                self._policy_intention_pos,
                follower_names=fb_names,
                follower_pos=fb_pos,
            )
        self._handback_status_pub.publish(
            String(data=json.dumps(status, separators=(",", ":"))))

    def _forward_policy_chunk(
            self, src: PolicyActionChunk, t0: float,
            left_joints: Sequence[float], right_joints: Sequence[float]) -> None:
        """Publish follower-space chunk for bridge-side interpolation."""
        if not policy_chunk_forward_enabled(self._policy_exec_mode):
            return
        out = PolicyActionChunk()
        out.header.stamp.sec = int(t0)
        out.header.stamp.nanosec = int(round((t0 - int(t0)) * 1e9))
        if out.header.stamp.nanosec >= 1_000_000_000:
            out.header.stamp.sec += 1
            out.header.stamp.nanosec -= 1_000_000_000
        out.policy_version = src.policy_version
        out.chunk_size = src.chunk_size
        out.dt = src.dt
        out.left_joints = list(left_joints)
        out.right_joints = list(right_joints)
        out.left_gripper = list(src.left_gripper)
        out.right_gripper = list(src.right_gripper)
        self._policy_chunk_pub.publish(out)

    def _publish_policy_abs(
            self, left: Sequence[float], right: Sequence[float]) -> None:
        """Legacy Path-B-style ZOH: follower-space → command_absolute."""
        stamp = self.get_clock().now().to_msg()
        self._left_abs_pub.publish(self._joint_message(list(left), stamp))
        self._right_abs_pub.publish(self._joint_message(list(right), stamp))

    def _publish_gripper(self, left: float, right: float) -> None:
        stamp = self.get_clock().now().to_msg()
        self._left_gripper_pub.publish(self._joint_message([left], stamp))
        self._right_gripper_pub.publish(self._joint_message([right], stamp))

    @staticmethod
    def _joint_message(position, stamp) -> JointState:
        msg = JointState()
        msg.header.stamp = stamp
        msg.position = list(position)
        return msg

    def _publish_mode_command(self, value: str) -> None:
        publisher = self._mode_command_pubs.get(value)
        if publisher is None:
            self.get_logger().error(f"unknown mode command {value}")
            return
        publisher.publish(String(data=value))

    def _publish_mode(self) -> None:
        mode = ControlMode()
        mode.header.stamp = self.get_clock().now().to_msg()
        mode.mode = self._logic.mode().name
        mode.source = self._logic.active_source()
        mode.policy_version = self._policy_version
        self._mode_pub.publish(mode)
        self._publish_handback_status()
        self._sync_wbc_control_mode()

    def _ensure_wbc_switch_client(self) -> None:
        if self._wbc_switch_client is not None:
            return
        try:
            from robot_msgs.srv import SwitchControlMode
        except ImportError as exc:
            self.get_logger().warning(
                f"robot_msgs unavailable ({exc}); wbc_switch_enable disabled")
            self._wbc_switch_enable = False
            return
        self._SwitchControlMode = SwitchControlMode
        self._wbc_switch_client = self.create_client(
            SwitchControlMode, self._wbc_switch_service)

    def _sync_wbc_control_mode(self) -> None:
        if not self._wbc_switch_enable:
            return
        desired = desired_control_mode(self._logic.mode().name)
        if desired is None:
            return
        if self._wbc_applied_control_mode == desired:
            return
        self._request_wbc_control_mode(desired)

    def _request_wbc_control_mode(self, control_mode: int) -> None:
        self._ensure_wbc_switch_client()
        if not self._wbc_switch_enable or self._wbc_switch_client is None:
            return
        if self._wbc_switch_inflight:
            return
        if not self._wbc_switch_client.wait_for_service(timeout_sec=0.0):
            self.get_logger().warning(
                f"{self._wbc_switch_service} unavailable; "
                f"deferring control_mode={control_mode}",
                throttle_duration_sec=5.0)
            return
        assert self._SwitchControlMode is not None
        req = self._SwitchControlMode.Request()
        req.control_mode = control_mode
        req.servoing_mode = self._wbc_servoing_mode
        req.arm = ""
        req.rt_group = self._wbc_rt_group
        self._wbc_switch_inflight = True
        future = self._wbc_switch_client.call_async(req)

        def _done(fut) -> None:
            self._wbc_switch_inflight = False
            label = "TRAJECTORY" if control_mode == 0 else "JOINT_DIRECT"
            try:
                resp = fut.result()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    f"switch_control_mode ({label}) failed: {exc}")
                return
            if resp is not None and resp.success:
                self._wbc_applied_control_mode = control_mode
                self.get_logger().info(
                    f"WBC control_mode={label} "
                    f"({self._wbc_servoing_mode}, rt_group={self._wbc_rt_group})")
            else:
                msg = getattr(resp, "message", "no response")
                self.get_logger().warning(
                    f"switch_control_mode ({label}) rejected: {msg}")

        future.add_done_callback(_done)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControlArbiterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
