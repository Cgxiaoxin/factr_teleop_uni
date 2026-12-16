# SPDX-License-Identifier: Apache-2.0
"""ROS 2 bridge: FACTR teleop topics ↔ WBC /control JointCommand."""

from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path
from typing import Sequence

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from robot_msgs.msg import JointCommand
from robot_msgs.srv import GetControlCfg, SwitchControlMode

from wbc_robot_bridge.chunk_interpolator import PreparedChunk, prepare_chunk, sample_dual
from wbc_robot_bridge.home_motion import (
    ConvergenceMonitor,
    HomePlan,
    check_within_limits,
    clamp_scale,
    load_home_pose,
    max_error,
    plan_duration,
)
from wbc_robot_bridge.naming import (
    LEFT_TELEOP_JOINTS,
    RIGHT_TELEOP_JOINTS,
    gripper_wbc_name,
    teleop_joint_names,
    teleop_to_wbc_names,
    wbc_arm_positions,
)
from wbc_robot_bridge.relative_session import ArmSession, N

try:
    from hitl_dagger.msg import PolicyActionChunk
except ImportError:  # pragma: no cover - optional until workspace is built
    PolicyActionChunk = None  # type: ignore[misc, assignment]

CMD_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
STATUS_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
STATE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


# Arm phases published on /follower/arm_status.
PHASE_IDLE = "idle"
PHASE_SWITCHING = "switching"
PHASE_DRAG = "drag"
PHASE_HOMING = "homing"
PHASE_DONE = "done"
PHASE_FAILED = "failed"
_STREAM_BLOCKED = frozenset({PHASE_SWITCHING, PHASE_DRAG, PHASE_HOMING})

# Home presets in config/home_pose.yaml (station x job) -> (service name, UI label).
HOME_PRESETS: dict[str, tuple[str, str]] = {
    "left_load": ("/follower/go_home_left_load", "左侧 · 上料 Home"),
    "left_unload": ("/follower/go_home_left_unload", "左侧 · 下料 Home"),
    "right_load": ("/follower/go_home_right_load", "右侧 · 上料 Home"),
    "right_unload": ("/follower/go_home_right_unload", "右侧 · 下料 Home"),
}
FEEDBACK_FRESH_S = 0.5
STREAM_ACTIVE_S = 0.5
STATUS_PERIOD_S = 0.2


def _positions7(msg: JointState) -> tuple[float, ...] | None:
    if len(msg.position) < N:
        return None
    vals = tuple(float(x) for x in msg.position[:N])
    if not all(math.isfinite(x) for x in vals):
        return None
    return vals


class WbcRobotBridge(Node):
    def __init__(self) -> None:
        super().__init__("wbc_robot_bridge")
        self._svc_group = MutuallyExclusiveCallbackGroup()
        self._cb_group = ReentrantCallbackGroup()

        self.declare_parameter("connect_on_startup", False)
        self.declare_parameter("auto_switch_control_mode", True)
        self.declare_parameter("servoing_mode", "impedance")
        self.declare_parameter("rt_group", "AB")
        self.declare_parameter("teleop_mapping_mode", "relative")
        self.declare_parameter("enable_gripper", True)
        self.declare_parameter("gripper_closed_threshold", 0.5)
        self.declare_parameter("max_delta_per_cycle", 0.2)
        self.declare_parameter("command_timeout_s", 0.5)
        self.declare_parameter("publish_rate_hz", 125.0)
        self.declare_parameter("interpolate_action_chunk", True)
        self.declare_parameter(
            "policy_chunk_topic", "/follower/policy_action_chunk"
        )
        self.declare_parameter("home_pose_file", "")
        self.declare_parameter("home_speed_scale", 0.08)
        self.declare_parameter("home_speed_scale_min", 0.05)
        self.declare_parameter("home_speed_scale_max", 0.10)
        self.declare_parameter("home_converge_tol_rad", 0.025)
        self.declare_parameter("home_converge_hold_s", 0.5)
        self.declare_parameter("home_min_duration_s", 1.0)
        self.declare_parameter("home_fallback_velocity_rad_s", math.pi)
        for side in ("left", "right"):
            self.declare_parameter(f"{side}_joint_order", list(range(N)))
            self.declare_parameter(f"{side}_joint_signs", [1.0] * N)
            self.declare_parameter(f"{side}_joint_offsets", [0.0] * N)
            self.declare_parameter(f"{side}_joint_min", [-math.pi] * N)
            self.declare_parameter(f"{side}_joint_max", [math.pi] * N)

        mode = str(self.get_parameter("teleop_mapping_mode").value)
        self._max_delta = float(self.get_parameter("max_delta_per_cycle").value)
        self._sessions = {
            side: ArmSession(
                order=tuple(self.get_parameter(f"{side}_joint_order").value),
                signs=tuple(self.get_parameter(f"{side}_joint_signs").value),
                offsets=tuple(self.get_parameter(f"{side}_joint_offsets").value),
                mode=mode,
                minimum=tuple(self.get_parameter(f"{side}_joint_min").value),
                maximum=tuple(self.get_parameter(f"{side}_joint_max").value),
                max_delta_per_cycle=self._max_delta,
            )
            for side in ("left", "right")
        }
        self._feedback: dict[str, tuple[float, ...]] = {}
        self._pending: dict[str, tuple[float, ...]] = {}
        self._active_chunk: PreparedChunk | None = None
        self._interpolate_chunk = bool(
            self.get_parameter("interpolate_action_chunk").value
        )
        self._gripper_target: dict[str, float | None] = {"left": None, "right": None}
        self._gripper_sent_closed: dict[str, bool | None] = {"left": None, "right": None}
        self._enable_gripper = bool(self.get_parameter("enable_gripper").value)
        self._grip_thresh = float(self.get_parameter("gripper_closed_threshold").value)
        self._command_timeout_s = float(self.get_parameter("command_timeout_s").value)
        self._last_cmd_time = {side: 0.0 for side in ("left", "right")}
        self._mode_ready = False

        self._arm_lock = threading.RLock()
        self._arm_phase = PHASE_IDLE
        self._arm_message = ""
        self._arm_busy = False
        self._home_task = False
        self._home_preset = ""
        self._task_id = 0
        self._home_cancel = threading.Event()
        self._arm_seq = 0
        self._homed = False
        self._home_plan: HomePlan | None = None
        self._home_t0 = 0.0
        self._home_eta_s = 0.0
        self._home_monitor = ConvergenceMonitor(
            float(self.get_parameter("home_converge_tol_rad").value),
            float(self.get_parameter("home_converge_hold_s").value),
        )
        self._home_scale = clamp_scale(
            float(self.get_parameter("home_speed_scale").value),
            float(self.get_parameter("home_speed_scale_min").value),
            float(self.get_parameter("home_speed_scale_max").value),
        )
        self._feedback_mono: dict[str, float] = {}
        self._last_status_pub = 0.0

        self._joint_cmd_pub = self.create_publisher(
            JointCommand, "/control/joint_command", CMD_QOS
        )
        self._arm_status_pub = self.create_publisher(
            String, "/follower/arm_status", STATUS_QOS
        )
        self._follower_js = {
            side: self.create_publisher(
                JointState, f"/follower/{side}/joint_states", STATE_QOS
            )
            for side in ("left", "right")
        }
        # Combined 14-DoF feedback for HITL arbiter (legacy /gento/joint_states).
        self._follower_js_combined = self.create_publisher(
            JointState, "/follower/joint_states", STATE_QOS
        )
        self._action_applied = {
            side: self.create_publisher(
                JointState, f"/follower/{side}/action_applied", STATE_QOS
            )
            for side in ("left", "right")
        }

        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, STATE_QOS,
            callback_group=self._cb_group,
        )
        for side in ("left", "right"):
            self.create_subscription(
                JointState,
                f"/leader/{side}/command",
                lambda msg, s=side: self._on_leader_command(s, msg),
                CMD_QOS,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                JointState,
                f"/follower/{side}/command_absolute",
                lambda msg, s=side: self._on_absolute_command(s, msg),
                CMD_QOS,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                JointState,
                f"/leader/{side}/gripper_command",
                lambda msg, s=side: self._on_gripper(s, msg),
                CMD_QOS,
                callback_group=self._cb_group,
            )

        if self._interpolate_chunk:
            if PolicyActionChunk is None:
                self.get_logger().error(
                    "interpolate_action_chunk=true but hitl_dagger.msg."
                    "PolicyActionChunk is unavailable; chunk path disabled"
                )
                self._interpolate_chunk = False
            else:
                chunk_topic = str(self.get_parameter("policy_chunk_topic").value)
                self.create_subscription(
                    PolicyActionChunk,
                    chunk_topic,
                    self._on_policy_chunk,
                    CMD_QOS,
                    callback_group=self._cb_group,
                )
                self.get_logger().info(
                    f"action-chunk interpolation enabled on {chunk_topic}"
                )

        self._switch_cli = self.create_client(
            SwitchControlMode, "/control/switch_control_mode",
            callback_group=self._svc_group,
        )
        self._cfg_cli = self.create_client(
            GetControlCfg, "/control/get_control_cfg", callback_group=self._svc_group
        )
        self._hold_cli = self.create_client(
            Trigger, "/control/hold", callback_group=self._svc_group
        )
        self._gripper_cli = {
            side: self.create_client(
                SetBool,
                f"/control/grippers/{gripper_wbc_name(side)}/set_closed",
                callback_group=self._svc_group,
            )
            for side in ("left", "right")
        }

        self.create_service(
            SetBool, "/follower/drag", self._handle_drag,
            callback_group=self._svc_group,
        )
        for _preset, (_srv, _label) in HOME_PRESETS.items():
            self.create_service(
                Trigger, _srv,
                lambda req, resp, p=_preset: self._handle_go_home(req, resp, p),
                callback_group=self._svc_group,
            )
        self.create_service(
            Trigger, "/follower/hold_current", self._handle_hold,
            callback_group=self._svc_group,
        )
        self.create_service(
            Trigger, "/follower/stop_motion", self._handle_hold,
            callback_group=self._svc_group,
        )
        self.create_service(
            Trigger, "/follower/emergency_stop", self._handle_hold,
            callback_group=self._svc_group,
        )

        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self.create_timer(1.0 / rate, self._tick, callback_group=self._cb_group)

        self._switch_inflight = False
        self._connect_timer = None
        self._publish_arm_status()
        if bool(self.get_parameter("connect_on_startup").value):
            self._connect_attempts = 0
            auto_switch = bool(self.get_parameter("auto_switch_control_mode").value)
            if auto_switch:
                self._connect_timer = self.create_timer(
                    0.5, self._try_connect_once, callback_group=self._svc_group
                )
            else:
                self.get_logger().info(
                    "auto_switch_control_mode=false; waiting for /control "
                    "without switch_control_mode"
                )
                self._connect_timer = self.create_timer(
                    0.5, self._wait_control_ready_once, callback_group=self._svc_group
                )
        else:
            self.get_logger().info(
                "connect_on_startup=false; call switch_control_mode externally "
                "or restart with connect_on_startup:=true"
            )
            self._mode_ready = True  # allow publishing; WBC may already be in JOINT_DIRECT

    def _wait_control_ready_once(self) -> None:
        if self._mode_ready:
            if self._connect_timer is not None:
                self._connect_timer.cancel()
            return
        self._connect_attempts += 1
        if self._connect_attempts > 40:
            self.get_logger().error(
                "/control/switch_control_mode not available after retries"
            )
            if self._connect_timer is not None:
                self._connect_timer.cancel()
            return
        if not self._switch_cli.wait_for_service(timeout_sec=0.0):
            if self._connect_attempts % 10 == 1:
                self.get_logger().warn("waiting for /control (no mode switch)")
            return
        self._mode_ready = True
        if self._connect_timer is not None:
            self._connect_timer.cancel()
        self.get_logger().info("WBC /control ready (bridge did not switch mode)")

    def _try_connect_once(self) -> None:
        if self._mode_ready:
            if self._connect_timer is not None:
                self._connect_timer.cancel()
            return
        if self._switch_inflight:
            return
        self._connect_attempts += 1
        if self._connect_attempts > 40:
            self.get_logger().error("switch_control_mode failed after retries")
            if self._connect_timer is not None:
                self._connect_timer.cancel()
            return
        if not self._switch_cli.wait_for_service(timeout_sec=0.0):
            if self._connect_attempts % 10 == 1:
                self.get_logger().warn("waiting for /control/switch_control_mode")
            return
        req = SwitchControlMode.Request()
        req.control_mode = SwitchControlMode.Request.JOINT_DIRECT
        req.servoing_mode = str(self.get_parameter("servoing_mode").value)
        req.arm = ""
        req.rt_group = str(self.get_parameter("rt_group").value)
        self._switch_inflight = True
        future = self._switch_cli.call_async(req)
        future.add_done_callback(self._on_switch_done)

    def _on_switch_done(self, future) -> None:
        self._switch_inflight = False
        try:
            resp = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"switch_control_mode exception: {exc}")
            return
        if resp is not None and resp.success:
            self._mode_ready = True
            if self._connect_timer is not None:
                self._connect_timer.cancel()
            self.get_logger().info(
                f"WBC JOINT_DIRECT ready ({self.get_parameter('servoing_mode').value})"
            )
        else:
            msg = getattr(resp, "message", "no response")
            self.get_logger().error(f"switch_control_mode failed: {msg}")

    def _on_joint_states(self, msg: JointState) -> None:
        stamp = msg.header.stamp
        for side in ("left", "right"):
            pos = wbc_arm_positions(msg.name, msg.position, side)
            if pos is None:
                continue
            self._feedback[side] = pos
            self._feedback_mono[side] = time.monotonic()
            out = JointState()
            out.header.stamp = stamp
            out.name = list(teleop_joint_names(side))
            out.position = list(pos)
            self._follower_js[side].publish(out)
        if "left" in self._feedback and "right" in self._feedback:
            combined = JointState()
            combined.header.stamp = stamp
            combined.name = list(LEFT_TELEOP_JOINTS) + list(RIGHT_TELEOP_JOINTS)
            combined.position = list(self._feedback["left"]) + list(
                self._feedback["right"]
            )
            self._follower_js_combined.publish(combined)

    def _clear_active_chunk(self) -> None:
        """Single-pose / teleop paths own the stream; drop interpolated trajectory."""
        self._active_chunk = None

    def _stamp_to_t0_mono(self, stamp) -> float:
        """Map ROS header stamp into monotonic domain for sample(now)."""
        mono_now = time.monotonic()
        stamp_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        if stamp_s <= 0.0 or not math.isfinite(stamp_s):
            return mono_now
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        return mono_now - (ros_now - stamp_s)

    def _on_policy_chunk(self, msg) -> None:
        if not self._interpolate_chunk or self._stream_blocked():
            return
        t0_mono = self._stamp_to_t0_mono(msg.header.stamp)
        prepared = prepare_chunk(
            msg.left_joints,
            msg.right_joints,
            chunk_size=int(msg.chunk_size),
            dt=float(msg.dt),
            minimum_l=self._sessions["left"].minimum,
            maximum_l=self._sessions["left"].maximum,
            minimum_r=self._sessions["right"].minimum,
            maximum_r=self._sessions["right"].maximum,
            max_delta=self._max_delta,
            t0_mono=t0_mono,
        )
        if prepared is None:
            self.get_logger().warning(
                "rejecting policy action chunk (shape/limits/max_delta)",
                throttle_duration_sec=1.0,
            )
            return
        self._active_chunk = prepared
        # Seed pending immediately so first tick is not empty.
        left, right = sample_dual(prepared, time.monotonic())
        self._pending["left"] = left
        self._pending["right"] = right
        self._sessions["left"].last_command = left
        self._sessions["right"].last_command = right
        # Absolute chunk owns both arms; clear relative seeds.
        for side in ("left", "right"):
            self._sessions[side].leader_prev = None
            self._sessions[side].leader_cont_ref = None
            self._sessions[side].follower_ref = None
            self._last_cmd_time[side] = self.get_clock().now().nanoseconds * 1e-9
            self._publish_applied(side, self._pending[side], msg.header.stamp)

    def _on_leader_command(self, side: str, msg: JointState) -> None:
        if self._stream_blocked():
            return
        leader = _positions7(msg)
        if leader is None:
            self.get_logger().warn(f"{side} leader command rejected: need 7 finite positions")
            return
        self._clear_active_chunk()
        try:
            mapped = self._sessions[side].map_leader(
                leader, self._feedback.get(side)
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"{side} map_leader failed: {exc}")
            return
        self._pending[side] = mapped
        self._last_cmd_time[side] = self.get_clock().now().nanoseconds * 1e-9
        self._publish_applied(side, mapped, msg.header.stamp)

    def _on_absolute_command(self, side: str, msg: JointState) -> None:
        if self._stream_blocked():
            return
        follower = _positions7(msg)
        if follower is None:
            self.get_logger().warn(f"{side} absolute command rejected")
            return
        # Path B single-pose ZOH; do not fight an active interpolated chunk.
        self._clear_active_chunk()
        mapped = self._sessions[side].accept_absolute(follower)
        self._pending[side] = mapped
        self._last_cmd_time[side] = self.get_clock().now().nanoseconds * 1e-9
        self._publish_applied(side, mapped, msg.header.stamp)

    def _on_gripper(self, side: str, msg: JointState) -> None:
        if self._stream_blocked() or not self._enable_gripper or not msg.position:
            return
        opening = float(msg.position[0])
        if not math.isfinite(opening):
            return
        self._gripper_target[side] = max(0.0, min(1.0, opening))

    def _publish_applied(self, side: str, positions: Sequence[float], stamp) -> None:
        out = JointState()
        out.header.stamp = stamp
        out.name = list(teleop_joint_names(side))
        out.position = list(positions)
        self._action_applied[side].publish(out)

    def _tick(self) -> None:
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        if self._arm_phase == PHASE_HOMING:
            self._tick_home(ros_now)
        elif self._stream_blocked():
            self._pending.clear()
        if self._active_chunk is not None:
            left, right = sample_dual(self._active_chunk, time.monotonic())
            self._pending["left"] = left
            self._pending["right"] = right
            self._sessions["left"].last_command = left
            self._sessions["right"].last_command = right
            # Keep streaming while holding the final knot (below joint_direct_timeout).
            self._last_cmd_time["left"] = ros_now
            self._last_cmd_time["right"] = ros_now

        names: list[str] = []
        positions: list[float] = []
        for side in ("left", "right"):
            if side not in self._pending:
                continue
            if ros_now - self._last_cmd_time[side] > self._command_timeout_s:
                # Stop streaming this arm; WBC holds last target.
                self._pending.pop(side, None)
                continue
            names.extend(teleop_to_wbc_names(side))
            positions.extend(self._pending[side])
        if names and self._mode_ready:
            cmd = JointCommand()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.name = names
            cmd.position = positions
            self._joint_cmd_pub.publish(cmd)
        self._tick_grippers()

    def _tick_grippers(self) -> None:
        if not self._enable_gripper:
            return
        for side, opening in self._gripper_target.items():
            if opening is None:
                continue
            closed = opening < self._grip_thresh
            if self._gripper_sent_closed[side] is closed:
                continue
            cli = self._gripper_cli[side]
            if not cli.service_is_ready():
                continue
            req = SetBool.Request()
            req.data = closed
            future = cli.call_async(req)
            # Optimistically remember; failures can retry next tick if we clear on fail.
            self._gripper_sent_closed[side] = closed
            future.add_done_callback(
                lambda f, s=side, c=closed: self._on_gripper_done(s, c, f)
            )

    def _on_gripper_done(self, side: str, closed: bool, future) -> None:
        try:
            resp = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"gripper {side} failed: {exc}")
            self._gripper_sent_closed[side] = None
            return
        if resp is None or not resp.success:
            self.get_logger().warn(
                f"gripper {side} set_closed={closed} rejected: "
                f"{getattr(resp, 'message', '')}"
            )
            self._gripper_sent_closed[side] = None

    # ------------------------------------------------------------------ drag / home
    def _stream_blocked(self) -> bool:
        return self._arm_phase in _STREAM_BLOCKED

    def _status_payload(self) -> dict:
        progress = 0.0
        eta = 0.0
        plan = self._home_plan
        if self._arm_phase == PHASE_HOMING and plan is not None:
            t = time.monotonic() - self._home_t0
            progress = plan.progress(t)
            eta = max(plan.duration - t, 0.0)
        elif self._arm_phase == PHASE_DONE:
            progress = 1.0
        return {
            "phase": self._arm_phase,
            "message": self._arm_message,
            "progress": round(progress, 3),
            "eta_s": round(eta, 1),
            "speed_scale": self._home_scale,
            "homed": self._homed,
            "home_preset": self._home_preset,
            "seq": self._arm_seq,
        }

    def _publish_arm_status(self) -> None:
        msg = String()
        msg.data = json.dumps(self._status_payload(), ensure_ascii=False)
        self._arm_status_pub.publish(msg)
        self._last_status_pub = time.monotonic()

    def _set_phase(self, phase: str, message: str = "") -> None:
        with self._arm_lock:
            self._arm_phase = phase
            self._arm_message = message
            self._arm_seq += 1
            if phase != PHASE_SWITCHING:
                # Task finished (or never started): free the slot atomically with
                # the phase change so the UI can issue the next command at once.
                self._arm_busy = False
                self._home_task = False
            if phase in (PHASE_DRAG, PHASE_SWITCHING, PHASE_HOMING):
                self._homed = False
            elif phase == PHASE_DONE:
                self._homed = True
            self._publish_arm_status()
        if message:
            self.get_logger().info(f"arm phase={phase}: {message}")

    def _streaming_active(self) -> bool:
        ros_now = self.get_clock().now().nanoseconds * 1e-9
        return any(
            ros_now - self._last_cmd_time[side] < STREAM_ACTIVE_S
            for side in ("left", "right")
        )

    def _fresh_feedback(self) -> dict[str, tuple[float, ...]] | None:
        now = time.monotonic()
        out = {}
        for side in ("left", "right"):
            pos = self._feedback.get(side)
            stamp = self._feedback_mono.get(side)
            if pos is None or stamp is None or now - stamp > FEEDBACK_FRESH_S:
                return None
            out[side] = pos
        return out

    def _precheck_arm_task(self) -> str | None:
        if not self._mode_ready:
            return "WBC 尚未就绪"
        if not self._switch_cli.service_is_ready():
            return "/control/switch_control_mode 不可用"
        if self._arm_busy or self._arm_phase in (PHASE_SWITCHING, PHASE_HOMING):
            return "从臂正在切换或回 Home，请稍候"
        if self._streaming_active():
            return "遥操指令正在下发，请先停止遥操"
        return None

    def _home_pose_path(self) -> str:
        configured = str(self.get_parameter("home_pose_file").value).strip()
        if configured:
            return configured
        try:
            from ament_index_python.packages import get_package_share_directory

            path = Path(get_package_share_directory("wbc_robot_bridge")) / "config/home_pose.yaml"
            if path.is_file():
                return str(path)
        except Exception:  # noqa: BLE001
            pass
        return str(Path(__file__).resolve().parents[1] / "config" / "home_pose.yaml")

    def _handle_drag(self, request, response):
        with self._arm_lock:
            err = self._precheck_arm_task()
            if err is None:
                if request.data and self._arm_phase == PHASE_DRAG:
                    err = "已在拖拽模式"
                elif not request.data and self._arm_phase != PHASE_DRAG:
                    err = "当前不在拖拽模式"
            if err is not None:
                response.success = False
                response.message = err
                return response
            self._arm_busy = True
            self._task_id += 1
            task_id = self._task_id
            self._set_phase(
                PHASE_SWITCHING, "进入拖拽..." if request.data else "结束拖拽..."
            )
        threading.Thread(
            target=self._drag_worker, args=(bool(request.data), task_id), daemon=True
        ).start()
        response.success = True
        response.message = "drag enter requested" if request.data else "drag exit requested"
        return response

    def _handle_go_home(self, request, response, preset: str = "left_load"):  # noqa: ARG002
        label = HOME_PRESETS[preset][1]
        with self._arm_lock:
            err = self._precheck_arm_task()
            pose = None
            if err is None and self._fresh_feedback() is None:
                err = "关节反馈不新鲜，无法回 Home"
            if err is None:
                try:
                    pose = load_home_pose(self._home_pose_path(), preset)
                    err = check_within_limits(
                        pose,
                        {s: self._sessions[s].minimum for s in ("left", "right")},
                        {s: self._sessions[s].maximum for s in ("left", "right")},
                    )
                except (OSError, ValueError) as exc:
                    err = f"Home 位姿配置错误: {exc}"
            if err is not None:
                response.success = False
                response.message = err
                return response
            was_drag = self._arm_phase == PHASE_DRAG
            self._arm_busy = True
            self._home_task = True
            self._home_cancel.clear()
            self._home_preset = preset
            self._task_id += 1
            task_id = self._task_id
            self._set_phase(PHASE_SWITCHING, f"准备回{label}...")
        threading.Thread(
            target=self._home_worker, args=(pose, was_drag, task_id), daemon=True
        ).start()
        response.success = True
        response.message = f"go_home started ({preset})"
        return response

    def _switch_blocking(self, servoing_mode: str, timeout_s: float = 8.0) -> tuple[bool, str]:
        req = SwitchControlMode.Request()
        req.control_mode = SwitchControlMode.Request.JOINT_DIRECT
        req.servoing_mode = servoing_mode
        req.arm = ""
        req.rt_group = ""
        return self._call_blocking(self._switch_cli, req, timeout_s)

    def _call_blocking(self, client, req, timeout_s: float):
        """Call a service from a worker thread; the executor delivers the reply."""
        done = threading.Event()
        holder: dict = {}

        def _cb(fut) -> None:
            holder["fut"] = fut
            done.set()

        try:
            client.call_async(req).add_done_callback(_cb)
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)
        if not done.wait(timeout_s):
            return False, "服务调用超时"
        try:
            resp = holder["fut"].result()
        except Exception as exc:  # noqa: BLE001
            return False, str(exc)
        if resp is None:
            return False, "无响应"
        ok = bool(getattr(resp, "success", False))
        return ok, str(getattr(resp, "message", ""))

    def _reset_streaming_state(self) -> None:
        self._clear_active_chunk()
        self._pending.clear()
        for side in ("left", "right"):
            self._sessions[side].reset()

    def _drag_worker(self, enter: bool, task_id: int) -> None:
        try:
            self._reset_streaming_state()
            mode = "drag" if enter else str(self.get_parameter("servoing_mode").value)
            ok, msg = self._switch_blocking(mode)
            if ok:
                self._reset_streaming_state()
                self._set_phase(PHASE_DRAG if enter else PHASE_IDLE,
                                "拖拽中" if enter else "已结束拖拽")
            else:
                # State is uncertain after a failed switch; keep drag blocked
                # when exiting so streaming cannot hit a drag-mode arm.
                self._set_phase(
                    PHASE_FAILED if enter else PHASE_DRAG,
                    f"{'进入' if enter else '结束'}拖拽失败: {msg}",
                )
        except Exception as exc:  # noqa: BLE001
            self._set_phase(PHASE_FAILED, f"拖拽切换异常: {exc}")
        finally:
            self._release_if_stuck(task_id)

    def _release_if_stuck(self, task_id: int) -> None:
        with self._arm_lock:
            if self._arm_phase == PHASE_SWITCHING and self._task_id == task_id:
                self._set_phase(PHASE_FAILED, "从臂任务异常结束")

    def _velocity_limits(self) -> dict[str, tuple[float, ...]]:
        fallback = float(self.get_parameter("home_fallback_velocity_rad_s").value)
        limits = {s: [fallback] * N for s in ("left", "right")}
        if self._cfg_cli.service_is_ready():
            req = GetControlCfg.Request()
            done = threading.Event()
            holder: dict = {}
            self._cfg_cli.call_async(req).add_done_callback(
                lambda f: (holder.setdefault("f", f), done.set())
            )
            if done.wait(2.0):
                try:
                    resp = holder["f"].result()
                    table = dict(zip(resp.velocity_limit_names, resp.velocity_limits))
                    for side, names in (
                        ("left", teleop_to_wbc_names("left")),
                        ("right", teleop_to_wbc_names("right")),
                    ):
                        for i, name in enumerate(names):
                            v = float(table.get(name, 0.0))
                            if math.isfinite(v) and v > 0.0:
                                limits[side][i] = v
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().warn(f"get_control_cfg failed: {exc}")
        return {s: tuple(v) for s, v in limits.items()}

    def _home_worker(self, goal, was_drag: bool, task_id: int) -> None:
        try:
            if was_drag:
                self._reset_streaming_state()
                ok, msg = self._switch_blocking(str(self.get_parameter("servoing_mode").value))
                if not ok:
                    self._set_phase(PHASE_DRAG, f"退出拖拽失败: {msg}")
                    return
                time.sleep(0.4)
            if self._home_cancel.is_set():
                self._set_phase(PHASE_IDLE, "回 Home 已取消")
                return
            limits = self._velocity_limits()
            deadline = time.monotonic() + 2.0
            start = self._fresh_feedback()
            while start is None and time.monotonic() < deadline:
                time.sleep(0.05)
                start = self._fresh_feedback()
            if start is None:
                self._set_phase(PHASE_FAILED, "关节反馈不新鲜，已放弃回 Home")
                return
            duration = plan_duration(
                start, goal, limits, self._home_scale,
                float(self.get_parameter("home_min_duration_s").value),
            )
            if self._enable_gripper:
                for side in ("left", "right"):
                    self._gripper_target[side] = 1.0
            with self._arm_lock:
                if self._home_cancel.is_set() or self._arm_phase != PHASE_SWITCHING:
                    if self._arm_phase == PHASE_SWITCHING:
                        self._set_phase(PHASE_IDLE, "回 Home 已取消")
                    return  # aborted by stop_motion / emergency_stop
                self._reset_streaming_state()
                self._home_monitor.reset()
                self._home_plan = HomePlan(start, goal, duration)
                self._home_t0 = time.monotonic()
                self._set_phase(
                    PHASE_HOMING,
                    f"回{HOME_PRESETS.get(self._home_preset, ('', 'Home'))[1]} 中，"
                    f"速度 {self._home_scale * 100:.0f}%，预计 {duration:.1f}s",
                )
        except Exception as exc:  # noqa: BLE001
            self._set_phase(PHASE_FAILED, f"回 Home 异常: {exc}")
        finally:
            self._release_if_stuck(task_id)

    def _abort_home(self, message: str) -> None:
        with self._arm_lock:
            self._home_plan = None
            self._pending.clear()
            self._last_cmd_time = {"left": 0.0, "right": 0.0}
            for side in ("left", "right"):
                self._sessions[side].reset()
            self._set_phase(PHASE_FAILED, message)
        if self._hold_cli.service_is_ready():
            self._hold_cli.call_async(Trigger.Request())

    def _tick_home(self, ros_now: float) -> None:
        with self._arm_lock:
            plan = self._home_plan
            if self._arm_phase != PHASE_HOMING or plan is None:
                return
            now = time.monotonic()
            t = now - self._home_t0
            feedback = self._fresh_feedback()
            if feedback is None:
                self._abort_home("回 Home 中关节反馈丢失，已保持当前位置")
                return
            target = plan.sample(t)
            for side in ("left", "right"):
                session = self._sessions[side]
                cmd = tuple(
                    min(max(v, lo), hi)
                    for v, lo, hi in zip(target[side], session.minimum, session.maximum)
                )
                self._pending[side] = cmd
                session.last_command = cmd
                self._last_cmd_time[side] = ros_now
            if t >= plan.duration and self._home_monitor.update(now, feedback, plan.goal):
                self._home_plan = None
                self._pending.clear()
                for side in ("left", "right"):
                    self._sessions[side].reset()
                self._last_cmd_time = {"left": 0.0, "right": 0.0}
                self._set_phase(PHASE_DONE, "已到达 Home")
                return
            if t > plan.timeout():
                err = max_error(feedback, plan.goal)
                self._abort_home(f"回 Home 超时，最大误差 {err:.3f} rad，已保持当前位置")
                return
            if now - self._last_status_pub >= STATUS_PERIOD_S:
                self._publish_arm_status()

    def _handle_hold(self, request, response):  # noqa: ARG002
        with self._arm_lock:
            if self._arm_phase == PHASE_HOMING:
                self._home_plan = None
                self._set_phase(PHASE_IDLE, "回 Home 已被中止")
            elif self._home_task:
                self._home_cancel.set()
        self._clear_active_chunk()
        for side in ("left", "right"):
            self._pending.pop(side, None)
            self._sessions[side].reset()
        if not self._hold_cli.service_is_ready():
            response.success = False
            response.message = "/control/hold unavailable"
            return response
        # Fire-and-forget hold; local streaming already stopped.
        self._hold_cli.call_async(Trigger.Request())
        response.success = True
        response.message = "hold requested; local streaming cleared"
        return response


def main(args=None) -> None:
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init(args=args)
    node = WbcRobotBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
