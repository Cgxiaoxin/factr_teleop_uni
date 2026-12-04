# SPDX-License-Identifier: Apache-2.0
"""ROS 2 bridge: FACTR teleop topics ↔ WBC /control JointCommand."""

from __future__ import annotations

import math
import time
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
from std_srvs.srv import SetBool, Trigger

from robot_msgs.msg import JointCommand
from robot_msgs.srv import SwitchControlMode

from wbc_robot_bridge.chunk_interpolator import PreparedChunk, prepare_chunk, sample_dual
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
STATE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)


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

        self._joint_cmd_pub = self.create_publisher(
            JointCommand, "/control/joint_command", CMD_QOS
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
        if not self._interpolate_chunk:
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
        if not self._enable_gripper or not msg.position:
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

    def _handle_hold(self, request, response):  # noqa: ARG002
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
