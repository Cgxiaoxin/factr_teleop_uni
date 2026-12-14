"""ROS adapter to native WBC; does not call /control/switch_control_mode (arbiter owns mode)."""

from __future__ import annotations

import logging
import math
import threading
import time
from dataclasses import dataclass

import numpy as np

from policy_mpc_client.trajectory_builder import (
    ARM_NAMES,
    build_inference_joint_trajectory,
    policy_gripper_to_opening,
)

LOGGER = logging.getLogger("policy_mpc_client.wbc_adapter")

RIGHT_CLOSED_FEEDBACK_RAD = 1.212
RIGHT_OPEN_RAD = 0.097
RIGHT_MAX_COMMAND_RAD = 1.44


def opening_to_policy_state(opening: float) -> float:
    raw_delta = (1.0 - float(opening)) * (RIGHT_MAX_COMMAND_RAD - RIGHT_OPEN_RAD)
    return float(np.clip(raw_delta / (RIGHT_CLOSED_FEEDBACK_RAD - RIGHT_OPEN_RAD), 0.0, 1.0))


def opening_to_policy_command(opening: float) -> float:
    raw = RIGHT_OPEN_RAD + (1.0 - float(opening)) * (RIGHT_MAX_COMMAND_RAD - RIGHT_OPEN_RAD)
    if raw <= RIGHT_OPEN_RAD + 1e-7:
        return 0.0
    return float(np.clip(raw / 1.6, 0.0, 0.9))


def plan_inference_trajectory(
    *,
    action: np.ndarray,
    future: list[tuple[int, np.ndarray]],
    action_hz: float,
    include_gripper: bool = True,
) -> dict:
    """Pure publish_action trajectory assembly (no ROS spin)."""
    return build_inference_joint_trajectory(
        action=action,
        future=future,
        action_hz=action_hz,
        include_gripper=include_gripper,
    )


def trajectory_dict_to_msg(spec: dict, *, stamp_msg=None):
    """Convert builder dict to robot_msgs/Trajectory (lazy rclpy import)."""
    from builtin_interfaces.msg import Duration, Time
    from robot_msgs.msg import Trajectory, TrajectoryPoint

    message = Trajectory()
    if stamp_msg is not None:
        message.header.stamp = stamp_msg
    else:
        message.header.stamp = Time()
    message.source = Trajectory.INFERENCE
    message.joint_names = list(spec["joint_names"])
    for pt in spec["points"]:
        point = TrajectoryPoint()
        seconds = float(pt["time_from_start_s"])
        ns = round(seconds * 1e9)
        # robot_msgs: Duration[<=1] — must be a sequence (wired wbc_backend).
        point.time_from_start = [Duration(sec=ns // 10**9, nanosec=ns % 10**9)]
        point.joint_point.positions = list(pt["positions_rad"])
        message.points.append(point)
    return message


@dataclass
class Sample:
    position: float
    received: float
    stamp_ns: int
    velocity: float | None = None
    effort: float | None = None


def diagnostic_level(status) -> int:
    value = status.level
    return value[0] if isinstance(value, bytes) else int(value)


class WbcAdapter:
    """Policy client WBC surface: trajectory publish + joint feedback only.

    The control arbiter must already have switched native WBC to TRAJECTORY mode.
    This adapter never calls ``/control/switch_control_mode``.
    """

    def __init__(
        self,
        *,
        action_hz: float = 30.0,
        wait_timeout: float = 30.0,
        max_age: float = 0.5,
        enable_prepare_ptp: bool = False,
    ) -> None:
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from robot_msgs.msg import Trajectory
        from robot_msgs.srv import GetControlCfg
        from sensor_msgs.msg import JointState
        from std_srvs.srv import Trigger

        self.enable_prepare_ptp = bool(enable_prepare_ptp)
        self._connected = False
        self.action_hz = float(action_hz)
        self.wait_timeout = float(wait_timeout)
        self.max_age = float(max_age)
        self.lock = threading.RLock()
        self.positions: dict[str, Sample] = {}
        self.commands: dict[str, Sample] = {}
        self.external_effort: dict[str, float] = {}
        self.fault: str | None = None
        self._last_native_warning = None
        self._last_native_warning_at = float("-inf")
        self._spin_error: BaseException | None = None
        self._future: list[tuple[int, np.ndarray]] = []
        self._closed = False
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("policy_mpc_wbc_adapter", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.subscriptions = [
            self.node.create_subscription(JointState, "/joint_states", self._state, 10),
            self.node.create_subscription(JointState, "/joint_command", self._command, 10),
            self.node.create_subscription(JointState, "/joint_external_effort", self._effort, 10),
            self.node.create_subscription(DiagnosticArray, "/control/diagnostics", self._diagnostics, 10),
            self.node.create_subscription(
                DiagnosticStatus,
                "/control/fault",
                self._health,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            ),
        ]
        self.publisher = self.node.create_publisher(Trajectory, "/control/trajectory", 1)
        self.intention_publisher = self.node.create_publisher(
            JointState, "/skye/policy_intention", 10
        )
        self.cfg_client = self.node.create_client(GetControlCfg, "/control/get_control_cfg")
        self.hold_client = self.node.create_client(Trigger, "/control/hold")
        self.thread = threading.Thread(target=self._spin, name="policy-wbc-feedback", daemon=True)
        self.thread.start()

    def _spin(self) -> None:
        from rclpy.executors import ExternalShutdownException, ShutdownException

        try:
            self.executor.spin()
        except (ExternalShutdownException, ShutdownException):
            pass
        except BaseException as exc:
            self._spin_error = exc
            LOGGER.exception("Policy WBC ROS feedback thread failed")

    def _update(self, message, target: dict[str, Sample]) -> None:
        now = time.monotonic()
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        with self.lock:
            for i, name in enumerate(message.name):
                if i < len(message.position) and math.isfinite(message.position[i]):
                    target[name] = Sample(
                        float(message.position[i]),
                        now,
                        stamp,
                        float(message.velocity[i]) if i < len(message.velocity) else None,
                        float(message.effort[i]) if i < len(message.effort) else None,
                    )

    def _state(self, message) -> None:
        self._update(message, self.positions)

    def _command(self, message) -> None:
        self._update(message, self.commands)

    def _effort(self, message) -> None:
        with self.lock:
            self.external_effort.update(zip(message.name, message.effort))

    def _health(self, status) -> None:
        warning = None
        with self.lock:
            if diagnostic_level(status) >= 2:
                self.fault = status.message
            elif diagnostic_level(status) == 0:
                self.fault = None
                self._last_native_warning = None
            elif diagnostic_level(status) == 1:
                now = time.monotonic()
                if (
                    status.message != getattr(self, "_last_native_warning", None)
                    or now - getattr(self, "_last_native_warning_at", float("-inf")) >= 5.0
                ):
                    warning = status.message
                    self._last_native_warning = status.message
                    self._last_native_warning_at = now
        if warning:
            LOGGER.warning("Native WBC warning: %s", warning)

    def _diagnostics(self, message) -> None:
        for status in message.status:
            if diagnostic_level(status) >= 1:
                self._health(status)

    def _wait(self, future, timeout: float):
        deadline = time.monotonic() + timeout
        while not future.done():
            if not self.context.ok():
                raise RuntimeError("Native WBC ROS context was shut down")
            if self._spin_error:
                raise RuntimeError("Native WBC ROS feedback thread failed") from self._spin_error
            if time.monotonic() >= deadline:
                raise TimeoutError("Native WBC operation did not complete before its deadline")
            time.sleep(0.01)
        return future.result()

    def _call(self, client, request, timeout=None):
        timeout = self.wait_timeout if timeout is None else timeout
        deadline = time.monotonic() + timeout
        while not client.wait_for_service(timeout_sec=0.2):
            if not self.context.ok():
                raise RuntimeError("Native WBC ROS context was shut down")
            if self._spin_error:
                raise RuntimeError("Native WBC ROS feedback thread failed") from self._spin_error
            if client is self.cfg_client and self.fault:
                raise RuntimeError(f"Native WBC startup failed: {self.fault}")
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Native WBC service unavailable: {client.srv_name}")
        result = self._wait(client.call_async(request), max(0.01, deadline - time.monotonic()))
        if not result.success:
            raise RuntimeError(f"Native WBC operation failed: {result.message}")
        return result

    def _samples(self, names, *, commands: bool = False, max_age: float | None = None):
        now = time.monotonic()
        max_age = self.max_age if max_age is None else max_age
        with self.lock:
            if self._spin_error:
                raise RuntimeError("Native WBC ROS feedback thread failed") from self._spin_error
            if self.fault:
                raise RuntimeError(f"Native WBC fault: {self.fault}")
            source = self.commands if commands else self.positions
            result = []
            for name in names:
                sample = source.get(name)
                if sample is None or now - sample.received > max_age:
                    label = "command" if commands else "feedback"
                    raise RuntimeError(f"Missing or stale native WBC {label}: {name}")
                result.append(sample)
            return result

    def link(self, *args, **kwargs) -> int:
        from robot_msgs.srv import GetControlCfg

        cfg = self._call(self.cfg_client, GetControlCfg.Request())
        if cfg.rt_group != "AB" or not set(ARM_NAMES).issubset(cfg.joint_names):
            raise RuntimeError("Native WBC must expose the Gento 14-joint AB model")
        deadline = time.monotonic() + self.wait_timeout
        while True:
            try:
                self._samples(ARM_NAMES + ["gripper_R"])
                break
            except RuntimeError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.05)
        self._connected = True
        return 0

    def get_robot_type(self) -> str:
        return "Gento via native C++ WBC"

    def get_controller_version(self) -> str:
        return "owned_by_native_wbc"

    def get_sdk_version(self) -> str:
        return "owned_by_native_wbc"

    def get_rt_dict(self) -> dict:
        samples = self._samples(ARM_NAMES)

        def available(values):
            return None if any(value is None for value in values) else values

        with self.lock:
            result = {"frame_serial": None, "source": "native_wbc_ros", "arms": []}
            for arm in range(2):
                names = ARM_NAMES[arm * 7 : arm * 7 + 7]
                measured = samples[arm * 7 : arm * 7 + 7]
                commanded = [self.commands.get(name) for name in names]
                result["arms"].append(
                    {
                        "state": {"cur": None, "cmd": None, "err": None},
                        "fb": {
                            "fb_pos": np.rad2deg([s.position for s in measured]).tolist(),
                            "fb_vel": available(
                                [
                                    None if s.velocity is None else math.degrees(s.velocity)
                                    for s in measured
                                ]
                            ),
                            "fb_sensor": available([s.effort for s in measured]),
                            "fb_ext_torque": available(
                                [self.external_effort.get(name) for name in names]
                            ),
                            "cmd_pos": available(
                                [None if s is None else math.degrees(s.position) for s in commanded]
                            ),
                        },
                        "cmd": {},
                    }
                )
            return result

    def set_future_actions(self, future) -> None:
        self._future = [
            (offset, np.asarray(action, dtype=np.float32).copy()) for offset, action in future
        ]

    def publish_action(self, action, enabled_arms=None) -> None:
        if enabled_arms is None:
            enabled_arms = {0, 1}
        if enabled_arms != {0, 1}:
            raise ValueError("Policy WBC adapter requires both arms; left gripper remains virtual")
        spec = plan_inference_trajectory(
            action=action,
            future=list(self._future),
            action_hz=self.action_hz,
            include_gripper=True,
        )
        self._future = []
        stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(trajectory_dict_to_msg(spec, stamp_msg=stamp))

    def publish_policy_intention(self, names: list[str], positions: list[float]) -> None:
        message = JointState()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.name = list(names)
        message.position = [float(p) for p in positions]
        self.intention_publisher.publish(message)

    def executed_command(self) -> np.ndarray:
        samples = self._samples(ARM_NAMES, commands=True)
        with self.lock:
            gripper = self.commands.get("gripper_R")
        if gripper is None:
            raise RuntimeError("Native WBC has not published its delivered right-gripper command")
        return np.asarray(
            [
                *np.rad2deg([s.position for s in samples]),
                0.0,
                opening_to_policy_command(gripper.position),
            ],
            dtype=np.float32,
        )

    def hold(self, timeout: float | None = None) -> None:
        from std_srvs.srv import Trigger

        self._call(self.hold_client, Trigger.Request(), timeout)

    def prepare_policy(self, args, stop_event) -> None:
        if not self.enable_prepare_ptp:
            LOGGER.info(
                "Skipping initial PTP (enable_prepare_ptp=false); rely on operator/bringup pose"
            )
            return
        raise RuntimeError(
            "Initial PTP requires mode ownership; enable only when arbiter performs TRAJECTORY switch"
        )

    def emergency_stop(self, mask) -> int:
        from std_srvs.srv import Trigger

        LOGGER.error("Policy fault: requesting native WBC HOLD (no mode switch from client)")
        try:
            self._call(self.hold_client, Trigger.Request(), 1.0 if self.fault else 5.0)
        except Exception as exc:
            LOGGER.error("Native WBC HOLD failed: %s", exc)
        finally:
            self.unlink()
        return 0 if not self.fault else -1

    def unlink(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._connected = False
        self.executor.shutdown(timeout_sec=2.0)
        self.thread.join(timeout=2.0)
        self.node.destroy_node()
        self.context.try_shutdown()