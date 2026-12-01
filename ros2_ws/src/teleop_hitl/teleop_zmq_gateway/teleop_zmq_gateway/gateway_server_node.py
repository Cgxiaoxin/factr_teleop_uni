# SPDX-License-Identifier: Apache-2.0
"""Thor-side ZMQ gateway: bind ROUTER, bridge ROS teleop/state."""

from __future__ import annotations

import threading
import time
from typing import Dict, Optional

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

from teleop_zmq_gateway.protocol import (
    MSG_CMD,
    MSG_HEARTBEAT,
    MSG_TOPIC,
    TopicFrame,
    decode_cmd,
    decode_topic,
    encode_heartbeat,
    encode_state,
    encode_topic,
    peek_msg_type,
)
from teleop_zmq_gateway.ros_map import (
    choose_state_wire_t_ns,
    cmd_to_arm_joint_state,
    cmd_to_gripper_joint_state,
    dispatch_thor_inbound_topic,
    ros_path_to_topic_id,
    stamp_to_ns,
)
from teleop_zmq_gateway.watchdog import is_stale

try:
    import zmq
except ImportError as exc:  # pragma: no cover
    raise SystemExit("pyzmq is required for teleop_zmq_server") from exc


CMD_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)
STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)
EVENT_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)
LATCHED_STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
SYNC_PROGRESS_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

_MODE_TOPIC_PATHS = (
    "/mode/switch_sync",
    "/mode/switch_teleop",
    "/mode/switch_stop",
)


class GatewayServerNode(Node):
    def __init__(self) -> None:
        super().__init__("teleop_zmq_server")
        self.declare_parameter("zmq_bind", "tcp://0.0.0.0:5600")
        self.declare_parameter("max_cmd_age_ms", 250.0)
        self.declare_parameter("max_topic_age_ms", 2000.0)
        self.declare_parameter("heartbeat_hz", 10.0)
        self.declare_parameter("poll_hz", 500.0)
        self.declare_parameter("link_timeout_ms", 500.0)
        self.declare_parameter("state_sides", ["left", "right"])

        bind = str(self.get_parameter("zmq_bind").value)
        self._max_cmd_age_ns = int(
            float(self.get_parameter("max_cmd_age_ms").value) * 1e6
        )
        self._max_topic_age_ns = int(
            float(self.get_parameter("max_topic_age_ms").value) * 1e6
        )
        self._link_timeout_ns = int(
            float(self.get_parameter("link_timeout_ms").value) * 1e6
        )
        sides = [str(s) for s in self.get_parameter("state_sides").value]

        self._ctx = zmq.Context.instance()
        self._sock = self._ctx.socket(zmq.ROUTER)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.setsockopt(zmq.RCVHWM, 10)
        self._sock.setsockopt(zmq.SNDHWM, 10)
        self._sock.bind(bind)
        self._lock = threading.Lock()
        self._client_id: Optional[bytes] = None
        self._last_rx_ns = 0

        self._arm_pub = {
            side: self.create_publisher(
                JointState, f"/skye/teleop_action_{side}", CMD_QOS
            )
            for side in ("left", "right")
        }
        self._grip_pub = {
            side: self.create_publisher(
                JointState, f"/skye/teleop_gripper_{side}", CMD_QOS
            )
            for side in ("left", "right")
        }
        self._teleop_state_pub = self.create_publisher(
            String, "/teleop/state", LATCHED_STATE_QOS
        )
        self._sync_progress_pub = {
            side: self.create_publisher(
                String, f"/leader_arm/{side}/sync_progress", SYNC_PROGRESS_QOS
            )
            for side in ("left", "right")
        }
        self._inbound_topic_pub: Dict[str, object] = {
            "/teleop/state": self._teleop_state_pub,
            **{
                f"/leader_arm/{side}/sync_progress": self._sync_progress_pub[side]
                for side in ("left", "right")
            },
        }

        for path in _MODE_TOPIC_PATHS:
            self.create_subscription(
                String,
                path,
                lambda msg, p=path: self._on_mode_topic(p, msg),
                EVENT_QOS,
            )
        for side in sides:
            self.create_subscription(
                JointState,
                f"/follower/{side}/joint_states",
                lambda msg, s=side: self._on_follower_state(s, msg),
                STATE_QOS,
            )

        poll_hz = max(50.0, float(self.get_parameter("poll_hz").value))
        hb_hz = max(1.0, float(self.get_parameter("heartbeat_hz").value))
        self.create_timer(1.0 / poll_hz, self._poll_zmq)
        self.create_timer(1.0 / hb_hz, self._send_heartbeat)

        self.get_logger().info(f"teleop_zmq_server bound on {bind}")

    def _view_to_msg(self, view) -> JointState:
        msg = JointState()
        msg.header.stamp.sec = view.stamp_sec
        msg.header.stamp.nanosec = view.stamp_nanosec
        msg.name = list(view.names)
        msg.position = list(view.positions)
        return msg

    def _link_up(self) -> bool:
        if self._client_id is None or self._last_rx_ns <= 0:
            return False
        return not is_stale(time.time_ns(), self._last_rx_ns, self._link_timeout_ns)

    def _on_mode_topic(self, path: str, msg: String) -> None:
        if not self._link_up():
            self.get_logger().warning(
                f"drop mode topic {path}: link down",
                throttle_duration_sec=3.0,
            )
            return
        topic_id, side = ros_path_to_topic_id(path)
        try:
            blob = encode_topic(side, time.time_ns(), topic_id, msg.data)
        except (ValueError, UnicodeDecodeError) as exc:
            self.get_logger().warning(
                f"drop mode topic {path} zmq encode: {exc}",
                throttle_duration_sec=2.0,
            )
            return
        self._send_to_client(blob)

    def _publish_topic_frame(self, frame: TopicFrame) -> None:
        try:
            path, data = dispatch_thor_inbound_topic(frame)
        except ValueError:
            self.get_logger().warning(
                f"drop unknown topic_id={frame.topic_id}",
                throttle_duration_sec=2.0,
            )
            return
        pub = self._inbound_topic_pub.get(path)
        if pub is None:
            self.get_logger().warning(
                f"drop unmapped topic path={path!r}",
                throttle_duration_sec=2.0,
            )
            return
        out = String()
        out.data = data
        pub.publish(out)

    def _poll_zmq(self) -> None:
        while True:
            with self._lock:
                try:
                    parts = self._sock.recv_multipart(flags=zmq.NOBLOCK)
                except zmq.Again:
                    break
            if len(parts) < 2:
                continue
            identity, blob = parts[0], parts[-1]
            if not blob:
                continue
            self._client_id = identity
            self._last_rx_ns = time.time_ns()
            try:
                msg_type = peek_msg_type(blob)
            except ValueError as exc:
                self.get_logger().warning(
                    f"bad zmq frame: {exc}", throttle_duration_sec=2.0
                )
                continue
            if msg_type == MSG_HEARTBEAT:
                continue
            if msg_type == MSG_TOPIC:
                try:
                    frame = decode_topic(blob)
                except (ValueError, UnicodeDecodeError) as exc:
                    self.get_logger().warning(
                        f"bad topic frame: {exc}", throttle_duration_sec=2.0
                    )
                    continue
                now = time.time_ns()
                if is_stale(now, frame.t_ns, self._max_topic_age_ns):
                    self.get_logger().warning(
                        f"drop stale topic id={frame.topic_id} age_ms="
                        f"{(now - frame.t_ns) / 1e6:.1f}",
                        throttle_duration_sec=1.0,
                    )
                    continue
                self._publish_topic_frame(frame)
                continue
            if msg_type != MSG_CMD:
                continue
            try:
                frame = decode_cmd(blob)
            except ValueError as exc:
                self.get_logger().warning(
                    f"bad cmd frame: {exc}", throttle_duration_sec=2.0
                )
                continue
            now = time.time_ns()
            if is_stale(now, frame.t_ns, self._max_cmd_age_ns):
                self.get_logger().warning(
                    f"drop stale cmd side={frame.side} age_ms="
                    f"{(now - frame.t_ns) / 1e6:.1f}",
                    throttle_duration_sec=1.0,
                )
                continue
            arm = cmd_to_arm_joint_state(frame)
            grip = cmd_to_gripper_joint_state(frame)
            self._arm_pub[frame.side].publish(self._view_to_msg(arm))
            self._grip_pub[frame.side].publish(self._view_to_msg(grip))

    def _on_follower_state(self, side: str, msg: JointState) -> None:
        if not self._link_up():
            return
        source_ns = stamp_to_ns(
            int(msg.header.stamp.sec), int(msg.header.stamp.nanosec)
        )
        t_ns = choose_state_wire_t_ns(source_ns, time.time_ns())
        names = list(msg.name)
        positions = list(msg.position)
        try:
            blob = encode_state(side, t_ns, names, positions)
        except ValueError as exc:
            self.get_logger().warning(
                f"drop follower state side={side}: {exc}",
                throttle_duration_sec=2.0,
            )
            return
        self._send_to_client(blob)

    def _send_heartbeat(self) -> None:
        self._send_to_client(encode_heartbeat(time.time_ns()))

    def _send_to_client(self, blob: bytes) -> None:
        if self._client_id is None:
            return
        with self._lock:
            try:
                self._sock.send_multipart([self._client_id, blob], flags=zmq.NOBLOCK)
            except zmq.Again:
                self.get_logger().warning(
                    "zmq send backpressure", throttle_duration_sec=2.0
                )

    def destroy_node(self) -> bool:
        with self._lock:
            try:
                self._sock.close(0)
            except Exception:  # noqa: BLE001
                pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GatewayServerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()