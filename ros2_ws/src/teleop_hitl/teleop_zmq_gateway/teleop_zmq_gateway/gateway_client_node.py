# SPDX-License-Identifier: Apache-2.0
"""PC-side ZMQ gateway: connect DEALER, bridge leaders ↔ Thor."""

from __future__ import annotations

import os
import threading
import time
from typing import Dict, Optional, Tuple

import numpy as np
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
    CMD_N_Q,
    MSG_HEARTBEAT,
    MSG_STATE,
    MSG_TOPIC,
    decode_state,
    decode_topic,
    encode_cmd,
    encode_heartbeat,
    encode_topic,
    peek_msg_type,
)
from teleop_zmq_gateway.ros_map import (
    TOPIC_TELEOP_STATE,
    arm_joint_state_to_cmd_parts,
    choose_publish_stamp_ns,
    dispatch_pc_inbound_mode_topic,
    ns_to_stamp,
    ros_path_to_topic_id,
    state_frame_to_joint_state,
)
from teleop_zmq_gateway.watchdog import is_stale

try:
    import zmq
except ImportError as exc:  # pragma: no cover
    raise SystemExit("pyzmq is required for teleop_zmq_client") from exc


CMD_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)
STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)
MODE_QOS = QoSProfile(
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


def _default_endpoint() -> str:
    return os.environ.get("TELEOP_ZMQ_ENDPOINT", "tcp://127.0.0.1:5600")


class GatewayClientNode(Node):
    def __init__(self) -> None:
        super().__init__("teleop_zmq_client")
        self.declare_parameter("thor_zmq", _default_endpoint())
        self.declare_parameter("max_state_age_ms", 250.0)
        self.declare_parameter("max_topic_age_ms", 2000.0)
        self.declare_parameter("heartbeat_hz", 10.0)
        self.declare_parameter("poll_hz", 500.0)
        self.declare_parameter("link_timeout_ms", 500.0)
        self.declare_parameter("sides", ["left", "right"])
        # PC ZMQ path uses /pc_follower to avoid Thor DDS /follower/* collisions.
        self.declare_parameter("follower_topic_prefix", "/follower")

        endpoint = str(self.get_parameter("thor_zmq").value)
        self._max_state_age_ns = int(
            float(self.get_parameter("max_state_age_ms").value) * 1e6
        )
        self._max_topic_age_ns = int(
            float(self.get_parameter("max_topic_age_ms").value) * 1e6
        )
        self._link_timeout_ns = int(
            float(self.get_parameter("link_timeout_ms").value) * 1e6
        )
        sides = [str(s) for s in self.get_parameter("sides").value]
        follower_prefix = str(
            self.get_parameter("follower_topic_prefix").value
        ).rstrip("/") or "/follower"

        self._ctx = zmq.Context.instance()
        self._sock = self._ctx.socket(zmq.DEALER)
        self._sock.setsockopt(zmq.LINGER, 0)
        self._sock.setsockopt(zmq.RCVHWM, 10)
        self._sock.setsockopt(zmq.SNDHWM, 10)
        self._sock.setsockopt(zmq.IMMEDIATE, 1)
        self._sock.connect(endpoint)
        self._lock = threading.Lock()
        self._last_rx_ns = 0
        self._last_arm: Dict[str, Tuple[list, int, int]] = {}
        self._last_grip: Dict[str, float] = {s: 0.0 for s in sides}

        self._state_pub = {
            side: self.create_publisher(
                JointState,
                f"{follower_prefix}/{side}/joint_states",
                STATE_QOS,
            )
            for side in sides
        }
        self.get_logger().info(
            f"follower state topics prefix={follower_prefix} sides={sides}"
        )
        for side in sides:
            self.create_subscription(
                JointState,
                f"/skye/teleop_action_{side}",
                lambda msg, s=side: self._on_arm_cmd(s, msg),
                CMD_QOS,
            )
            self.create_subscription(
                JointState,
                f"/skye/teleop_gripper_{side}",
                lambda msg, s=side: self._on_grip_cmd(s, msg),
                CMD_QOS,
            )

        self._mode_pub = {
            path: self.create_publisher(String, path, MODE_QOS)
            for path in _MODE_TOPIC_PATHS
        }
        self.create_subscription(
            String,
            "/teleop/state",
            self._on_teleop_state,
            LATCHED_STATE_QOS,
        )
        for side in sides:
            self.create_subscription(
                String,
                f"/leader_arm/{side}/sync_progress",
                lambda msg, s=side: self._on_sync_progress(s, msg),
                SYNC_PROGRESS_QOS,
            )

        poll_hz = max(50.0, float(self.get_parameter("poll_hz").value))
        hb_hz = max(1.0, float(self.get_parameter("heartbeat_hz").value))
        self.create_timer(1.0 / poll_hz, self._poll_zmq)
        self.create_timer(1.0 / hb_hz, self._send_heartbeat)
        self.get_logger().info(f"teleop_zmq_client connected to {endpoint}")

    def _link_up(self) -> bool:
        if self._last_rx_ns <= 0:
            return False
        return not is_stale(time.time_ns(), self._last_rx_ns, self._link_timeout_ns)

    def _on_arm_cmd(self, side: str, msg: JointState) -> None:
        pos = list(msg.position)
        if len(pos) < CMD_N_Q:
            return
        self._last_arm[side] = (
            pos[:CMD_N_Q],
            int(msg.header.stamp.sec),
            int(msg.header.stamp.nanosec),
        )
        self._emit_cmd(side)

    def _on_grip_cmd(self, side: str, msg: JointState) -> None:
        if not msg.position:
            return
        self._last_grip[side] = float(msg.position[0])
        if side in self._last_arm:
            self._emit_cmd(side)

    def _send_zmq(self, blob: bytes) -> None:
        with self._lock:
            try:
                self._sock.send(blob, flags=zmq.NOBLOCK)
            except zmq.Again:
                self.get_logger().warning(
                    "zmq topic backpressure", throttle_duration_sec=2.0
                )

    def _on_teleop_state(self, msg: String) -> None:
        if not self._link_up():
            self.get_logger().warning(
                "drop /teleop/state: link down",
                throttle_duration_sec=3.0,
            )
            return
        try:
            blob = encode_topic("left", time.time_ns(), TOPIC_TELEOP_STATE, msg.data)
        except (ValueError, UnicodeDecodeError) as exc:
            self.get_logger().warning(
                f"drop /teleop/state zmq encode: {exc}",
                throttle_duration_sec=2.0,
            )
            return
        self._send_zmq(blob)

    def _on_sync_progress(self, side: str, msg: String) -> None:
        if not self._link_up():
            self.get_logger().warning(
                f"drop sync_progress side={side}: link down",
                throttle_duration_sec=3.0,
            )
            return
        topic_id, _ = ros_path_to_topic_id(f"/leader_arm/{side}/sync_progress")
        try:
            blob = encode_topic(side, time.time_ns(), topic_id, msg.data)
        except (ValueError, UnicodeDecodeError) as exc:
            self.get_logger().warning(
                f"drop sync_progress side={side} zmq encode: {exc}",
                throttle_duration_sec=2.0,
            )
            return
        self._send_zmq(blob)

    def _publish_mode_topic(self, path: str, data: str) -> None:
        pub = self._mode_pub.get(path)
        if pub is None:
            self.get_logger().warning(
                f"drop unmapped mode path={path!r}",
                throttle_duration_sec=2.0,
            )
            return
        out = String()
        out.data = data
        pub.publish(out)

    def _emit_cmd(self, side: str) -> None:
        arm = self._last_arm.get(side)
        if arm is None:
            return
        positions, sec, nsec = arm
        try:
            _side, t_ns, q, grip = arm_joint_state_to_cmd_parts(
                side, positions, self._last_grip.get(side, 0.0), sec, nsec
            )
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)
            return
        # Prefer fresh host clock if stamp is zero.
        if t_ns == 0:
            t_ns = time.time_ns()
            q = np.asarray(q, dtype=np.float32)
        blob = encode_cmd(_side, t_ns, q, grip)
        with self._lock:
            try:
                self._sock.send(blob, flags=zmq.NOBLOCK)
            except zmq.Again:
                self.get_logger().warning(
                    "zmq cmd backpressure", throttle_duration_sec=2.0
                )

    def _poll_zmq(self) -> None:
        while True:
            with self._lock:
                try:
                    blob = self._sock.recv(flags=zmq.NOBLOCK)
                except zmq.Again:
                    break
            if not blob:
                continue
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
                try:
                    path, data = dispatch_pc_inbound_mode_topic(frame)
                except ValueError:
                    self.get_logger().warning(
                        f"drop unknown topic_id={frame.topic_id}",
                        throttle_duration_sec=2.0,
                    )
                    continue
                self._publish_mode_topic(path, data)
                continue
            if msg_type != MSG_STATE:
                continue
            try:
                frame = decode_state(blob)
            except ValueError as exc:
                self.get_logger().warning(
                    f"bad state frame: {exc}", throttle_duration_sec=2.0
                )
                continue
            now = time.time_ns()
            if is_stale(now, frame.t_ns, self._max_state_age_ns):
                self.get_logger().warning(
                    f"drop stale state side={frame.side}",
                    throttle_duration_sec=1.0,
                )
                continue
            view = state_frame_to_joint_state(frame)
            msg = JointState()
            pub_ns = choose_publish_stamp_ns(
                frame.t_ns, self.get_clock().now().nanoseconds
            )
            sec, nsec = ns_to_stamp(pub_ns)
            msg.header.stamp.sec = sec
            msg.header.stamp.nanosec = nsec
            msg.name = list(view.names)
            msg.position = list(view.positions)
            pub = self._state_pub.get(frame.side)
            if pub is not None:
                pub.publish(msg)

    def _send_heartbeat(self) -> None:
        blob = encode_heartbeat(time.time_ns())
        with self._lock:
            try:
                self._sock.send(blob, flags=zmq.NOBLOCK)
            except zmq.Again:
                pass
        if not self._link_up():
            self.get_logger().warning(
                "teleop zmq link down / no server heartbeat",
                throttle_duration_sec=5.0,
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
    node = GatewayClientNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
