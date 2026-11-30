# SPDX-License-Identifier: Apache-2.0
"""Warn when expected camera image topics are missing (does not start cameras)."""

from __future__ import annotations

import time

import rclpy
from rclpy.node import Node

from teleop_zmq_gateway.camera_check import DEFAULT_CAMERA_TOPICS, missing_topics


class CameraCheckNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_topic_check")
        self.declare_parameter("required_topics", list(DEFAULT_CAMERA_TOPICS))
        self.declare_parameter("grace_sec", 5.0)
        self.declare_parameter("recheck_period_sec", 10.0)

        self._required = [
            str(t) for t in self.get_parameter("required_topics").value
        ]
        self._grace = max(0.0, float(self.get_parameter("grace_sec").value))
        period = max(1.0, float(self.get_parameter("recheck_period_sec").value))
        self._start_mono = time.monotonic()
        self.create_timer(period, self._recheck)
        self.get_logger().info(
            f"camera check armed; grace={self._grace}s required={self._required}"
        )

    def _recheck(self) -> None:
        if (time.monotonic() - self._start_mono) < self._grace:
            return
        names = {name for name, _types in self.get_topic_names_and_types()}
        missing = missing_topics(names, self._required)
        if missing:
            self.get_logger().warn(
                "camera topics missing (start cameras manually): "
                + ", ".join(missing)
            )
        else:
            self.get_logger().info(
                "all required camera topics present",
                throttle_duration_sec=60.0,
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraCheckNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
