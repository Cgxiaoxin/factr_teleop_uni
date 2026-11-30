"""Subscribe to existing ROS image topics and JPEG-encode them for protocol v5.

``skip_cameras`` (shell / launch) means this process does not start a camera
driver. The client still reads the wired topics. Encoding uses Pillow so the
OpenCV camera stack from the wired client is not vendored. Install ``cv2`` is
not required.
"""

from __future__ import annotations

import io
import threading
import time
from dataclasses import dataclass

import numpy as np


DEFAULT_ROS_CAMERA_TOPICS = {
    "head_color": "/head_d435/camera/color/image_raw",
    "wrist_left": "/left_wrist_d405/camera/color/image_raw",
    "wrist_right": "/right_wrist_d405/camera/color/image_raw",
}


@dataclass
class _Frame:
    rgb: np.ndarray
    received: float
    stamp_s: float


def encode_rgb_jpeg(rgb: np.ndarray, quality: int) -> tuple[bytes, int, int]:
    from PIL import Image

    array = np.asarray(rgb)
    if array.ndim != 3 or array.shape[2] != 3:
        raise ValueError(f"expected HxWx3 RGB image, got {array.shape}")
    image = Image.fromarray(np.ascontiguousarray(array), mode="RGB")
    buffer = io.BytesIO()
    image.save(buffer, format="JPEG", quality=int(quality))
    return buffer.getvalue(), image.width, image.height


def image_msg_to_rgb(message) -> np.ndarray:
    """Convert common RealSense/GMSL ROS encodings to contiguous RGB8."""
    height = int(message.height)
    width = int(message.width)
    if width <= 0 or height <= 0:
        raise ValueError(f"invalid image dimensions: {width}x{height}")
    encoding = str(message.encoding).strip().lower()
    # channels, optional OpenCV conversion code to RGB
    formats: dict[str, tuple[int, int | None]] = {
        "rgb8": (3, None),
        "bgr8": (3, None),  # handled below without cv2
        "mono8": (1, None),
        "yuv422_yuy2": (2, "yuv2rgb_yuy2"),
        "yuy2": (2, "yuv2rgb_yuy2"),
        "yuyv": (2, "yuv2rgb_yuy2"),
    }
    if encoding not in formats:
        raise RuntimeError(f"unsupported camera encoding {message.encoding!r}")
    channels, conversion = formats[encoding]
    packed_row_bytes = width * channels
    step = int(message.step) if int(getattr(message, "step", 0) or 0) > 0 else packed_row_bytes
    if step < packed_row_bytes:
        raise ValueError(f"image step {step} < packed row {packed_row_bytes}")
    raw = np.frombuffer(message.data, dtype=np.uint8)
    required = step * height
    if raw.size < required:
        raise ValueError(f"image payload truncated: got {raw.size}, need {required}")
    packed = raw[:required].reshape(height, step)[:, :packed_row_bytes]
    if encoding == "rgb8":
        return packed.reshape(height, width, 3).copy()
    if encoding == "bgr8":
        return packed.reshape(height, width, 3)[:, :, ::-1].copy()
    if encoding == "mono8":
        gray = packed.reshape(height, width)
        return np.stack((gray, gray, gray), axis=-1)
    # YUY2 family — same as wired ros_camera.py, but emit RGB for JPEG.
    import cv2

    yuy2 = packed.reshape(height, width, 2)
    return cv2.cvtColor(yuy2, cv2.COLOR_YUV2RGB_YUY2)


def parse_ros_camera_specs(specs: list[str]) -> dict[str, str]:
    topics: dict[str, str] = {}
    for spec in specs:
        name, separator, topic = spec.partition("=")
        if not separator or not name or not topic.startswith("/"):
            raise ValueError(f"invalid --ros-camera {spec!r}; expected NAME=/absolute/topic")
        if name in topics:
            raise ValueError(f"duplicate ROS camera name {name!r}")
        topics[name] = topic
    if len(topics) != len(set(topics.values())):
        raise ValueError("ROS camera topics must be unique")
    return topics


class RosCameraBridge:
    """Latest-frame JPEG reader on an already-spinning rclpy node."""

    def __init__(
        self,
        node,
        topics: dict[str, str],
        *,
        reliability: str = "reliable",
        qos_depth: int = 10,
        jpeg_quality: int = 70,
    ) -> None:
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

        if qos_depth <= 0:
            raise ValueError("camera qos depth must be positive")
        if reliability == "reliable":
            reliability_policy = ReliabilityPolicy.RELIABLE
        elif reliability == "best_effort":
            reliability_policy = ReliabilityPolicy.BEST_EFFORT
        else:
            raise ValueError(f"unknown camera reliability {reliability!r}")
        from sensor_msgs.msg import Image

        self._node = node
        self._names = list(topics)
        self._quality = int(jpeg_quality)
        self._lock = threading.Lock()
        self._latest: dict[str, _Frame] = {}
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=int(qos_depth),
            reliability=reliability_policy,
        )
        self._subs = []
        for name, topic in topics.items():
            self._subs.append(
                node.create_subscription(
                    Image,
                    topic,
                    lambda msg, camera_name=name: self._on_image(camera_name, msg),
                    qos,
                )
            )

    def _on_image(self, name: str, message) -> None:
        stamp = message.header.stamp
        frame = _Frame(
            rgb=image_msg_to_rgb(message),
            received=time.monotonic(),
            stamp_s=float(stamp.sec) + float(stamp.nanosec) * 1e-9,
        )
        with self._lock:
            self._latest[name] = frame

    def read_jpegs(
        self,
        *,
        timeout_s: float,
        max_age_s: float,
        sync_tolerance_s: float,
    ) -> list[tuple[str, bytes, int, int]]:
        deadline = time.monotonic() + float(timeout_s)
        names = self._names
        while True:
            now = time.monotonic()
            with self._lock:
                frames = {name: self._latest[name] for name in names if name in self._latest}
            if len(frames) == len(names):
                ages = [now - frames[name].received for name in names]
                stamps = [frames[name].stamp_s for name in names]
                fresh = max(ages) <= max_age_s
                synced = (max(stamps) - min(stamps)) <= sync_tolerance_s or all(
                    stamp == 0.0 for stamp in stamps
                )
                if fresh and synced:
                    encoded = []
                    for name in names:
                        jpeg, width, height = encode_rgb_jpeg(frames[name].rgb, self._quality)
                        encoded.append((name, jpeg, width, height))
                    return encoded
            if now >= deadline:
                missing = [name for name in names if name not in frames]
                raise TimeoutError(
                    "camera frames unavailable "
                    f"(missing={missing or 'none'}, max_age={max_age_s}, sync={sync_tolerance_s})"
                )
            time.sleep(0.01)

    def close(self) -> None:
        for subscription in list(self._subs):
            try:
                self._node.destroy_subscription(subscription)
            except Exception:
                break
        self._subs.clear()
