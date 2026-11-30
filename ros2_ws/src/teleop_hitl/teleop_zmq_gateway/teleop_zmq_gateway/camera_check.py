# SPDX-License-Identifier: Apache-2.0
"""Pure helpers for camera topic presence checks."""

from __future__ import annotations

from typing import Iterable, List, Sequence


DEFAULT_CAMERA_TOPICS = (
    "/head_d435/camera/color/image_raw",
    "/left_wrist_d405/camera/color/image_raw",
    "/right_wrist_d405/camera/color/image_raw",
)


def missing_topics(available: Iterable[str], required: Sequence[str]) -> List[str]:
    avail = set(available)
    return [t for t in required if t not in avail]
