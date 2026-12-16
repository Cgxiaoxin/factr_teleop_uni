# SPDX-License-Identifier: Apache-2.0
"""Pure helpers for the "go home" motion: pose loading, planning, convergence."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Sequence

import yaml

N = 7
SIDES = ("left", "right")
# Peak velocity of a min-jerk profile is 1.875 * distance / duration.
MIN_JERK_PEAK = 1.875

Pose = dict[str, tuple[float, ...]]


def load_home_pose(path: str, preset: str | None = None) -> Pose:
    """Load per-arm home pose from YAML (degrees, Joint1..7) and return radians.

    With ``preset`` the pose is read from ``home_poses_deg.<preset>``; without it
    the legacy single ``home_pose_deg`` section is used.
    """
    with open(path, encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    if preset is None:
        key = "home_pose_deg"
        section = data.get(key)
    else:
        key = f"home_poses_deg.{preset}"
        presets = data.get("home_poses_deg")
        section = presets.get(preset) if isinstance(presets, dict) else None
    if not isinstance(section, dict):
        raise ValueError(f"home_pose.yaml needs a '{key}' mapping")
    pose: Pose = {}
    for side in SIDES:
        values = section.get(side)
        if not isinstance(values, (list, tuple)) or len(values) != N:
            raise ValueError(f"{key}.{side} must list {N} joint angles (deg)")
        try:
            rad = tuple(math.radians(float(v)) for v in values)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{key}.{side} has a non-numeric value") from exc
        if not all(math.isfinite(v) for v in rad):
            raise ValueError(f"{key}.{side} has a non-finite value")
        pose[side] = rad
    return pose


def check_within_limits(
    pose: Pose,
    minimum: Mapping[str, Sequence[float]],
    maximum: Mapping[str, Sequence[float]],
) -> str | None:
    """Return an error string when a joint lies outside [min, max], else None."""
    for side in SIDES:
        for i, value in enumerate(pose[side]):
            if value < minimum[side][i] or value > maximum[side][i]:
                return (
                    f"{side} joint{i + 1}={math.degrees(value):.1f}deg "
                    f"超出限位[{math.degrees(minimum[side][i]):.1f},"
                    f"{math.degrees(maximum[side][i]):.1f}]"
                )
    return None


def clamp_scale(scale: float, low: float, high: float) -> float:
    if not math.isfinite(scale):
        scale = low
    return min(max(scale, low), high)


def min_jerk(s: float) -> float:
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10.0 + s * (-15.0 + 6.0 * s))


def plan_duration(
    start: Pose,
    goal: Pose,
    velocity_limit: Mapping[str, Sequence[float]],
    scale: float,
    min_duration: float = 1.0,
) -> float:
    """Shared duration so that every joint's peak speed <= scale * limit."""
    duration = 0.0
    for side in SIDES:
        for s, g, vmax in zip(start[side], goal[side], velocity_limit[side]):
            allowed = max(float(vmax) * scale, 1e-6)
            duration = max(duration, MIN_JERK_PEAK * abs(g - s) / allowed)
    return max(duration, min_duration)


@dataclass(frozen=True)
class HomePlan:
    start: Pose
    goal: Pose
    duration: float

    def sample(self, t: float) -> Pose:
        s = min_jerk(t / self.duration) if self.duration > 0 else 1.0
        return {
            side: tuple(a + (b - a) * s for a, b in zip(self.start[side], self.goal[side]))
            for side in SIDES
        }

    def progress(self, t: float) -> float:
        return min(max(t / self.duration, 0.0), 1.0) if self.duration > 0 else 1.0

    def timeout(self) -> float:
        return self.duration * 1.5 + 3.0


def max_error(feedback: Pose, goal: Pose) -> float:
    return max(
        abs(f - g)
        for side in SIDES
        for f, g in zip(feedback[side], goal[side])
    )


class ConvergenceMonitor:
    """True once max joint error stays under tol for hold_s continuously."""

    def __init__(self, tol_rad: float, hold_s: float) -> None:
        self.tol_rad = tol_rad
        self.hold_s = hold_s
        self._since: float | None = None

    def reset(self) -> None:
        self._since = None

    def update(self, now: float, feedback: Pose, goal: Pose) -> bool:
        if max_error(feedback, goal) <= self.tol_rad:
            if self._since is None:
                self._since = now
            return now - self._since >= self.hold_s
        self._since = None
        return False
