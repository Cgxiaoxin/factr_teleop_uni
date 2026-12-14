"""Soft hand-back gate: compare teleop/follower command vs policy intention (pure)."""

from __future__ import annotations

import math
from typing import Optional, Sequence

DEFAULT_THRESHOLD_RAD = math.radians(10.0)

FOLLOWER_JOINT_NAMES = [
    f"Joint{i}_{side}" for side in ("L", "R") for i in range(1, 8)
]


def _name_position_map(
    names: Optional[Sequence[str]],
    positions: Optional[Sequence[float]],
) -> Optional[dict[str, float]]:
    if not names or positions is None:
        return None
    if len(names) != len(positions):
        return None
    return {str(n): float(p) for n, p in zip(names, positions)}


def evaluate_handback(
    cmd_names: Optional[Sequence[str]],
    cmd_pos: Optional[Sequence[float]],
    intention_names: Optional[Sequence[str]],
    intention_pos: Optional[Sequence[float]],
    *,
    follower_names: Optional[Sequence[str]] = None,
    follower_pos: Optional[Sequence[float]] = None,
    threshold_rad: float = DEFAULT_THRESHOLD_RAD,
    tracking_threshold_rad: float = DEFAULT_THRESHOLD_RAD,
) -> dict:
    """Return handback status dict (JSON-serializable)."""
    base = {
        "threshold_rad": float(threshold_rad),
        "max_abs_err": 0.0,
        "tracking_ok": True,
        "reason": "",
        "joints": [],
        "ready": False,
    }
    intention_map = _name_position_map(intention_names, intention_pos)
    if not intention_map:
        base["reason"] = "no_policy_intention"
        return base

    cmd_map = _name_position_map(cmd_names, cmd_pos)
    if not cmd_map:
        base["reason"] = "no_command"
        return base

    follower_map = _name_position_map(follower_names, follower_pos)

    joints: list[dict] = []
    max_abs_err = 0.0
    ready = True
    for name, q_pi in intention_map.items():
        if name not in cmd_map:
            ready = False
            joints.append({"name": name, "err_rad": 0.0, "over": True})
            base["reason"] = "incomplete_command"
            continue
        err = float(cmd_map[name]) - q_pi
        over = abs(err) > threshold_rad
        if over:
            ready = False
        max_abs_err = max(max_abs_err, abs(err))
        joints.append({"name": name, "err_rad": err, "over": over})

    if ready and not base["reason"]:
        base["reason"] = ""

    tracking_ok = True
    if follower_map is not None:
        for name in cmd_map:
            if name not in follower_map:
                continue
            track_err = abs(float(follower_map[name]) - float(cmd_map[name]))
            if track_err > tracking_threshold_rad:
                tracking_ok = False
                break

    base["ready"] = ready
    base["max_abs_err"] = max_abs_err
    base["tracking_ok"] = tracking_ok
    base["joints"] = joints
    return base