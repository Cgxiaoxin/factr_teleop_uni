# SPDX-License-Identifier: Apache-2.0
"""Gento joint name conversion between teleop and WBC conventions."""

from __future__ import annotations

from typing import Iterable, Sequence

LEFT_TELEOP_JOINTS = tuple(f"l_j{i}" for i in range(1, 8))
RIGHT_TELEOP_JOINTS = tuple(f"r_j{i}" for i in range(1, 8))
LEFT_WBC_JOINTS = tuple(f"Joint{i}_L" for i in range(1, 8))
RIGHT_WBC_JOINTS = tuple(f"Joint{i}_R" for i in range(1, 8))

_TELEOP_TO_WBC = {
    **dict(zip(LEFT_TELEOP_JOINTS, LEFT_WBC_JOINTS)),
    **dict(zip(RIGHT_TELEOP_JOINTS, RIGHT_WBC_JOINTS)),
}
_WBC_TO_TELEOP = {v: k for k, v in _TELEOP_TO_WBC.items()}


def teleop_to_wbc_names(side: str) -> tuple[str, ...]:
    if side == "left":
        return LEFT_WBC_JOINTS
    if side == "right":
        return RIGHT_WBC_JOINTS
    raise ValueError("side must be left or right")


def teleop_joint_names(side: str) -> tuple[str, ...]:
    if side == "left":
        return LEFT_TELEOP_JOINTS
    if side == "right":
        return RIGHT_TELEOP_JOINTS
    raise ValueError("side must be left or right")


def gripper_wbc_name(side: str) -> str:
    if side == "left":
        return "gripper_L"
    if side == "right":
        return "gripper_R"
    raise ValueError("side must be left or right")


def wbc_arm_positions(
    names: Sequence[str], positions: Sequence[float], side: str
) -> tuple[float, ...] | None:
    """Extract seven arm joints for *side* from a WBC JointState-like payload."""
    target = teleop_to_wbc_names(side)
    index = {name: i for i, name in enumerate(names)}
    try:
        return tuple(float(positions[index[name]]) for name in target)
    except (KeyError, IndexError, TypeError, ValueError):
        return None


def map_teleop_names_to_wbc(names: Iterable[str]) -> list[str]:
    return [_TELEOP_TO_WBC.get(n, n) for n in names]
