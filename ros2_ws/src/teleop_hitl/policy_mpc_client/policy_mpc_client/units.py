"""Policy wire units versus the degree-space ActionBuffer.

``units.py`` was not in the wired extract. Arm conversion matches
``async_robot_client`` (buffer stores degrees; RTC prefix is sent as radians)
and ``run_robot.sh`` ("policy transport/checkpoint=radian"). Gripper channels
stay in the normalized command/state scale already used by ``WbcAdapter``.

Unit *name strings* are reconstructed. Override them on the CLI if a server
build expects different tokens.
"""

from __future__ import annotations

import numpy as np

from policy_mpc_client.protocol import ACTION_DIM

POLICY_ARM_UNIT = "radian"
STATE_GRIPPER_UNIT = "normalized"
ACTION_GRIPPER_UNIT = "normalized"


def robot_state_to_policy(state: np.ndarray) -> np.ndarray:
    """16D robot vector (joint degrees + gripper) -> policy observation state."""
    out = np.asarray(state, dtype=np.float32).copy()
    if out.shape != (ACTION_DIM,) or not np.isfinite(out).all():
        raise ValueError(f"robot state must be a finite ({ACTION_DIM},) vector")
    out[:14] = np.deg2rad(out[:14]).astype(np.float32)
    return out


def policy_actions_to_robot(actions: np.ndarray) -> np.ndarray:
    """Policy chunk (joint radians + gripper) -> ActionBuffer / trajectory degrees."""
    out = np.asarray(actions, dtype=np.float32).copy()
    if out.ndim != 2 or out.shape[1] != ACTION_DIM or not np.isfinite(out).all():
        raise ValueError(f"policy chunk must be finite [T,{ACTION_DIM}], got {out.shape}")
    out[:, :14] = np.rad2deg(out[:, :14]).astype(np.float32)
    return out


def robot_action_to_policy(action: np.ndarray) -> np.ndarray:
    """One executed robot command -> policy-unit history / RTC entry."""
    return robot_state_to_policy(action)


def rtc_prefix_to_policy(prefix_robot: np.ndarray) -> np.ndarray:
    """Degree-space RTC prefix -> wire radians on the 14 arm joints."""
    out = np.asarray(prefix_robot, dtype=np.float32).copy()
    if out.ndim != 2 or out.shape[1] != ACTION_DIM:
        raise ValueError(f"RTC prefix must be [T,{ACTION_DIM}], got {out.shape}")
    out[:, :14] = np.deg2rad(out[:, :14]).astype(np.float32)
    return out
