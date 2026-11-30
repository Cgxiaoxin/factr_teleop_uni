"""Build INFERENCE joint trajectory dicts from 16D policy vectors (pure, no rclpy)."""

from __future__ import annotations

import numpy as np

ARM_NAMES = [f"Joint{i}_{side}" for side in ("L", "R") for i in range(1, 8)]

RIGHT_OPEN_RAD = 0.097
RIGHT_MAX_COMMAND_RAD = 1.44


def policy_gripper_to_opening(command: float) -> float:
    """Map wired policy gripper command to WBC gripper opening (rad-scale)."""
    raw = float(np.clip(float(command) * 1.6, RIGHT_OPEN_RAD, RIGHT_MAX_COMMAND_RAD))
    return 1.0 - (raw - RIGHT_OPEN_RAD) / (RIGHT_MAX_COMMAND_RAD - RIGHT_OPEN_RAD)


def _policy_vector_to_positions_rad(vector: np.ndarray, *, include_gripper: bool) -> list[float]:
    v = np.asarray(vector, dtype=np.float64)
    if v.shape != (16,) or not np.isfinite(v).all():
        raise ValueError("policy vector must be a finite 16D array")
    positions = np.deg2rad(v[:14]).tolist()
    if include_gripper:
        positions.append(policy_gripper_to_opening(float(v[15])))
    return positions


def build_inference_joint_trajectory(
    *,
    action: np.ndarray,
    future: list[tuple[int, np.ndarray]],
    action_hz: float,
    include_gripper: bool,
) -> dict:
    """Return trajectory fields matching wired WbcRobot._trajectory semantics."""
    joint_names = ARM_NAMES + (["gripper_R"] if include_gripper else [])
    points: list[dict] = [
        {
            "positions_rad": _policy_vector_to_positions_rad(action, include_gripper=include_gripper),
            "time_from_start_s": 0.0,
        }
    ]
    for offset, future_action in future:
        points.append(
            {
                "positions_rad": _policy_vector_to_positions_rad(
                    future_action, include_gripper=include_gripper
                ),
                "time_from_start_s": float(offset) / float(action_hz),
            }
        )
    return {"source": "INFERENCE", "joint_names": joint_names, "points": points}