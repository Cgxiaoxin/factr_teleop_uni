"""WBC /control mode mapping for control_arbiter (pure, no rclpy)."""

from __future__ import annotations

from typing import Optional

# robot_msgs SwitchControlMode.Request (see docs/C++/ros2_node.md)
TRAJECTORY = 0
JOINT_DIRECT = 1

POLICY_EXEC_MPC_TRAJECTORY = "mpc_trajectory"
POLICY_EXEC_BRIDGE_CHUNK = "bridge_chunk"
VALID_POLICY_EXEC_MODES = frozenset(
    {POLICY_EXEC_MPC_TRAJECTORY, POLICY_EXEC_BRIDGE_CHUNK})


def normalize_policy_exec_mode(value: str) -> str:
    mode = str(value or "").strip()
    if mode in VALID_POLICY_EXEC_MODES:
        return mode
    return POLICY_EXEC_MPC_TRAJECTORY


def policy_chunk_forward_enabled(policy_exec_mode: str) -> bool:
    return normalize_policy_exec_mode(policy_exec_mode) == POLICY_EXEC_BRIDGE_CHUNK


def desired_control_mode(state_name: str) -> Optional[int]:
    """Map arbiter ControlModeState.name → WBC control_mode enum."""
    if state_name == "AUTONOMOUS":
        return TRAJECTORY
    if state_name in ("IDLE", "HANDOVER_SYNC", "HUMAN", "FAULT"):
        return JOINT_DIRECT
    return None


def switch_request_fields(
        control_mode: int,
        *,
        servoing_mode: str = "impedance",
        rt_group: str = "AB",
) -> dict[str, object]:
    """Serialize fields for SwitchControlMode (test / logging)."""
    return {
        "control_mode": int(control_mode),
        "servoing_mode": str(servoing_mode),
        "rt_group": str(rt_group),
        "arm": "",
    }