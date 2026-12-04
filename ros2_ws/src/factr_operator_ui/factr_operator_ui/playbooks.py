"""Startup playbooks for FACTR dual-arm teleop (Thor bringup + local factr_wbc)."""

from __future__ import annotations

import copy
import os
from typing import Any

from factr_operator_ui.session_state import UiMode

_CONTROLLER_IP = {
    "thor": "6.6.7.101",
}


def fastdds_profile_path(repo_root: str) -> str:
    """Optional FastDDS XML under ros2_ws (may be absent)."""
    return os.path.join(
        repo_root, "ros2_ws", "src", "teleop_bringup", "config", "fastrtps_teleop.xml"
    )


def _step_timeout(cfg: dict[str, Any]) -> float:
    return float(cfg.get("step_timeout_s", 120.0))


def _base_env(profile: str, repo_root: str, cfg: dict[str, Any]) -> dict[str, str]:
    key = profile.strip().lower()
    env: dict[str, str] = {
        "ROBOT_PROFILE": key,
        "ROBOT_IP": str(
            cfg.get("controller_ips", {}).get(key, _CONTROLLER_IP.get(key, "6.6.7.101"))
        ),
        "SIDE": str(cfg.get("side", os.environ.get("SIDE", "dual"))),
        "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
    }
    if "ros_domain_id" in cfg:
        env["ROS_DOMAIN_ID"] = str(cfg["ros_domain_id"])
    elif "ROS_DOMAIN_ID" in os.environ:
        env["ROS_DOMAIN_ID"] = os.environ["ROS_DOMAIN_ID"]
    if os.environ.get("TELEOP_REMOTE_SUDO_PASSWORD"):
        env["TELEOP_REMOTE_SUDO_PASSWORD"] = os.environ["TELEOP_REMOTE_SUDO_PASSWORD"]
    return env


def _make_step(
    step_id: str,
    argv: list[str],
    env: dict[str, str],
    health_key: str,
    timeout_s: float,
    optional: bool = False,
) -> dict[str, Any]:
    return {
        "id": step_id,
        "argv": argv,
        "env": copy.copy(env),
        "health_key": health_key,
        "timeout_s": timeout_s,
        "optional": optional,
    }


def _teleop_playbook(
    repo_root: str,
    profile: str,
    cfg: dict[str, Any],
) -> list[dict[str, Any]]:
    timeout_s = _step_timeout(cfg)
    env = _base_env(profile, repo_root, cfg)
    script_dir = os.path.join(repo_root, "docs", "script")
    return [
        _make_step(
            "thor_bringup",
            ["bash", os.path.join(script_dir, "start_thor_bringup.sh")],
            env,
            "thor",
            timeout_s,
        ),
        _make_step(
            "teleop",
            ["bash", os.path.join(script_dir, "start_teleop_local.sh")],
            env,
            "teleop",
            timeout_s,
        ),
    ]


def playbook_for(
    mode: UiMode,
    repo_root: str,
    profile: str,
    cfg: dict[str, Any],
) -> list[dict[str, Any]]:
    """Return ordered startup steps for the given UI mode."""
    override = cfg.get("playbook_override", {})
    mode_key = mode.name
    if mode_key in override:
        return copy.deepcopy(override[mode_key])
    if mode == UiMode.teleop_record:
        return _teleop_playbook(repo_root, profile, cfg)
    if mode == UiMode.dagger:
        raise ValueError("DAgger mode is not supported in factr_operator_ui v1")
    raise ValueError(f"unsupported mode: {mode}")
