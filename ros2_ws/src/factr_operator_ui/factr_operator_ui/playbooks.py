"""Startup playbooks: teleop (DDS) and dagger (ZMQ HITL)."""

from __future__ import annotations

import copy
import os
from typing import Any

from factr_operator_ui.credentials import sudo_password
from factr_operator_ui.session_state import UiMode

_CONTROLLER_IP = {
    "thor": "6.6.7.101",
    "orin": "6.6.7.190",
}

_BODY_IP = {
    "thor": "6.6.7.191",
    "orin": "6.6.7.190",
}


def fastdds_profile_path(repo_root: str) -> str:
    return os.path.join(
        repo_root, "ros2_ws", "src", "teleop_bringup", "config", "fastrtps_teleop.xml"
    )


def _step_timeout(cfg: dict[str, Any]) -> float:
    return float(cfg.get("step_timeout_s", 180.0))


def _base_env(profile: str, repo_root: str, cfg: dict[str, Any]) -> dict[str, str]:
    key = profile.strip().lower()
    env: dict[str, str] = {
        "ROBOT_PROFILE": key,
        "ROBOT_IP": str(
            cfg.get("controller_ips", {}).get(key, _CONTROLLER_IP.get(key, "6.6.7.101"))
        ),
        "ROBOT_BODY_IP": str(
            cfg.get("body_ips", {}).get(key, _BODY_IP.get(key, "6.6.7.191"))
        ),
        "SIDE": str(cfg.get("side", os.environ.get("SIDE", "dual"))),
        "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
        "INFERENCE_ENDPOINT": str(
            cfg.get("inference_endpoint")
            or os.environ.get("INFERENCE_ENDPOINT", "tcp://192.168.201.253:5557")
        ),
        "ROS_DOMAIN_ID_REMOTE": str(cfg.get("ros_domain_id_remote", "0")),
    }
    if "ros_domain_id" in cfg:
        env["ROS_DOMAIN_ID"] = str(cfg["ros_domain_id"])
    elif "ROS_DOMAIN_ID" in os.environ:
        env["ROS_DOMAIN_ID"] = os.environ["ROS_DOMAIN_ID"]
    # Always set (even empty) so a password inherited for another profile never leaks.
    password = sudo_password(cfg, key)
    env["TELEOP_REMOTE_SUDO_PASSWORD"] = password
    env["_FACTR_SUDO_RESOLVED_FOR"] = key if password else ""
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


def _script(repo_root: str, name: str) -> str:
    return os.path.join(repo_root, "docs", "script", name)


def _teleop_playbook(
    repo_root: str,
    profile: str,
    cfg: dict[str, Any],
) -> list[dict[str, Any]]:
    timeout_s = _step_timeout(cfg)
    env = _base_env(profile, repo_root, cfg)
    return [
        _make_step(
            "thor_bringup",
            ["bash", _script(repo_root, "start_thor_bringup.sh")],
            env,
            "thor",
            timeout_s,
        ),
        _make_step(
            "teleop",
            ["bash", _script(repo_root, "start_teleop_local.sh")],
            env,
            "teleop",
            timeout_s,
        ),
    ]


def _dagger_playbook(
    repo_root: str,
    profile: str,
    cfg: dict[str, Any],
) -> list[dict[str, Any]]:
    """Remote pnc → remote hitl_thor → PC factr_leader_zmq. Cameras not started."""
    timeout_s = _step_timeout(cfg)
    env = _base_env(profile, repo_root, cfg)
    return [
        _make_step(
            "thor_bringup",
            ["bash", _script(repo_root, "start_thor_bringup.sh")],
            env,
            "thor",
            timeout_s,
        ),
        _make_step(
            "hitl",
            ["bash", _script(repo_root, "start_remote_hitl.sh")],
            env,
            "arbiter",
            timeout_s,
        ),
        _make_step(
            "leaders",
            ["bash", _script(repo_root, "start_dagger_local.sh")],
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
    override = cfg.get("playbook_override", {})
    mode_key = mode.name
    if mode_key in override:
        return copy.deepcopy(override[mode_key])
    if mode == UiMode.teleop_record:
        return _teleop_playbook(repo_root, profile, cfg)
    if mode == UiMode.dagger:
        return _dagger_playbook(repo_root, profile, cfg)
    raise ValueError(f"unsupported mode: {mode}")
