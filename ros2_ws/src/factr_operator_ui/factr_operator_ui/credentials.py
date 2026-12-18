"""Device-local config overrides and per-profile remote sudo passwords.

default.yaml ships ``sudo_passwords: {thor: "", orin: ""}``. Real values live in the
gitignored ``config/operator_ui.local.yaml`` of the source tree (same file read by
docs/script/lib/env.sh), so passwords are never committed.
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import Any

import yaml

LOCAL_CONFIG_NAME = "operator_ui.local.yaml"


def local_config_path(repo_root: str) -> Path:
    override = os.environ.get("FACTR_UI_CONFIG_DIR")
    base = Path(override) if override else (
        Path(repo_root) / "ros2_ws" / "src" / "factr_operator_ui" / "config"
    )
    return base / LOCAL_CONFIG_NAME


def merge_local_config(cfg: dict[str, Any], repo_root: str) -> dict[str, Any]:
    """Overlay operator_ui.local.yaml onto cfg (one level deep for dict values)."""
    path = local_config_path(repo_root)
    if not repo_root or not path.is_file():
        return cfg
    try:
        local = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError):
        return cfg
    if not isinstance(local, dict):
        return cfg
    merged = dict(cfg)
    for key, value in local.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = {**merged[key], **value}
        else:
            merged[key] = value
    return merged


def sudo_password(cfg: dict[str, Any], profile: str) -> str:
    """TELEOP_REMOTE_SUDO_PASSWORD > <PROFILE>_SUDO_PASSWORD > cfg sudo_passwords."""
    key = profile.strip().lower()
    explicit = os.environ.get("TELEOP_REMOTE_SUDO_PASSWORD")
    # env.sh marks values it resolved itself; those belong to one profile only.
    resolved_for = os.environ.get("_FACTR_SUDO_RESOLVED_FOR")
    if explicit and (not resolved_for or resolved_for == key):
        return explicit
    per_profile = os.environ.get(f"{key.upper()}_SUDO_PASSWORD")
    if per_profile:
        return per_profile
    value = (cfg.get("sudo_passwords") or {}).get(key)
    return str(value) if value else ""
