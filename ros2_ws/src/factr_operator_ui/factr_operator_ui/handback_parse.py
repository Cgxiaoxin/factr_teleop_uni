"""Parse /skye/handback_status JSON for operator UI mailbox."""

from __future__ import annotations

import json
from typing import Any


def normalize_handback(payload: dict[str, Any]) -> dict[str, Any]:
    joints_in = payload.get("joints")
    joints: list[dict[str, Any]] = []
    if isinstance(joints_in, list):
        for entry in joints_in:
            if not isinstance(entry, dict):
                continue
            name = entry.get("name")
            if not isinstance(name, str):
                continue
            joints.append(
                {
                    "name": name,
                    "err_rad": float(entry.get("err_rad", 0.0)),
                    "over": bool(entry.get("over", False)),
                }
            )
    return {
        "ready": bool(payload.get("ready", False)),
        "threshold_rad": float(payload.get("threshold_rad", 0.0)),
        "max_abs_err": float(payload.get("max_abs_err", 0.0)),
        "tracking_ok": bool(payload.get("tracking_ok", True)),
        "reason": str(payload.get("reason") or ""),
        "joints": joints,
    }


def parse_handback_json(raw: str) -> dict[str, Any] | None:
    text = (raw or "").strip()
    if not text:
        return None
    # ros2 echo may wrap YAML string literals in quotes.
    if (text.startswith("'") and text.endswith("'")) or (
        text.startswith('"') and text.endswith('"')
    ):
        text = text[1:-1]
    try:
        payload = json.loads(text)
    except (TypeError, ValueError, json.JSONDecodeError):
        return None
    if not isinstance(payload, dict):
        return None
    return normalize_handback(payload)