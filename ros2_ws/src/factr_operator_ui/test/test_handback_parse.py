import json

from factr_operator_ui.handback_parse import normalize_handback, parse_handback_json


def test_parse_handback_json_round_trip():
    payload = {
        "ready": False,
        "threshold_rad": 0.174532925,
        "max_abs_err": 0.21,
        "tracking_ok": True,
        "reason": "",
        "joints": [
            {"name": "Joint1_R", "err_rad": 0.21, "over": True},
            {"name": "Joint2_R", "err_rad": -0.02, "over": False},
        ],
    }
    parsed = parse_handback_json(json.dumps(payload))
    assert parsed == normalize_handback(payload)


def test_parse_handback_strips_yaml_quotes():
    raw = "'{\"ready\": false, \"reason\": \"no_policy_intention\", \"joints\": []}'"
    parsed = parse_handback_json(raw)
    assert parsed is not None
    assert parsed["ready"] is False
    assert parsed["reason"] == "no_policy_intention"
    assert parsed["joints"] == []


def test_parse_handback_invalid_returns_none():
    assert parse_handback_json("") is None
    assert parse_handback_json("not-json") is None
    assert parse_handback_json("[]") is None