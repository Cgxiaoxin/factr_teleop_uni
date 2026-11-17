"""Arbiter profile YAML must stay aligned with factr_wbc pairing signs."""

from pathlib import Path

import yaml

HITL_ROOT = Path(__file__).resolve().parents[1]
# hitl_dagger → teleop_hitl → src
PAIRING_ROOT = HITL_ROOT.parent.parent / "teleop_bringup" / "config" / "factr_wbc"


def _arm_signs(document, node_name, side):
    return document[node_name]["ros__parameters"][f"{side}_joint_signs"]


def test_arbiter_thor_matches_device_a_wbc_pairing():
    arbiter = yaml.safe_load(
        (HITL_ROOT / "config" / "profiles" / "thor.yaml").read_text(encoding="utf-8")
    )
    pairing = yaml.safe_load(
        (PAIRING_ROOT / "device_a_wbc_thor.yaml").read_text(encoding="utf-8")
    )
    for side in ("left", "right"):
        assert _arm_signs(arbiter, "control_arbiter", side) == _arm_signs(
            pairing, "wbc_robot_bridge", side
        ), f"thor {side} joint_signs drifted from device_a_wbc_thor pairing"
