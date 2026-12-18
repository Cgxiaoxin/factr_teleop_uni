import math
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / "config" / "wbc_robot_bridge.yaml"

# Gento_Sky.urdf joint limits (rad), Joint1..Joint7.
URDF_MIN = [-2.9671, -2.0944, -2.9671, -2.5307, -2.9671, -math.pi / 3, -1.5708]
URDF_MAX = [2.9671, 2.0944, 2.9671, math.pi / 3, 2.9671, math.pi / 3, 1.5708]


def _params():
    data = yaml.safe_load(CONFIG.read_text())
    return data["wbc_robot_bridge"]["ros__parameters"]


def test_bridge_limits_within_urdf():
    params = _params()
    for side in ("left", "right"):
        lo = params[f"{side}_joint_min"]
        hi = params[f"{side}_joint_max"]
        for i in range(7):
            assert lo[i] >= URDF_MIN[i], f"{side} J{i + 1} min {lo[i]} < URDF {URDF_MIN[i]}"
            assert hi[i] <= URDF_MAX[i], f"{side} J{i + 1} max {hi[i]} > URDF {URDF_MAX[i]}"
            assert lo[i] < hi[i]
