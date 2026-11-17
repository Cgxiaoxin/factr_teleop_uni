# SPDX-License-Identifier: Apache-2.0
from wbc_robot_bridge.naming import (
    LEFT_TELEOP_JOINTS,
    LEFT_WBC_JOINTS,
    RIGHT_WBC_JOINTS,
    teleop_to_wbc_names,
    wbc_arm_positions,
)


def test_wbc_names_match_gento_convention():
    assert teleop_to_wbc_names("left") == LEFT_WBC_JOINTS
    assert LEFT_WBC_JOINTS[0] == "Joint1_L"
    assert RIGHT_WBC_JOINTS[-1] == "Joint7_R"
    assert LEFT_TELEOP_JOINTS[0] == "l_j1"


def test_extract_arm_from_combined_joint_states():
    names = list(LEFT_WBC_JOINTS) + list(RIGHT_WBC_JOINTS)
    positions = [float(i) * 0.1 for i in range(14)]
    left = wbc_arm_positions(names, positions, "left")
    right = wbc_arm_positions(names, positions, "right")
    assert left == tuple(positions[:7])
    assert right == tuple(positions[7:])


def test_missing_joint_returns_none():
    assert wbc_arm_positions(["Joint1_L"], [0.0], "left") is None
