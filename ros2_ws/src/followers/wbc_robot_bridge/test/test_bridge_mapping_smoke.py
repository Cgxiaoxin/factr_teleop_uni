# SPDX-License-Identifier: Apache-2.0
"""Offline smoke: relative+absolute paths produce JointCommand-shaped payloads."""

import pytest

from wbc_robot_bridge.naming import teleop_to_wbc_names
from wbc_robot_bridge.relative_session import ArmSession


def test_dual_arm_joint_command_payload():
    left = ArmSession()
    right = ArmSession()
    fb = (0.0,) * 7
    left.map_leader((0.0,) * 7, fb)
    right.map_leader((0.0,) * 7, fb)
    l_cmd = left.map_leader((0.05,) + (0.0,) * 6, fb)
    r_cmd = right.accept_absolute((0.0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0))
    names = list(teleop_to_wbc_names("left")) + list(teleop_to_wbc_names("right"))
    positions = list(l_cmd) + list(r_cmd)
    assert len(names) == len(positions) == 14
    assert names[0] == "Joint1_L"
    assert names[7] == "Joint1_R"
    assert positions[0] == pytest.approx(0.05)
    assert positions[8] == pytest.approx(0.1)
