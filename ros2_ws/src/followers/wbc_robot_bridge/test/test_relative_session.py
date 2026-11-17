# SPDX-License-Identifier: Apache-2.0
import math

import pytest

from wbc_robot_bridge.relative_session import ArmSession, apply_relative, unwrap_delta


def test_unwrap_across_pi():
    assert unwrap_delta(-3.0, 3.0) == pytest.approx(-3.0 - 3.0 + 2 * math.pi)


def test_relative_seed_holds_feedback():
    session = ArmSession()
    feedback = (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7)
    leader = (0.0,) * 7
    out = session.map_leader(leader, feedback)
    assert out == feedback


def test_relative_tracks_leader_delta():
    session = ArmSession()
    feedback = (0.0,) * 7
    session.map_leader((0.0,) * 7, feedback)
    out = session.map_leader((0.1,) + (0.0,) * 6, feedback)
    assert out[0] == pytest.approx(0.1)
    assert out[1] == pytest.approx(0.0)


def test_absolute_passthrough_resets_relative_refs():
    session = ArmSession()
    session.map_leader((0.0,) * 7, (0.0,) * 7)
    out = session.accept_absolute((0.2,) * 7)
    assert out[0] == pytest.approx(0.2)
    assert session.follower_ref is None


def test_apply_relative_formula():
    continuous = [0.0] * 7
    mapped = apply_relative(
        leader_now=(0.5,) + (0.0,) * 6,
        leader_prev=(0.0,) * 7,
        leader_continuous=continuous,
        leader_cont_ref=(0.0,) * 7,
        follower_ref=(1.0,) + (0.0,) * 6,
        order=list(range(7)),
        signs=[1.0] * 7,
    )
    assert mapped[0] == pytest.approx(1.5)
    assert continuous[0] == pytest.approx(0.5)
