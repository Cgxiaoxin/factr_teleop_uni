import pytest

from teleop_mapping import JointMapping


def test_sync_inverts_permutation_sign_and_zero_offset():
    mapping = JointMapping((2, 0, 1), (-1, 1, -1), (0.3, -0.4, 0.5))
    leader = (0.1, 0.2, 0.3)
    assert mapping.forward(leader) == pytest.approx((0.0, -0.3, 0.3))
    assert mapping.inverse(mapping.forward(leader)) == pytest.approx(leader)


def test_identity_preserves_existing_sync_target():
    values = (0.1, -0.5, 0.3, -1.0, 0.0, 0.2, -0.2)
    assert JointMapping().inverse(values) == values


@pytest.mark.parametrize("kwargs", [
    {"order": (0, 0)}, {"order": (0.0, 1.0)}, {"order": ()},
    {"signs": (0,) * 7}, {"signs": (True,) * 7},
    {"offsets": (float("nan"),) * 7}, {"offsets": (0,) * 6},
])
def test_invalid_calibration_is_rejected(kwargs):
    with pytest.raises(ValueError):
        JointMapping(**kwargs)


@pytest.mark.parametrize("values", [[0] * 6, [float("inf")] * 7])
def test_invalid_feedback_cannot_generate_sync_target(values):
    with pytest.raises(ValueError):
        JointMapping().inverse(values)
