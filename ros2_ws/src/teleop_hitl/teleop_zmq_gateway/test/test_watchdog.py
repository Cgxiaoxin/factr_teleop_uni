# SPDX-License-Identifier: Apache-2.0
from teleop_zmq_gateway.watchdog import is_stale


def test_stale():
    assert is_stale(1_000_000_000, 0, max_age_ns=500_000_000) is True
    assert is_stale(100, 0, max_age_ns=500_000_000) is False


def test_stale_equal_boundary_not_stale():
    assert is_stale(500_000_000, 0, max_age_ns=500_000_000) is False
