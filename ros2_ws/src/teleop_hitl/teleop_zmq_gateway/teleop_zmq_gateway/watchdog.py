# SPDX-License-Identifier: Apache-2.0
"""Age / liveness helpers for ZMQ teleop frames."""


def is_stale(now_ns: int, t_ns: int, max_age_ns: int) -> bool:
    """Return True if ``now_ns - t_ns`` is strictly greater than ``max_age_ns``."""
    if max_age_ns < 0:
        raise ValueError("max_age_ns must be >= 0")
    return int(now_ns) - int(t_ns) > int(max_age_ns)
