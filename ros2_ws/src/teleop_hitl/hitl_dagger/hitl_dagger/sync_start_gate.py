"""Delay first switch_sync until WBC ready + continuous follower freshness."""

from __future__ import annotations

from enum import Enum, auto
from typing import Optional


class SyncStartDecision(Enum):
    WAIT = auto()
    READY = auto()
    TIMEOUT = auto()


class SyncStartGate:
    """Arm after takeover; fire switch_sync only when conditions hold.

    Conditions for READY:
      - armed
      - ``wbc_ready`` (JOINT_DIRECT applied, or WBC switch disabled by caller)
      - follower feedback continuously fresh for ``fresh_hold_s``
        (inter-sample gap never exceeds ``sample_stale_s``)

    TIMEOUT after ``max_wait_s`` from arm time (fail-closed: do not fire).
    """

    def __init__(
            self,
            *,
            fresh_hold_s: float = 0.4,
            max_wait_s: float = 4.0,
            sample_stale_s: float = 0.05,
    ) -> None:
        self._fresh_hold_s = max(0.0, float(fresh_hold_s))
        self._max_wait_s = max(0.0, float(max_wait_s))
        self._sample_stale_s = max(0.0, float(sample_stale_s))
        self._armed_at: Optional[float] = None
        self._last_feedback_at: Optional[float] = None
        self._streak_start: Optional[float] = None
        self._timed_out = False

    @property
    def pending(self) -> bool:
        return self._armed_at is not None and not self._timed_out

    def reset(self) -> None:
        self._armed_at = None
        self._last_feedback_at = None
        self._streak_start = None
        self._timed_out = False

    def arm(self, now: float) -> None:
        self._armed_at = float(now)
        self._last_feedback_at = None
        self._streak_start = None
        self._timed_out = False

    def note_feedback(self, now: float) -> None:
        """Record a follower joint-state sample (call on each fresh msg)."""
        if self._armed_at is None or self._timed_out:
            return
        t = float(now)
        if (self._last_feedback_at is None
                or (t - self._last_feedback_at) > self._sample_stale_s):
            self._streak_start = t
        self._last_feedback_at = t

    def evaluate(
            self,
            now: float,
            *,
            wbc_ready: bool,
    ) -> SyncStartDecision:
        if self._armed_at is None or self._timed_out:
            return SyncStartDecision.WAIT
        t = float(now)
        if (t - self._armed_at) >= self._max_wait_s:
            self._timed_out = True
            self._armed_at = None
            return SyncStartDecision.TIMEOUT
        if not wbc_ready:
            return SyncStartDecision.WAIT
        if self._streak_start is None or self._last_feedback_at is None:
            return SyncStartDecision.WAIT
        # Streak must still be live (last sample not stale relative to now).
        if (t - self._last_feedback_at) > self._sample_stale_s:
            self._streak_start = None
            return SyncStartDecision.WAIT
        if (self._last_feedback_at - self._streak_start) >= self._fresh_hold_s:
            return SyncStartDecision.READY
        return SyncStartDecision.WAIT

    def mark_fired(self) -> None:
        """Clear pending after switch_sync is published."""
        self._armed_at = None
        self._timed_out = False
        self._last_feedback_at = None
        self._streak_start = None
