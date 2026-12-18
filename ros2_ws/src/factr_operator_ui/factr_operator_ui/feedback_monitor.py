"""Watch follower /joint_states arrival gaps and stamp-vs-wall-clock skew.

Gaps show transport loss (WiFi / DDS / WBC stalled); skew shows the clock offset
the leader sees (it rejects states >2.5 s old or >2.5 s in the future).
Events go to the session log; nothing here affects control.
"""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from typing import Any


class FeedbackMonitor:
    def __init__(
        self,
        sink: Callable[..., None],
        *,
        gap_s: float = 0.3,
        stall_s: float = 1.0,
        skew_warn_s: float = 0.5,
        report_period_s: float = 10.0,
        mono: Callable[[], float] = time.monotonic,
        wall: Callable[[], float] = time.time,
    ) -> None:
        self._sink = sink
        self._gap_s = gap_s
        self._stall_s = stall_s
        self._skew_warn_s = skew_warn_s
        self._report_period_s = report_period_s
        self._mono = mono
        self._wall = wall
        self._lock = threading.Lock()
        self._active = False
        self._reset()

    def _reset(self) -> None:
        self._last: dict[str, float] = {}
        self._stalled: set[str] = set()
        self._skew_reported_at: dict[str, float] = {}
        self._gap_count: dict[str, int] = {}
        self._max_gap: dict[str, float] = {}
        self._max_abs_skew: dict[str, float] = {}

    def set_active(self, active: bool) -> None:
        with self._lock:
            if active and not self._active:
                self._reset()
            self._active = active

    def on_sample(self, side: str, stamp_s: float | None) -> None:
        events: list[tuple[str, dict[str, Any]]] = []
        with self._lock:
            if not self._active:
                return
            now = self._mono()
            last = self._last.get(side)
            if last is not None:
                gap = now - last
                if gap > self._max_gap.get(side, 0.0):
                    self._max_gap[side] = gap
                if gap > self._gap_s:
                    self._gap_count[side] = self._gap_count.get(side, 0) + 1
                    events.append(("feedback_gap", {
                        "side": side, "gap_s": round(gap, 3),
                        "recovered": side in self._stalled,
                    }))
            self._last[side] = now
            self._stalled.discard(side)
            if stamp_s:
                skew = self._wall() - stamp_s
                if abs(skew) > self._max_abs_skew.get(side, 0.0):
                    self._max_abs_skew[side] = abs(skew)
                reported = self._skew_reported_at.get(side, float("-inf"))
                if abs(skew) > self._skew_warn_s and now - reported >= self._report_period_s:
                    self._skew_reported_at[side] = now
                    events.append(("stamp_skew", {
                        "side": side, "skew_s": round(skew, 3),
                        "hint": "本机墙钟 - 从臂 stamp；>2.5 s 或 <-2.5 s 时主臂会拒收",
                    }))
        for kind, fields in events:
            self._sink(kind, **fields)

    def poll(self) -> None:
        events: list[dict[str, Any]] = []
        with self._lock:
            if not self._active:
                return
            now = self._mono()
            for side, last in self._last.items():
                age = now - last
                if age > self._stall_s and side not in self._stalled:
                    self._stalled.add(side)
                    events.append({"side": side, "age_s": round(age, 3)})
        for fields in events:
            self._sink("feedback_stalled", **fields)

    def stats(self) -> dict[str, Any]:
        with self._lock:
            return {
                "gap_count": dict(self._gap_count),
                "max_gap_s": {k: round(v, 3) for k, v in self._max_gap.items()},
                "max_abs_skew_s": {k: round(v, 3) for k, v in self._max_abs_skew.items()},
            }
