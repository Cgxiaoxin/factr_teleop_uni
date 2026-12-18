"""Persistent per-session diagnostics with bounded disk usage.

Layout (one directory per session under ``session_logs.dir``)::

    20261218-153000_orin_teleop_record/
      events.jsonl            state transitions, commands, stop reason, feedback gaps
      thor_bringup.log        filtered step output (head + WARN/ERROR + context)
      teleop.log
      orin_pnc_excerpt.log    remote pnc log, only bytes appended during the session
      orin_pnc_raw.log        same bytes unfiltered when the increment is small
      summary.json            written when the session ends

Total size is capped (default 200 MB) by deleting the oldest sessions.
"""

from __future__ import annotations

import json
import logging
import os
import re
import shutil
import threading
import time
from collections import Counter, deque
from collections.abc import Callable
from pathlib import Path
from typing import Any

logger = logging.getLogger(__name__)

MB = 1024 * 1024

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]")
PNC_PATTERN = r"ERROR|WARN|故障|failed|died|fault"
PNC_RE = re.compile(PNC_PATTERN, re.IGNORECASE)
STEP_KEEP_RE = re.compile(
    PNC_PATTERN
    + r"|FATAL|Traceback|Exception|Rejected|expired|leader stop|后果|"
    r"\[clock-sync\]|\[remote\]|^==",
    re.IGNORECASE,
)
ERROR_RE = re.compile(r"ERROR|FATAL|Traceback|failed|died|fault|故障", re.IGNORECASE)
WARN_RE = re.compile(r"WARN", re.IGNORECASE)
_NUMBER_RE = re.compile(r"[-+]?\d+(?:\.\d+)?")


def strip_ansi(text: str) -> str:
    return ANSI_RE.sub("", text)


def normalize(line: str) -> str:
    """Repeat key: digits (timestamps, pids, values) do not make a line unique."""
    return _NUMBER_RE.sub("#", line).strip()


class RepeatCollapser:
    """Emit the first line of a run of equal (normalized) lines, then a count."""

    def __init__(self) -> None:
        self._key: str | None = None
        self._extra = 0

    def push(self, line: str) -> list[str]:
        key = normalize(line)
        if key == self._key:
            self._extra += 1
            return []
        out = self.flush()
        self._key = key
        return out + [line]

    def flush(self) -> list[str]:
        out = [f"    [上一行再重复 {self._extra} 次]"] if self._extra else []
        self._key = None
        self._extra = 0
        return out


def filter_lines(lines: list[str], pattern: re.Pattern[str] = PNC_RE) -> tuple[list[str], dict]:
    """Keep matching lines, collapse consecutive repeats; return lines + stats."""
    collapser = RepeatCollapser()
    out: list[str] = []
    kept = 0
    counts: Counter[str] = Counter()
    for raw in lines:
        line = strip_ansi(raw).rstrip()
        match = pattern.search(line)
        if not match:
            continue
        kept += 1
        counts[match.group(0).upper() if match.group(0).isascii() else match.group(0)] += 1
        out.extend(collapser.push(line))
    out.extend(collapser.flush())
    return out, {"lines": len(lines), "matched": kept, "written": len(out), "by_keyword": dict(counts)}


def _now_text(clock: Callable[[], float]) -> str:
    t = clock()
    return time.strftime("%H:%M:%S", time.localtime(t)) + f".{int((t % 1) * 1000):03d}"


class StepLogWriter:
    """Filtered, size-capped file sink for one playbook step's stdout."""

    def __init__(
        self,
        path: Path,
        *,
        max_bytes: int = 5 * MB,
        head_lines: int = 40,
        context_lines: int = 5,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self.path = path
        self._max_bytes = max_bytes
        self._head_lines = head_lines
        self._context: deque[str] = deque(maxlen=context_lines)
        self._clock = clock
        self._collapser = RepeatCollapser()
        self._lock = threading.Lock()
        self._fh = path.open("a", encoding="utf-8")
        self._bytes = 0
        self._capped = False
        self.lines = 0
        self.warn = 0
        self.error = 0
        self.last_errors: deque[str] = deque(maxlen=10)

    def write(self, raw: str) -> None:
        line = strip_ansi(raw).rstrip()
        with self._lock:
            if self._fh is None:
                return
            self.lines += 1
            keep = STEP_KEEP_RE.search(line) is not None
            if ERROR_RE.search(line):
                self.error += 1
                self.last_errors.append(line)
            elif WARN_RE.search(line):
                self.warn += 1
            if self._capped:
                return
            if self.lines <= self._head_lines or keep:
                for ctx in self._context:
                    self._emit(ctx)
                self._context.clear()
                self._emit(line)
            else:
                self._context.append(line)

    def _emit(self, line: str) -> None:
        for out in self._collapser.push(line):
            text = f"{_now_text(self._clock)} {out}\n"
            self._bytes += len(text.encode("utf-8"))
            self._fh.write(text)
            if self._bytes >= self._max_bytes:
                self._fh.write(f"[日志达到上限 {self._max_bytes // MB} MB，后续只计数]\n")
                self._capped = True
                break
        self._fh.flush()

    def close(self) -> None:
        with self._lock:
            if self._fh is None:
                return
            if not self._capped:
                for out in self._collapser.flush():
                    self._fh.write(f"{_now_text(self._clock)} {out}\n")
            self._fh.close()
            self._fh = None

    def stats(self) -> dict[str, Any]:
        return {"lines": self.lines, "warn": self.warn, "error": self.error,
                "bytes": self._bytes, "capped": self._capped}


class SessionLog:
    """Files of one session directory."""

    def __init__(
        self,
        root: Path,
        profile: str,
        mode: str,
        *,
        step_max_bytes: int = 5 * MB,
        events_max_bytes: int = 2 * MB,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self._clock = clock
        self.profile = profile
        self.mode = mode
        self.started_at = clock()
        stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(self.started_at))
        base = f"{stamp}_{profile}_{mode}"
        root.mkdir(parents=True, exist_ok=True)
        path = root / base
        n = 1
        while path.exists():
            n += 1
            path = root / f"{base}_{n}"
        path.mkdir()
        self.dir = path
        self._step_max_bytes = step_max_bytes
        self._events_max_bytes = events_max_bytes
        self._events_bytes = 0
        self._events_dropped = 0
        self.event_counts: Counter[str] = Counter()
        self._writers: dict[str, StepLogWriter] = {}
        self._lock = threading.Lock()
        self.pnc_pulls: list[dict[str, Any]] = []

    def event(self, kind: str, **fields: Any) -> None:
        t = self._clock()
        record = {
            "t": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(t)) + f".{int((t % 1) * 1000):03d}",
            "kind": kind,
            **fields,
        }
        text = json.dumps(record, ensure_ascii=False, default=str) + "\n"
        with self._lock:
            self.event_counts[kind] += 1
            if self._events_bytes + len(text) > self._events_max_bytes:
                self._events_dropped += 1
                return
            self._events_bytes += len(text.encode("utf-8"))
            with (self.dir / "events.jsonl").open("a", encoding="utf-8") as fh:
                fh.write(text)

    def step_sink(self, step_id: str) -> Callable[[str], None]:
        with self._lock:
            writer = self._writers.get(step_id)
            if writer is None:
                writer = StepLogWriter(
                    self.dir / f"{step_id}.log", max_bytes=self._step_max_bytes, clock=self._clock
                )
                self._writers[step_id] = writer
        return writer.write

    def append_text(self, name: str, text: str) -> None:
        with self._lock, (self.dir / name).open("a", encoding="utf-8") as fh:
            fh.write(text)

    def finalize(self, end_state: str, stop_reason: str, extra: dict[str, Any] | None = None) -> dict:
        with self._lock:
            writers = dict(self._writers)
        for writer in writers.values():
            writer.close()
        ended = self._clock()
        last_errors = [
            f"[{step_id}] {line}" for step_id, w in writers.items() for line in w.last_errors
        ][-20:]
        summary = {
            "profile": self.profile,
            "mode": self.mode,
            "started_at": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(self.started_at)),
            "ended_at": time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(ended)),
            "duration_s": round(ended - self.started_at, 1),
            "end_state": end_state,
            "stop_reason": stop_reason,
            "steps": {step_id: w.stats() for step_id, w in writers.items()},
            "events": dict(self.event_counts),
            "events_dropped": self._events_dropped,
            "pnc_pulls": self.pnc_pulls,
            "last_errors": last_errors,
            **(extra or {}),
        }
        (self.dir / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2, default=str), encoding="utf-8"
        )
        return summary


def _dir_size(path: Path) -> int:
    total = 0
    for root, _dirs, files in os.walk(path):
        for name in files:
            try:
                total += os.path.getsize(os.path.join(root, name))
            except OSError:
                pass
    return total


def prune_sessions(
    root: Path,
    *,
    max_total_bytes: int,
    max_sessions: int,
    max_age_days: float,
    keep: tuple[Path, ...] = (),
    now: float | None = None,
) -> list[Path]:
    """Delete oldest session dirs by age, then count, then total size."""
    if not root.is_dir():
        return []
    now = time.time() if now is None else now
    keep_set = {p.resolve() for p in keep}
    dirs = sorted((d for d in root.iterdir() if d.is_dir()), key=lambda d: d.name)
    sizes = {d: _dir_size(d) for d in dirs}
    removed: list[Path] = []

    def remove(d: Path) -> None:
        shutil.rmtree(d, ignore_errors=True)
        removed.append(d)

    candidates = [d for d in dirs if d.resolve() not in keep_set]
    for d in list(candidates):
        try:
            age_days = (now - d.stat().st_mtime) / 86400.0
        except OSError:
            continue
        if age_days > max_age_days:
            remove(d)
            candidates.remove(d)
    remaining = [d for d in dirs if d not in removed]
    while len(remaining) > max_sessions and candidates:
        d = candidates.pop(0)
        remove(d)
        remaining.remove(d)
    total = sum(sizes[d] for d in remaining)
    while total > max_total_bytes and candidates:
        d = candidates.pop(0)
        remove(d)
        remaining.remove(d)
        total -= sizes[d]
    return removed


class SessionRecorder:
    """Owns the current SessionLog plus remote pnc log increments."""

    def __init__(
        self,
        cfg: dict[str, Any],
        *,
        remote_factory: Callable[[str, str], Any] | None = None,
        clock: Callable[[], float] = time.time,
    ) -> None:
        lc = cfg.get("session_logs") or {}
        self.enabled = bool(lc.get("enabled", True))
        self.root = Path(os.path.expanduser(str(lc.get("dir", "~/.factr_teleop/logs"))))
        self.max_total_bytes = int(float(lc.get("max_total_mb", 200)) * MB)
        self.max_sessions = int(lc.get("max_sessions", 300))
        self.max_age_days = float(lc.get("max_age_days", 30))
        self.step_max_bytes = int(float(lc.get("step_max_mb", 5)) * MB)
        self.pnc_raw_limit = int(float(lc.get("pnc_raw_max_mb", 1)) * MB)
        self.pull_remote = bool(lc.get("pull_remote_pnc", True))
        self.anomaly_pull_period_s = float(lc.get("anomaly_pull_period_s", 30.0))
        self._clock = clock
        if remote_factory is None:
            from factr_operator_ui.remote_log import RemotePncLog

            def remote_factory(target: str, profile: str) -> Any:
                return RemotePncLog(target, profile, raw_limit=self.pnc_raw_limit)

        self._remote_factory = remote_factory
        self._lock = threading.Lock()
        self.current: SessionLog | None = None
        self._remote: Any = None
        self._last_anomaly_pull = float("-inf")
        self._threads: list[threading.Thread] = []

    def prune(self) -> list[Path]:
        if not self.enabled:
            return []
        keep = (self.current.dir,) if self.current is not None else ()
        try:
            removed = prune_sessions(
                self.root,
                max_total_bytes=self.max_total_bytes,
                max_sessions=self.max_sessions,
                max_age_days=self.max_age_days,
                keep=keep,
            )
        except OSError:
            logger.exception("session log prune failed")
            return []
        if removed:
            logger.info("session logs pruned: %d dirs", len(removed))
        return removed

    def begin(self, profile: str, mode: str) -> None:
        if not self.enabled:
            return
        if self.current is not None:
            self.end("ABANDONED", "new session started")
        self.prune()
        try:
            session = SessionLog(
                self.root, profile, mode, step_max_bytes=self.step_max_bytes, clock=self._clock
            )
        except OSError:
            logger.exception("cannot create session log dir under %s", self.root)
            return
        with self._lock:
            self.current = session
            self._remote = None
            self._last_anomaly_pull = float("-inf")
        session.event("session_start", profile=profile, mode=mode, dir=str(session.dir))
        logger.info("session log: %s", session.dir)

    def mark_remote(self, ssh_target: str) -> None:
        """Record the remote pnc log size so later pulls only fetch new bytes."""
        session = self.current
        if session is None or not self.pull_remote:
            return
        try:
            remote = self._remote_factory(ssh_target, session.profile)
            offset = remote.mark()
        except Exception as exc:  # noqa: BLE001 - diagnostics must never block a start
            session.event("pnc_offset", target=ssh_target, error=str(exc))
            return
        with self._lock:
            if self.current is session:
                self._remote = remote
        session.event("pnc_offset", target=ssh_target, path=remote.path, offset=offset,
                      error=remote.last_error or None)

    def step_sink(self, step_id: str) -> Callable[[str], None] | None:
        session = self.current
        return session.step_sink(step_id) if session is not None else None

    def event(self, kind: str, **fields: Any) -> None:
        session = self.current
        if session is not None:
            session.event(kind, **fields)

    def anomaly(self, reason: str) -> None:
        """Log an anomaly and pull the remote pnc increment (rate-limited)."""
        session = self.current
        if session is None:
            return
        session.event("anomaly", reason=reason)
        now = time.monotonic()
        with self._lock:
            remote = self._remote
            if remote is None or now - self._last_anomaly_pull < self.anomaly_pull_period_s:
                return
            self._last_anomaly_pull = now
        self._spawn(self._pull, session, remote, f"anomaly: {reason}")

    def end(self, end_state: str, stop_reason: str, extra: dict[str, Any] | None = None) -> None:
        with self._lock:
            session, remote = self.current, self._remote
            self.current = None
            self._remote = None
        if session is None:
            return

        def finish() -> None:
            if remote is not None:
                self._pull(session, remote, f"session end: {stop_reason}")
            session.event("session_end", end_state=end_state, stop_reason=stop_reason)
            try:
                session.finalize(end_state, stop_reason, extra)
            except OSError:
                logger.exception("session summary write failed")
            self.prune()

        self._spawn(finish)

    def wait(self, timeout: float = 30.0) -> None:
        deadline = time.monotonic() + timeout
        for thread in list(self._threads):
            thread.join(max(0.0, deadline - time.monotonic()))
        self._threads = [t for t in self._threads if t.is_alive()]

    def _spawn(self, target: Callable[..., None], *args: Any) -> None:
        self._threads = [t for t in self._threads if t.is_alive()]
        thread = threading.Thread(target=target, args=args, name="session-log", daemon=True)
        self._threads.append(thread)
        thread.start()

    def _pull(self, session: SessionLog, remote: Any, reason: str) -> None:
        try:
            result = remote.pull()
        except Exception as exc:  # noqa: BLE001 - diagnostics must never raise
            logger.exception("remote pnc pull failed")
            session.event("pnc_pull", reason=reason, error=str(exc))
            return
        info = {"reason": reason, **result.summary()}
        session.pnc_pulls.append(info)
        session.event("pnc_pull", **info)
        if result.error:
            return
        prefix = f"{session.profile}_pnc"
        header = (f"===== {time.strftime('%H:%M:%S', time.localtime(self._clock()))} "
                  f"{reason} bytes=[{result.start},{result.end}) =====\n")
        if result.excerpt:
            session.append_text(f"{prefix}_excerpt.log", header + "\n".join(result.excerpt) + "\n")
        if result.raw is not None:
            session.append_text(f"{prefix}_raw.log", header + strip_ansi(result.raw))
