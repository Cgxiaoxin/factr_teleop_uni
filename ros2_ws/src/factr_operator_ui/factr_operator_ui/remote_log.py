"""Incremental pull of the remote pnc bringup log over SSH.

The remote bringup appends to ``~/.cache/factr_teleop/pnc_bringup_<profile>.log``
(docs/script/lib/env.sh). ``mark()`` records its size at session start; ``pull()``
fetches only bytes appended since then. Small increments come back raw and are
filtered locally; large ones are grep-filtered on the remote side.
"""

from __future__ import annotations

import re
import shlex
import subprocess
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

from factr_operator_ui.session_log import MB, PNC_PATTERN, filter_lines

REMOTE_LINE_CAP = 20000


@dataclass
class PullResult:
    start: int = 0
    end: int = 0
    raw: str | None = None
    excerpt: list[str] = field(default_factory=list)
    stats: dict[str, Any] = field(default_factory=dict)
    error: str = ""
    reset: bool = False

    def summary(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "start": self.start,
            "end": self.end,
            "bytes": self.end - self.start,
            "raw_saved": self.raw is not None,
            **self.stats,
        }
        if self.reset:
            out["reset"] = True
        if self.error:
            out["error"] = self.error
        return out


class RemotePncLog:
    def __init__(
        self,
        ssh_target: str,
        profile: str,
        *,
        raw_limit: int = 1 * MB,
        connect_timeout_s: int = 3,
        timeout_s: float = 15.0,
        run: Callable[..., subprocess.CompletedProcess] = subprocess.run,
    ) -> None:
        if not re.fullmatch(r"[A-Za-z0-9_-]+", profile):
            raise ValueError(f"invalid profile name: {profile!r}")
        self.ssh_target = ssh_target
        self.path = f"~/.cache/factr_teleop/pnc_bringup_{profile}.log"
        self._path_expr = f'"$HOME/.cache/factr_teleop/pnc_bringup_{profile}.log"'
        self.raw_limit = raw_limit
        self._connect_timeout_s = connect_timeout_s
        self._timeout_s = timeout_s
        self._run = run
        self.offset: int | None = None
        self.last_error = ""

    def _ssh(self, remote_cmd: str) -> subprocess.CompletedProcess:
        return self._run(
            [
                "ssh",
                "-o", "BatchMode=yes",
                "-o", f"ConnectTimeout={self._connect_timeout_s}",
                "-o", "StrictHostKeyChecking=accept-new",
                self.ssh_target,
                remote_cmd,
            ],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=self._timeout_s,
            check=False,
        )

    def size(self) -> int | None:
        try:
            result = self._ssh(f"stat -c %s {self._path_expr} 2>/dev/null || echo 0")
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.last_error = f"ssh stat failed: {exc}"
            return None
        if result.returncode != 0:
            self.last_error = (result.stderr or "").strip() or f"ssh exit {result.returncode}"
            return None
        try:
            return int(result.stdout.strip().splitlines()[-1])
        except (ValueError, IndexError):
            self.last_error = f"bad stat output: {result.stdout!r}"
            return None

    def mark(self) -> int | None:
        self.last_error = ""
        self.offset = self.size()
        return self.offset

    def pull(self) -> PullResult:
        self.last_error = ""
        size = self.size()
        if size is None:
            return PullResult(error=self.last_error)
        reset = False
        if self.offset is None:
            # Offset unknown (mark failed): only look at the tail.
            start = max(0, size - self.raw_limit)
        elif size < self.offset:
            # Truncated or recreated since mark.
            start, reset = 0, True
        else:
            start = self.offset
        delta = size - start
        result = PullResult(start=start, end=size, reset=reset)
        if delta <= 0:
            self.offset = size
            result.stats = {"lines": 0, "matched": 0, "written": 0, "by_keyword": {}}
            return result

        slice_cmd = f"tail -c +{start + 1} {self._path_expr} | head -c {delta}"
        if delta <= self.raw_limit:
            cmd = slice_cmd
        else:
            cmd = (f"{slice_cmd} | grep -aiE {shlex.quote(PNC_PATTERN)} "
                   f"| tail -n {REMOTE_LINE_CAP}")
        try:
            proc = self._ssh(cmd)
        except (OSError, subprocess.TimeoutExpired) as exc:
            result.error = f"ssh read failed: {exc}"
            return result
        # grep exits 1 when nothing matched; that is not an error.
        if proc.returncode not in (0, 1):
            result.error = (proc.stderr or "").strip() or f"ssh exit {proc.returncode}"
            return result
        text = proc.stdout or ""
        if delta <= self.raw_limit:
            result.raw = text
        result.excerpt, result.stats = filter_lines(text.splitlines())
        self.offset = size
        return result
