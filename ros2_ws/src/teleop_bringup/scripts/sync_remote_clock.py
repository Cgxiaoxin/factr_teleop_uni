#!/usr/bin/env python3
# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0
"""Align this PC's wall clock with a remote follower host (e.g. Thor).

Cross-machine teleop stamps /joint_states with the remote host clock. The leader
rejects follower states when |local_now - stamp| exceeds runtime.state_timeout.
Wired RTT can be ~1ms while wall-clock skew is still hundreds of ms — this tool
fixes the wall clocks, not network latency.

Usage:
  sync_remote_clock.py --host user@6.6.7.101
  TELEOP_REMOTE_SUDO_PASSWORD=... sync_remote_clock.py --host user@6.6.7.101

Exit codes: 0 aligned/synced, 1 failed (unless --warn-only).
"""

from __future__ import annotations

import argparse
import os
import shlex
import subprocess
import sys
import time


PREFIX = "[clock-sync]"


def _log(msg: str) -> None:
    print(f"{PREFIX} {msg}", flush=True)


def _ssh(host: str, remote_cmd: str, *, timeout: float) -> subprocess.CompletedProcess:
    return subprocess.run(
        [
            "ssh",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=5",
            "-o",
            "StrictHostKeyChecking=accept-new",
            host,
            remote_cmd,
        ],
        check=False,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


def _remote_epoch(host: str, timeout: float) -> float:
    result = _ssh(host, "date +%s.%N", timeout=timeout)
    if result.returncode != 0:
        err = (result.stderr or result.stdout or "").strip()
        raise RuntimeError(f"ssh date failed on {host}: {err or result.returncode}")
    return float(result.stdout.strip())


def _sudo_prefix(password: str | None) -> str:
    if password:
        return f"printf '%s\\n' {shlex.quote(password)} | sudo -S -p ''"
    return "sudo -n"


def _set_remote_epoch(host: str, epoch: float, password: str | None, timeout: float) -> None:
    # Pause unsynced chrony so it cannot immediately fight the manual step.
    sudo = _sudo_prefix(password)
    remote = (
        f"{sudo} systemctl stop chrony 2>/dev/null || {sudo} systemctl stop chronyd 2>/dev/null || true; "
        f"{sudo} date -u -s @{epoch:.3f} && {sudo} hwclock -w --utc; "
        f"{sudo} systemctl start chrony 2>/dev/null || {sudo} systemctl start chronyd 2>/dev/null || true"
    )
    result = _ssh(host, remote, timeout=timeout)
    if result.returncode != 0:
        detail = (result.stderr or result.stdout or "").strip()
        hint = ""
        if not password and "password" in detail.lower():
            hint = " Set TELEOP_REMOTE_SUDO_PASSWORD or NOPASSWD for date/hwclock."
        raise RuntimeError(f"failed to set remote clock: {detail or result.returncode}.{hint}")


def _measure_skew(host: str, timeout: float) -> tuple[float, float, float]:
    t0 = time.time()
    remote = _remote_epoch(host, timeout)
    t1 = time.time()
    local_mid = 0.5 * (t0 + t1)
    return local_mid - remote, local_mid, remote


def sync_clock(
    host: str,
    *,
    max_skew_s: float,
    password: str | None,
    timeout: float,
    dry_run: bool,
) -> float:
    _log(f"host={host}")
    skew, local_mid, remote = _measure_skew(host, timeout)
    _log(f"local={local_mid:.6f}  remote={remote:.6f}  skew(local-remote)={skew:+.6f}s")
    if abs(skew) <= max_skew_s:
        _log(f"OK: |skew|={abs(skew):.6f}s <= limit={max_skew_s:.3f}s")
        return skew

    _log(
        f"WARN: clocks not aligned (|skew|={abs(skew):.6f}s > {max_skew_s:.3f}s). "
        "This is wall-clock offset, not wired packet delay."
    )
    if dry_run:
        _log("dry-run: not changing remote clock")
        return skew

    # Iterate. Measure SSH RTT, set remote to now+half_RTT, then correct residual.
    last_skew = skew
    for attempt in range(1, 4):
        t0 = time.time()
        _ = _remote_epoch(host, timeout)
        rtt = max(time.time() - t0, 0.0)
        # Jump remote to "now"; half-RTT offsets SSH delay until date runs.
        # Do NOT add last_skew here — that double-counts and drives remote into the future.
        target = time.time() + 0.5 * rtt
        _log(
            f"attempt {attempt}/3: skew={last_skew:+.3f}s rtt≈{rtt:.3f}s "
            f"setting remote UTC to @{target:.3f} ..."
        )
        _set_remote_epoch(host, target, password, timeout)
        time.sleep(0.05)
        last_skew, local_mid, remote = _measure_skew(host, timeout)
        _log(f"after attempt {attempt}: remote={remote:.6f}  skew={last_skew:+.6f}s")
        if abs(last_skew) <= max_skew_s:
            _log(f"OK: aligned (|skew|={abs(last_skew):.6f}s)")
            return last_skew

    raise RuntimeError(
        f"still misaligned after sync (|skew|={abs(last_skew):.6f}s > {max_skew_s:.3f}s)"
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="SSH target, e.g. user@6.6.7.101")
    parser.add_argument(
        "--max-skew",
        type=float,
        default=0.05,
        help="Allowed |local-remote| seconds before correcting (default: 0.05)",
    )
    parser.add_argument("--timeout", type=float, default=15.0, help="SSH command timeout")
    parser.add_argument(
        "--warn-only",
        action="store_true",
        help="Print warnings but exit 0 even if sync fails (launch-friendly)",
    )
    parser.add_argument("--dry-run", action="store_true", help="Measure only; do not set remote time")
    args = parser.parse_args(argv)

    password = os.environ.get("TELEOP_REMOTE_SUDO_PASSWORD") or os.environ.get(
        "THOR_SUDO_PASSWORD"
    )
    try:
        skew = sync_clock(
            args.host,
            max_skew_s=args.max_skew,
            password=password,
            timeout=args.timeout,
            dry_run=args.dry_run,
        )
        if abs(skew) > args.max_skew and args.dry_run:
            return 0 if args.warn_only else 1
        return 0
    except Exception as exc:  # noqa: BLE001 - CLI boundary
        _log(f"ERROR: {exc}")
        _log(
            "Follower JointState stamps use the remote clock. Until clocks match, "
            "factr_leader may reject states as stale and refuse switch_sync."
        )
        return 0 if args.warn_only else 1


if __name__ == "__main__":
    sys.exit(main())
