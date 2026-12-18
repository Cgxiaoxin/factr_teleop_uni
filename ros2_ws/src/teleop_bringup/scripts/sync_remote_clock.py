#!/usr/bin/env python3
# Copyright (c) 2026
# SPDX-License-Identifier: Apache-2.0
"""Align this PC's wall clock with a remote follower host (e.g. Thor).

Cross-machine teleop stamps /joint_states with the remote host clock. The leader
rejects follower states when |local_now - stamp| exceeds runtime.state_timeout.
Wired RTT can be ~1ms while wall-clock skew is still hundreds of ms — this tool
fixes the wall clocks, not network latency.

Usage:
  sync_remote_clock.py --host user@6.6.7.101 --label thor
  TELEOP_REMOTE_SUDO_PASSWORD=... sync_remote_clock.py --host user@6.6.7.101

The sudo password comes only from TELEOP_REMOTE_SUDO_PASSWORD; docs/script/lib/env.sh
resolves it per profile (operator_ui.local.yaml sudo_passwords.<profile>).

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
PASSWORD_HINT = (
    "填写 ros2_ws/src/factr_operator_ui/config/operator_ui.local.yaml 的 "
    "sudo_passwords.{label}，或 export {env}_SUDO_PASSWORD"
)


class SudoError(RuntimeError):
    """Remote sudo refused: password missing or wrong."""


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


def classify_sudo_failure(detail: str, password_set: bool) -> str | None:
    """Return 'missing' / 'wrong' for sudo auth failures, None otherwise."""
    text = detail.lower()
    if "incorrect password" in text or "sorry, try again" in text:
        return "wrong"
    if "password is required" in text or "no password was provided" in text:
        return "wrong" if password_set else "missing"
    if "terminal is required" in text or "askpass" in text:
        return "wrong" if password_set else "missing"
    return None


def sudo_message(kind: str, label: str) -> str:
    hint = PASSWORD_HINT.format(label=label, env=label.upper())
    if kind == "missing":
        return f"{label} 未配置 sudo 密码，无法对时（{hint}）"
    return f"{label} sudo 密码错误，无法对时（{hint}）"


def _check_sudo(host: str, password: str | None, label: str, timeout: float) -> None:
    result = _ssh(host, f"{_sudo_prefix(password)} true", timeout=timeout)
    if result.returncode == 0:
        return
    detail = (result.stderr or result.stdout or "").strip()
    kind = classify_sudo_failure(detail, bool(password))
    if kind is not None:
        raise SudoError(sudo_message(kind, label))
    raise RuntimeError(f"remote sudo failed: {detail or result.returncode}")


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
        raise RuntimeError(f"failed to set remote clock: {detail or result.returncode}")


def _measure_skew(host: str, timeout: float) -> tuple[float, float, float]:
    t0 = time.time()
    remote = _remote_epoch(host, timeout)
    t1 = time.time()
    local_mid = 0.5 * (t0 + t1)
    return local_mid - remote, local_mid, remote


def consequence(skew: float | None, max_age: float, future_tol: float) -> str:
    """Explain what the leader will do with follower stamps at this skew (local-remote)."""
    if skew is None:
        return "未测得时钟偏差；若遥操时出现 Rejected follower state，先修复 SSH / 对时"
    if skew > max_age:
        return (f"本机比远端快 {skew:.2f}s > 主臂过期阈值 {max_age:.2f}s："
                "主臂将拒收从臂状态，小臂同步会被拒绝 / 遥操立即停止（UI 仍可能显示 READY）")
    if -skew > future_tol:
        return (f"本机比远端慢 {-skew:.2f}s > 主臂未来容差 {future_tol:.2f}s："
                "主臂将拒收从臂状态，小臂同步会被拒绝 / 遥操立即停止（UI 仍可能显示 READY）")
    return (f"偏差 {skew:+.3f}s 仍在主臂容差内（过期 {max_age:.2f}s / 未来 {future_tol:.2f}s），"
            "可以遥操，但网络抖动余量变小")


def sync_clock(
    host: str,
    *,
    max_skew_s: float,
    password: str | None,
    timeout: float,
    dry_run: bool,
    label: str = "remote",
    check_sudo: bool = False,
) -> float:
    _log(f"host={host} label={label}")
    skew, local_mid, remote = _measure_skew(host, timeout)
    _log(f"local={local_mid:.6f}  remote={remote:.6f}  skew(local-remote)={skew:+.6f}s")
    if abs(skew) <= max_skew_s:
        _log(f"OK: |skew|={abs(skew):.6f}s <= limit={max_skew_s:.3f}s")
        if check_sudo and not dry_run:
            try:
                _check_sudo(host, password, label, timeout)
                _log(f"sudo OK ({label})")
            except SudoError as exc:
                _log(f"WARN: {exc}；本次已对齐，下次漂移时将无法自动修正")
        return skew

    _log(
        f"WARN: clocks not aligned (|skew|={abs(skew):.6f}s > {max_skew_s:.3f}s). "
        "This is wall-clock offset, not wired packet delay."
    )
    if dry_run:
        _log("dry-run: not changing remote clock")
        return skew

    _check_sudo(host, password, label, timeout)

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
    parser.add_argument("--label", default="", help="Profile name for messages (thor / orin)")
    parser.add_argument(
        "--max-skew",
        type=float,
        default=0.05,
        help="Allowed |local-remote| seconds before correcting (default: 0.05)",
    )
    parser.add_argument("--timeout", type=float, default=15.0, help="SSH command timeout")
    parser.add_argument(
        "--leader-max-age", type=float, default=1.5,
        help="factr_leader runtime.state_timeout, for the consequence hint",
    )
    parser.add_argument(
        "--leader-future-tol", type=float, default=0.5,
        help="factr_leader future tolerance, for the consequence hint",
    )
    parser.add_argument(
        "--warn-only",
        action="store_true",
        help="Print warnings but exit 0 even if sync fails (launch-friendly)",
    )
    parser.add_argument("--dry-run", action="store_true", help="Measure only; do not set remote time")
    parser.add_argument(
        "--check-sudo", action="store_true",
        help="Validate the sudo password even when clocks are already aligned",
    )
    args = parser.parse_args(argv)
    label = args.label or args.host

    password = os.environ.get("TELEOP_REMOTE_SUDO_PASSWORD") or None
    try:
        skew = sync_clock(
            args.host,
            max_skew_s=args.max_skew,
            password=password,
            timeout=args.timeout,
            dry_run=args.dry_run,
            label=label,
            check_sudo=args.check_sudo,
        )
        if abs(skew) > args.max_skew and args.dry_run:
            _log(f"后果: {consequence(skew, args.leader_max_age, args.leader_future_tol)}")
            return 0 if args.warn_only else 1
        return 0
    except Exception as exc:  # noqa: BLE001 - CLI boundary
        _log(f"ERROR: {exc}")
        try:
            skew = _measure_skew(args.host, min(args.timeout, 5.0))[0]
        except Exception:  # noqa: BLE001 - best-effort hint only
            skew = None
        _log(f"后果: {consequence(skew, args.leader_max_age, args.leader_future_tol)}")
        return 0 if args.warn_only else 1


if __name__ == "__main__":
    sys.exit(main())
