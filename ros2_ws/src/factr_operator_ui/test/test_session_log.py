import json
import os
import subprocess
import time

import pytest

from factr_operator_ui.feedback_monitor import FeedbackMonitor
from factr_operator_ui.process_step import ProcessStep
from factr_operator_ui.remote_log import RemotePncLog
from factr_operator_ui.session_log import (
    MB,
    SessionRecorder,
    StepLogWriter,
    filter_lines,
    prune_sessions,
)
from factr_operator_ui.session_state import SessionState, UiMode
from factr_operator_ui.supervisor import SessionSupervisor


# --- filtering ---------------------------------------------------------------

def test_filter_lines_strips_ansi_keeps_keywords_and_collapses_repeats():
    lines = [
        "\x1b[33m[WARN] [1797584567.61] [control_node]: projecting q6=1.0472\x1b[0m",
        "[WARN] [1797584568.61] [control_node]: projecting q6=1.0471",
        "[WARN] [1797584569.61] [control_node]: projecting q6=1.0473",
        "[INFO] heartbeat",
        "[ERROR] gripper modbus protocol error",
        "Control runtime 故障",
        "process has died [pid 1234]",
    ]
    out, stats = filter_lines(lines)
    assert out[0].startswith("[WARN] [1797584567.61]") and "\x1b" not in out[0]
    assert out[1] == "    [上一行再重复 2 次]"
    assert "[ERROR] gripper modbus protocol error" in out
    assert "Control runtime 故障" in out
    assert not any("heartbeat" in line for line in out)
    assert stats["matched"] == 6
    assert stats["by_keyword"]["WARN"] == 3


def test_step_writer_keeps_head_matches_context_and_counts(tmp_path):
    path = tmp_path / "teleop.log"
    writer = StepLogWriter(path, head_lines=2, context_lines=1, clock=lambda: 0.0)
    for line in ["== start ==", "head 2", "noise 1", "noise 2", "context line",
                 "[WARN] Rejected follower state: stale", "[WARN] Rejected follower state: stale",
                 "after 1", "[ERROR] boom"]:
        writer.write(line)
    writer.close()
    text = path.read_text()
    assert "== start ==" in text and "head 2" in text
    assert "noise 1" not in text and "noise 2" not in text
    assert "context line" in text
    assert text.count("Rejected follower state") == 1
    assert "[上一行再重复 1 次]" in text
    assert "after 1" in text  # 1-line context before the ERROR
    stats = writer.stats()
    assert stats["warn"] == 2 and stats["error"] == 1 and stats["lines"] == 9


def test_step_writer_respects_size_cap(tmp_path):
    path = tmp_path / "s.log"
    writer = StepLogWriter(path, max_bytes=300, head_lines=0, clock=lambda: 0.0)
    for i in range(100):
        writer.write(f"[ERROR] unique failure {'x' * i}")
    writer.close()
    assert path.stat().st_size < 600
    assert "后续只计数" in path.read_text()
    assert writer.stats()["error"] == 100


# --- retention ---------------------------------------------------------------

def _make_session(root, name, size, mtime=None):
    d = root / name
    d.mkdir(parents=True)
    (d / "x.log").write_bytes(b"x" * size)
    if mtime is not None:
        os.utime(d, (mtime, mtime))
    return d


def test_prune_by_total_size_keeps_newest_and_current(tmp_path):
    a = _make_session(tmp_path, "20260101-000000_orin_x", 400)
    b = _make_session(tmp_path, "20260102-000000_orin_x", 400)
    c = _make_session(tmp_path, "20260103-000000_orin_x", 400)
    removed = prune_sessions(tmp_path, max_total_bytes=900, max_sessions=100,
                             max_age_days=1e6, keep=(a,))
    assert removed == [b]
    assert a.exists() and c.exists()


def test_prune_by_count_and_age(tmp_path):
    now = time.time()
    old = _make_session(tmp_path, "20250101-000000_thor_x", 10, mtime=now - 40 * 86400)
    s1 = _make_session(tmp_path, "20260101-000000_thor_x", 10)
    s2 = _make_session(tmp_path, "20260102-000000_thor_x", 10)
    s3 = _make_session(tmp_path, "20260103-000000_thor_x", 10)
    removed = prune_sessions(tmp_path, max_total_bytes=10 * MB, max_sessions=2,
                             max_age_days=30, now=now)
    assert removed == [old, s1]
    assert s2.exists() and s3.exists()


# --- remote pnc incremental pull ---------------------------------------------

class FakeRemoteHost:
    """Emulates `ssh target cmd` against an in-memory log file."""

    def __init__(self, content=b""):
        self.content = content
        self.commands = []
        self.fail = False

    def run(self, argv, **_kwargs):
        cmd = argv[-1]
        self.commands.append(cmd)
        if self.fail:
            return subprocess.CompletedProcess(argv, 255, stdout="", stderr="ssh: connect timeout")
        if cmd.startswith("stat"):
            return subprocess.CompletedProcess(argv, 0, stdout=f"{len(self.content)}\n", stderr="")
        start = int(cmd.split("tail -c +", 1)[1].split()[0]) - 1
        delta = int(cmd.split("head -c ", 1)[1].split()[0])
        text = self.content[start:start + delta].decode()
        if "grep" in cmd:
            lines = [ln for ln in text.splitlines() if any(
                k.lower() in ln.lower() for k in ("ERROR", "WARN", "故障", "failed", "died", "fault"))]
            text = "\n".join(lines) + ("\n" if lines else "")
            return subprocess.CompletedProcess(argv, 0 if lines else 1, stdout=text, stderr="")
        return subprocess.CompletedProcess(argv, 0, stdout=text, stderr="")


def test_remote_pull_only_fetches_new_bytes():
    host = FakeRemoteHost(b"old [ERROR] before session\n")
    log = RemotePncLog("nvidia@h", "orin", run=host.run)
    assert log.mark() == len(host.content)
    host.content += "[WARN] gripper slow\n[INFO] ok\nControl runtime 故障\n".encode()
    result = log.pull()
    assert result.error == ""
    assert "before session" not in result.raw
    assert result.excerpt == ["[WARN] gripper slow", "Control runtime 故障"]
    assert log.offset == len(host.content)
    again = log.pull()
    assert again.end - again.start == 0 and again.excerpt == []


def test_remote_pull_large_increment_filters_remotely():
    host = FakeRemoteHost(b"")
    log = RemotePncLog("nvidia@h", "orin", raw_limit=64, run=host.run)
    log.mark()
    host.content = b"[INFO] noise line\n" * 20 + b"[ERROR] fault A\n"
    result = log.pull()
    assert result.raw is None
    assert "grep -aiE" in host.commands[-1]
    assert result.excerpt == ["[ERROR] fault A"]


def test_remote_pull_handles_truncation_and_ssh_failure():
    host = FakeRemoteHost(b"x" * 100)
    log = RemotePncLog("nvidia@h", "orin", run=host.run)
    log.mark()
    host.content = b"[ERROR] fresh file\n"
    result = log.pull()
    assert result.reset and result.start == 0
    assert result.excerpt == ["[ERROR] fresh file"]
    host.fail = True
    failed = log.pull()
    assert "connect timeout" in failed.error


def test_remote_log_rejects_unsafe_profile():
    with pytest.raises(ValueError):
        RemotePncLog("h", "orin; rm -rf ~")


# --- recorder end to end -----------------------------------------------------

def _recorder(tmp_path, host):
    cfg = {"session_logs": {"dir": str(tmp_path / "logs")}}
    return SessionRecorder(
        cfg, remote_factory=lambda target, profile: RemotePncLog(target, profile, run=host.run)
    )


def test_recorder_session_lifecycle_writes_all_files(tmp_path):
    host = FakeRemoteHost(b"[ERROR] previous session\n")
    rec = _recorder(tmp_path, host)
    rec.begin("orin", "teleop_record")
    rec.mark_remote("nvidia@6.6.7.100")
    sink = rec.step_sink("thor_bringup")
    sink("[clock-sync] ERROR: orin 未配置 sudo 密码，无法对时")
    rec.event("command", op="switch_sync", ok=True)
    host.content += b"[ERROR] [control_node]: Control runtime fault\n"
    rec.anomaly("follower lost")
    rec.wait()
    session_dir = next((tmp_path / "logs").iterdir())
    host.content += b"[WARN] after anomaly\n"
    rec.end("DEGRADED", "operator")
    rec.wait()

    files = {p.name for p in session_dir.iterdir()}
    assert {"events.jsonl", "thor_bringup.log", "orin_pnc_excerpt.log",
            "orin_pnc_raw.log", "summary.json"} <= files
    excerpt = (session_dir / "orin_pnc_excerpt.log").read_text()
    assert "previous session" not in excerpt
    assert "Control runtime fault" in excerpt and "after anomaly" in excerpt
    kinds = [json.loads(line)["kind"] for line in (session_dir / "events.jsonl").read_text().splitlines()]
    assert kinds[:2] == ["session_start", "pnc_offset"]
    assert "anomaly" in kinds and kinds.count("pnc_pull") == 2 and kinds[-1] == "session_end"
    summary = json.loads((session_dir / "summary.json").read_text())
    assert summary["end_state"] == "DEGRADED" and summary["stop_reason"] == "operator"
    assert summary["steps"]["thor_bringup"]["error"] == 1
    assert len(summary["pnc_pulls"]) == 2
    assert any("未配置 sudo 密码" in line for line in summary["last_errors"])


def test_recorder_disabled_writes_nothing(tmp_path):
    rec = SessionRecorder({"session_logs": {"enabled": False, "dir": str(tmp_path / "l")}})
    rec.begin("thor", "teleop_record")
    assert rec.step_sink("a") is None
    rec.end("READY", "operator")
    assert not (tmp_path / "l").exists()


# --- pinned clock-sync lines -----------------------------------------------------

def test_process_step_pins_clock_sync_verdicts():
    script = ("echo '[clock-sync] host=nvidia@h label=orin'; "
              "echo '[clock-sync] ERROR: orin sudo 密码错误，无法对时'; "
              "echo '[clock-sync] 后果: 本机比远端快 12.00s'; echo '[remote] tail'")
    step = ProcessStep("thor_bringup", ["/bin/sh", "-c", script], {}, lambda: False, 5.0)
    step.start()
    step._proc.wait(timeout=5)
    step._join_reader()
    assert step.pinned.tail(20) == [
        "[clock-sync] ERROR: orin sudo 密码错误，无法对时",
        "[clock-sync] 后果: 本机比远端快 12.00s",
    ]
    assert len(step.logs.tail(10)) == 4


# --- feedback monitor ----------------------------------------------------------

def test_feedback_monitor_gap_stall_and_skew():
    events = []
    clock = {"mono": 0.0, "wall": 1000.0}
    mon = FeedbackMonitor(lambda kind, **f: events.append((kind, f)),
                          mono=lambda: clock["mono"], wall=lambda: clock["wall"])
    mon.on_sample("left", 1000.0)
    assert events == []  # inactive until READY
    mon.set_active(True)
    mon.on_sample("left", 1000.0)
    clock["mono"] += 0.01
    mon.on_sample("left", 1000.0)
    clock["mono"] += 1.5
    mon.poll()
    assert events[-1] == ("feedback_stalled", {"side": "left", "age_s": 1.5})
    mon.on_sample("left", clock["wall"])
    assert events[-1][0] == "feedback_gap" and events[-1][1]["recovered"] is True
    clock["wall"] += 12.0
    mon.on_sample("left", clock["wall"] - 12.0)
    mon.on_sample("left", clock["wall"] - 12.0)
    skews = [e for e in events if e[0] == "stamp_skew"]
    assert len(skews) == 1 and skews[0][1]["skew_s"] == pytest.approx(12.0)
    stats = mon.stats()
    assert stats["gap_count"]["left"] == 1
    assert stats["max_abs_skew_s"]["left"] == pytest.approx(12.0)


# --- supervisor integration ----------------------------------------------------

def test_supervisor_records_states_and_stop_reason(tmp_path):
    host = FakeRemoteHost(b"")
    rec = _recorder(tmp_path, host)
    healthy = {"a": False, "driver": True}
    cfg = {
        "log_ring_size": 100,
        "cleanup_stale_commands": [],
        "playbook_override": {"teleop_record": [{
            "id": "a", "argv": ["/bin/sh", "-c", "echo '[WARN] hello'; sleep 60"],
            "health_key": "a", "timeout_s": 5.0, "optional": False,
        }]},
    }
    mon = FeedbackMonitor(rec.event)
    sup = SessionSupervisor(repo_root=str(tmp_path), cfg=cfg,
                            health_fn=lambda k: healthy.get(k, False),
                            precheck_fn=lambda: (True, "ok"), recorder=rec,
                            feedback_monitor=mon)
    ok, _ = sup.start("orin", UiMode.teleop_record)
    assert ok
    sup.tick()
    healthy["a"] = True
    deadline = time.monotonic() + 5
    while sup.logic.state() != SessionState.READY and time.monotonic() < deadline:
        sup.tick()
        time.sleep(0.02)
    time.sleep(0.2)
    healthy["driver"] = False
    sup.tick()
    assert sup.logic.state() == SessionState.DEGRADED
    sup.stop(reason="operator")
    rec.wait()
    session_dir = next((tmp_path / "logs").iterdir())
    events = [json.loads(line) for line in (session_dir / "events.jsonl").read_text().splitlines()]
    transitions = [(e["from"], e["to"]) for e in events if e["kind"] == "state"]
    assert ("STARTING", "READY") in transitions and ("READY", "DEGRADED") in transitions
    assert any(e["kind"] == "stop" and e["reason"] == "operator" for e in events)
    assert "[WARN] hello" in (session_dir / "a.log").read_text()
    summary = json.loads((session_dir / "summary.json").read_text())
    assert summary["end_state"] == "DEGRADED"
    assert "feedback" in summary
