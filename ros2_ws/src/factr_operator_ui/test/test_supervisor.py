import subprocess

from factr_operator_ui.session_state import SessionState, UiMode
from factr_operator_ui.supervisor import SessionSupervisor


def _mock_cfg(step_id: str = "a", health_key: str = "a", timeout_s: float = 3.0):
    return {
        "step_timeout_s": 5.0,
        "log_ring_size": 100,
        "cleanup_stale_commands": [],
        "precheck": {"skip_ping": True},
        "playbook_override": {
            "teleop_record": [
                {
                    "id": step_id,
                    "argv": ["/bin/sleep", "60"],
                    "health_key": health_key,
                    "timeout_s": timeout_s,
                    "optional": False,
                },
            ]
        },
    }


def _make_supervisor(tmp_path, cfg, healthy: dict, **kwargs):
    def health(key):
        return healthy.get(key, False)

    return SessionSupervisor(
        repo_root=str(tmp_path),
        cfg=cfg,
        health_fn=health,
        precheck_fn=lambda: (True, "ok"),
        **kwargs,
    )


def test_supervisor_mock_playbook(tmp_path, monkeypatch):
    healthy = {"a": False}
    sup = _make_supervisor(tmp_path, _mock_cfg(), healthy)
    ok, _ = sup.start("thor", UiMode.teleop_record)
    assert ok
    # still starting
    for _ in range(5):
        sup.tick()
    healthy["a"] = True
    for _ in range(20):
        sup.tick()
        if sup.logic.state() == SessionState.READY:
            break
    assert sup.logic.state() == SessionState.READY
    ok, _ = sup.stop()
    assert ok
    assert sup.logic.state() == SessionState.IDLE


def test_step_timeout_marks_failed(tmp_path, monkeypatch):
    healthy = {"a": False}
    sup = _make_supervisor(tmp_path, _mock_cfg(timeout_s=3.0), healthy)
    ok, _ = sup.start("thor", UiMode.teleop_record)
    assert ok

    t = 0.0

    def fake_monotonic():
        return t

    monkeypatch.setattr("factr_operator_ui.supervisor.time.monotonic", fake_monotonic)

    sup.tick()
    assert sup.logic.state() == SessionState.STARTING

    t = 3.1
    sup.tick()
    assert sup.logic.state() == SessionState.FAILED


def test_ready_unhealthy_driver_degraded(tmp_path):
    healthy = {"driver": True}
    sup = _make_supervisor(
        tmp_path,
        _mock_cfg(step_id="driver", health_key="driver"),
        healthy,
    )
    ok, _ = sup.start("thor", UiMode.teleop_record)
    assert ok

    for _ in range(20):
        sup.tick()
        if sup.logic.state() == SessionState.READY:
            break

    assert sup.logic.state() == SessionState.READY

    healthy["driver"] = False
    sup.tick()
    assert sup.logic.state() == SessionState.DEGRADED


def test_degrade_invokes_callback_once(tmp_path):
    healthy = {"driver": True}
    calls = []
    sup = _make_supervisor(
        tmp_path,
        _mock_cfg(step_id="driver", health_key="driver"),
        healthy,
        on_degraded=lambda: calls.append("stop"),
    )
    sup.start("thor", UiMode.teleop_record)
    for _ in range(20):
        sup.tick()
        if sup.logic.state() == SessionState.READY:
            break

    healthy["driver"] = False
    sup.tick()
    sup.tick()
    assert sup.logic.state() == SessionState.DEGRADED
    assert calls == ["stop"]


def test_on_before_stop_failure_does_not_block_stop(tmp_path):
    healthy = {"driver": True}

    def boom():
        raise RuntimeError("recorder stop failed")

    sup = _make_supervisor(
        tmp_path,
        _mock_cfg(step_id="driver", health_key="driver"),
        healthy,
        on_before_stop=boom,
    )
    sup.start("thor", UiMode.teleop_record)
    for _ in range(20):
        sup.tick()
        if sup.logic.state() == SessionState.READY:
            break

    ok, _ = sup.stop()
    assert ok
    assert sup.logic.state() == SessionState.IDLE


def test_cleanup_stale_reports_empty_config(tmp_path):
    sup = _make_supervisor(tmp_path, _mock_cfg(), {})
    ok, reason = sup.run_cleanup_stale()
    assert ok
    assert "cleanup_stale_commands" in reason


def test_cleanup_stale_pkill_exit_1_is_ok(tmp_path, monkeypatch):
    def fake_run(argv, **kwargs):
        class R:
            returncode = 1
            stdout = ""
            stderr = ""

        return R()

    monkeypatch.setattr("factr_operator_ui.supervisor.subprocess.run", fake_run)
    sup = _make_supervisor(
        tmp_path,
        {
            **_mock_cfg(),
            "cleanup_stale_commands": [["pkill", "-f", "skye_robot_driver"]],
        },
        {},
    )
    ok, reason = sup.run_cleanup_stale()
    assert ok, reason


def _precheck_cfg(tmp_path, *, mode_key: str = "dagger"):
    xml = (tmp_path / "skye_ros2_ws" / "src" / "skye_robot_driver"
           / "config" / "fastrtps_teleop.xml")
    xml.parent.mkdir(parents=True)
    xml.write_text("<xml/>")
    return {
        "step_timeout_s": 5.0,
        "log_ring_size": 100,
        "cleanup_stale_commands": [["pkill", "-f", "skye_robot_driver"]],
        "precheck": {"skip_ping": True},
        "playbook_override": {
            mode_key: [
                {
                    "id": "driver",
                    "argv": ["/bin/true"],
                    "health_key": "driver",
                    "timeout_s": 3.0,
                    "optional": False,
                }
            ]
        },
    }


def _teleop_record_precheck_cfg(tmp_path, cleanup_commands):
    script = tmp_path / "docs" / "script" / "start_teleop_local.sh"
    script.parent.mkdir(parents=True, exist_ok=True)
    script.write_text("#!/bin/true\n")
    return {
        "step_timeout_s": 5.0,
        "log_ring_size": 100,
        "cleanup_stale_commands": cleanup_commands,
        "controller_ips": {"thor": "6.6.7.101"},
        "playbook_override": {"teleop_record": []},
    }


def test_dagger_mode_uses_network_precheck(tmp_path):
    cfg = _precheck_cfg(tmp_path)
    (tmp_path / "docs" / "script").mkdir(parents=True, exist_ok=True)
    (tmp_path / "docs" / "script" / "start_teleop_local.sh").write_text("#!/bin/true\n")
    # Unreachable controller → ping fails (dagger shares teleop network precheck).
    cfg["controller_ips"] = {"thor": "user@203.0.113.1"}
    sup = SessionSupervisor(
        repo_root=str(tmp_path),
        cfg=cfg,
        health_fn=lambda _k: False,
    )
    ok, reason = sup.start("thor", UiMode.dagger)
    assert not ok
    assert "ping" in reason or "SSH" in reason or "网络" in reason


def _fake_teleop_precheck_run(calls):
    def fake_run(argv, **kwargs):
        calls.append(list(argv))
        if argv and argv[0] == "ping":
            return subprocess.CompletedProcess(argv, 0, "", "")
        if argv and argv[0] == "ssh":
            return subprocess.CompletedProcess(argv, 0, "", "")
        if argv[:2] == ["pkill", "-f"]:
            return subprocess.CompletedProcess(argv, 0, "", "")
        raise AssertionError(f"unexpected argv: {argv}")

    return fake_run


def test_teleop_record_precheck_runs_ping_and_ssh(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(
        "factr_operator_ui.supervisor.subprocess.run",
        _fake_teleop_precheck_run(calls),
    )
    monkeypatch.setattr("factr_operator_ui.supervisor.time.sleep", lambda _s: None)

    cfg = _teleop_record_precheck_cfg(
        tmp_path,
        [["pkill", "-f", "factr_leader_driver"]],
    )
    sup = SessionSupervisor(
        repo_root=str(tmp_path),
        cfg=cfg,
        health_fn=lambda _k: False,
    )
    ok, reason = sup.start("thor", UiMode.teleop_record)
    assert ok, reason
    assert any(c and c[0] == "ping" for c in calls), calls
    assert any(c and c[0] == "ssh" for c in calls), calls


def test_teleop_record_precheck_skips_docker_rm(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(
        "factr_operator_ui.supervisor.subprocess.run",
        _fake_teleop_precheck_run(calls),
    )
    monkeypatch.setattr("factr_operator_ui.supervisor.time.sleep", lambda _s: None)

    cfg = _teleop_record_precheck_cfg(
        tmp_path,
        [
            ["pkill", "-f", "factr_leader_driver"],
            ["docker", "rm", "-f", "skye_marvin_m6"],
        ],
    )
    sup = SessionSupervisor(
        repo_root=str(tmp_path),
        cfg=cfg,
        health_fn=lambda _k: False,
    )
    ok, reason = sup.start("thor", UiMode.teleop_record)
    assert ok, reason
    assert not any(
        c[:3] == ["docker", "rm", "-f"] for c in calls if isinstance(c, list)
    )


def test_teleop_record_precheck_requires_local_script(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(
        "factr_operator_ui.supervisor.subprocess.run",
        _fake_teleop_precheck_run(calls),
    )
    monkeypatch.setattr("factr_operator_ui.supervisor.time.sleep", lambda _s: None)

    cfg = _teleop_record_precheck_cfg(tmp_path, [])
    (tmp_path / "docs" / "script" / "start_teleop_local.sh").unlink()
    sup = SessionSupervisor(
        repo_root=str(tmp_path),
        cfg=cfg,
        health_fn=lambda _k: False,
    )
    ok, reason = sup.start("thor", UiMode.teleop_record)
    assert not ok
    assert "start_teleop_local" in reason


def test_controller_ip_by_profile():
    cfg = {
        "controller_ips": {"thor": "user@6.6.7.101"},
        "precheck": {"skip_ping": True},
        "cleanup_stale_commands": [],
        "playbook_override": {"teleop_record": []},
    }
    from pathlib import Path

    sup = SessionSupervisor(
        repo_root=str(Path("/tmp")),
        cfg=cfg,
        health_fn=lambda _k: False,
        precheck_fn=lambda: (True, "ok"),
    )
    assert sup._controller_ip_for_profile("thor") == "user@6.6.7.101"
    assert SessionSupervisor(
        repo_root=str(Path("/tmp")),
        cfg={},
        health_fn=lambda _k: False,
        precheck_fn=lambda: (True, "ok"),
    )._controller_ip_for_profile("thor") == "user@6.6.7.101"


def test_retry_step_recovers_after_failed(tmp_path, monkeypatch):
    healthy = {"a": False}
    sup = _make_supervisor(tmp_path, _mock_cfg(timeout_s=3.0), healthy)
    ok, _ = sup.start("thor", UiMode.teleop_record)
    assert ok

    t = 0.0

    def fake_monotonic():
        return t

    monkeypatch.setattr("factr_operator_ui.supervisor.time.monotonic", fake_monotonic)

    sup.tick()
    t = 3.1
    sup.tick()
    assert sup.logic.state() == SessionState.FAILED

    ok, _ = sup.retry_step()
    assert ok
    assert sup.logic.state() == SessionState.STARTING
    assert sup._step_deadline is None

    healthy["a"] = True
    sup.tick()
    sup.tick()
    assert sup.logic.state() == SessionState.READY


def test_restart_remote_bringup_runs_script(tmp_path, monkeypatch):
    script = tmp_path / "docs" / "script" / "restart_remote_bringup.sh"
    script.parent.mkdir(parents=True)
    script.write_text("#!/bin/bash\necho restarted\n")
    script.chmod(0o755)

    calls = []

    def fake_run(argv, **kwargs):
        calls.append((argv, kwargs.get("env", {})))

        class R:
            returncode = 0
            stdout = "recover ok"
            stderr = ""

        return R()

    monkeypatch.setattr("factr_operator_ui.supervisor.subprocess.run", fake_run)
    sup = _make_supervisor(
        tmp_path,
        {
            **_mock_cfg(),
            "controller_ips": {"thor": "user@6.6.7.101"},
            "body_ips": {"thor": "6.6.7.191"},
        },
        {},
    )
    ok, reason = sup.restart_remote_bringup("thor")
    assert ok, reason
    assert calls
    env = calls[0][1]
    assert env["ROBOT_PROFILE"] == "thor"
    assert env["REMOTE_SSH"] == "user@6.6.7.101"
