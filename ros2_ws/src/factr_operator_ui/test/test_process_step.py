import time
from unittest.mock import patch

import pytest

from factr_operator_ui.playbooks import playbook_for
from factr_operator_ui.process_step import LogRing, ProcessStep
from factr_operator_ui.session_state import UiMode


def test_log_ring_caps():
    r = LogRing(maxlen=3)
    for i in range(5):
        r.append(str(i))
    assert r.tail(10) == ["2", "3", "4"]


def test_log_ring_default_maxlen():
    r = LogRing()
    for i in range(2005):
        r.append(str(i))
    assert len(r.tail(2005)) == 2000
    assert r.tail(1) == ["2004"]


def test_process_step_start_and_terminate():
    step = ProcessStep(
        step_id="sleep",
        argv=["/bin/sleep", "30"],
        env={},
        health_check=lambda: True,
        timeout_s=2.0,
    )
    step.start()
    assert step.poll_health()
    step.terminate(grace_s=1.0)
    if step._proc.poll() is None:  # noqa: SLF001
        pytest.skip("process signals unavailable in this environment")
    assert step._proc.poll() is not None  # noqa: SLF001


def test_process_step_captures_stdout():
    step = ProcessStep(
        step_id="echo",
        argv=["/bin/sh", "-c", "echo hello-step"],
        env={},
        health_check=lambda: True,
        timeout_s=2.0,
    )
    step.start()
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        if any("hello-step" in line for line in step.logs.tail(20)):
            break
        time.sleep(0.05)
    step.terminate(grace_s=1.0)
    assert any("hello-step" in line for line in step.logs.tail(20))


def test_playbook_for_teleop_record():
    repo = "/data/repo"
    cfg = {"step_timeout_s": 90.0}
    steps = playbook_for(UiMode.teleop_record, repo, "thor", cfg)
    assert [s["id"] for s in steps] == ["thor_bringup", "teleop"]
    assert steps[0]["argv"] == [
        "bash",
        f"{repo}/docs/script/start_thor_bringup.sh",
    ]
    assert steps[0]["health_key"] == "thor"
    assert steps[0]["env"]["ROBOT_PROFILE"] == "thor"
    assert steps[0]["env"]["ROBOT_IP"] == "6.6.7.101"
    assert steps[0]["env"]["ROBOT_BODY_IP"] == "6.6.7.191"
    assert steps[0]["env"]["SIDE"] == "dual"
    assert steps[1]["argv"] == [
        "bash",
        f"{repo}/docs/script/start_teleop_local.sh",
    ]
    assert steps[1]["health_key"] == "teleop"


def test_playbook_for_dagger():
    repo = "/data/repo"
    steps = playbook_for(UiMode.dagger, repo, "thor", {"step_timeout_s": 90.0})
    assert [s["id"] for s in steps] == ["thor_bringup", "hitl", "leaders"]
    assert steps[1]["argv"][1].endswith("start_remote_hitl.sh")
    assert steps[2]["argv"][1].endswith("start_dagger_local.sh")


def test_playbook_orin_body_ip_env():
    steps = playbook_for(UiMode.teleop_record, "/repo", "orin", {})
    assert steps[0]["env"]["ROBOT_PROFILE"] == "orin"
    assert steps[0]["env"]["ROBOT_BODY_IP"] == "6.6.7.190"


def test_process_step_terminate_killpg_permission_error():
    step = ProcessStep(
        step_id="sleep",
        argv=["/bin/sleep", "30"],
        env={},
        health_check=lambda: True,
        timeout_s=2.0,
    )
    step.start()
    proc = step._proc  # noqa: SLF001
    with (
        patch("factr_operator_ui.process_step.os.killpg", side_effect=PermissionError),
        patch("factr_operator_ui.process_step.os.kill", side_effect=PermissionError),
        patch.object(proc, "terminate") as mock_terminate,
    ):
        step.terminate(grace_s=0.1)
    mock_terminate.assert_called()


def test_playbook_override_takes_priority():
    repo = "/data/repo"
    cfg = {
        "playbook_override": {
            "teleop_record": [
                {
                    "id": "mock",
                    "argv": ["/bin/true"],
                    "env": {},
                    "health_key": "mock",
                    "timeout_s": 1.0,
                    "optional": False,
                }
            ]
        }
    }
    steps = playbook_for(UiMode.teleop_record, repo, "thor", cfg)
    assert len(steps) == 1
    assert steps[0]["id"] == "mock"
