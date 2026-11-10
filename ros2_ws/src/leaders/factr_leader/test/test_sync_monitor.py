"""Operator feedback uses ROS only; these tests never access robot hardware."""

import json
import os
import signal
from pathlib import Path
import subprocess
import time
from types import SimpleNamespace

import pytest

from factr_leader import sync_monitor as module


ARGS = ["topic", "pub", "--once", "/mode/switch_sync", "std_msgs/msg/String",
        "{data: switch_sync}"]


def feedback(side, outcome, stamp=101.0, text="progress"):
    return SimpleNamespace(data=json.dumps({
        "side": side, "outcome": outcome, "stamp_s": stamp, "text": text,
    }))


def test_dual_feedback_waits_for_both_sides_and_ignores_old_attempts():
    output = []
    state = module.SyncFeedback(["left", "right"], 100.0,
                                output=lambda text, **kw: output.append(text))
    state.receive(feedback("right", "synced", stamp=99.0, text="old success"))
    state.receive(feedback("left", "synced"))
    assert not state.done
    state.receive(feedback("right", "active"))
    assert not state.done
    state.receive(feedback("right", "failed", text="J7 error; settle_timeout"))
    assert state.done and not state.succeeded
    assert output == ["progress", "progress", "J7 error; settle_timeout"]


def test_single_side_success_and_stop():
    state = module.SyncFeedback(["right"], 100.0, output=lambda *a, **kw: None)
    state.receive(feedback("left", "failed"))
    assert not state.done
    state.receive(feedback("right", "synced"))
    assert state.done and state.succeeded
    state.receive(feedback("right", "stopped"))
    assert state.done and not state.succeeded


def test_entrypoint_uses_selected_sides_and_forwards_other_payloads(monkeypatch):
    monkeypatch.setenv("SIDE", "right")
    monkeypatch.setattr(module.shutil, "which", lambda name: "/opt/ros/humble/bin/ros2")
    calls = []
    monkeypatch.setattr(module, "monitor", lambda cmd, sides: calls.append((cmd, sides)) or 0)
    assert module.main(ARGS) == 0
    assert calls == [(["/opt/ros/humble/bin/ros2", *ARGS], ["right"])]
    forwarded = []
    monkeypatch.setattr(module.subprocess, "call", lambda cmd: forwarded.append(cmd) or 7)
    args = [*ARGS[:-1], "{data: other}"]
    assert module.main(args) == 7
    assert forwarded == [["/opt/ros/humble/bin/ros2", *args]]


@pytest.mark.parametrize("side", ["", "both", "LEFT"])
def test_invalid_side_does_not_publish(monkeypatch, capsys, side):
    monkeypatch.setenv("SIDE", side)
    monkeypatch.setattr(module.subprocess, "Popen", lambda *a, **kw: pytest.fail("published"))
    assert module.main(ARGS) == 1
    assert "未发送同步指令" in capsys.readouterr().err


def test_shell_forwards_unrelated_commands(tmp_path):
    executable = tmp_path / "ros2"
    executable.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\nexit 7\n')
    executable.chmod(0o755)
    script = Path(__file__).resolve().parents[1] / "env-hooks/sync_monitor.bash"
    result = subprocess.run(
        ["bash", "-c", 'source "$1"; ros2 topic list', "forward-test", str(script)],
        env={**os.environ, "PATH": f"{tmp_path}:{os.environ['PATH']}"},
        capture_output=True, text=True,
    )
    assert result.returncode == 7
    assert result.stdout == "topic\nlist\n"


def test_missing_feedback_does_not_publish(monkeypatch, tmp_path, capsys):
    pytest.importorskip("rclpy")
    monkeypatch.setenv("ROS_DOMAIN_ID", "197")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    monkeypatch.setattr(module.subprocess, "Popen", lambda *a, **kw: pytest.fail("published"))
    assert module.monitor(["ros2", *ARGS], ["left", "right"], connect_timeout=0.2) == 1
    assert "未发送同步指令" in capsys.readouterr().err


@pytest.mark.parametrize("side,outcome", [("left", "synced"), ("right", "synced"),
                                         ("dual", "synced"), ("dual", "failed"),
                                         ("dual", "stopped"), ("dual", "interrupt")])
def test_real_cli_receives_feedback_in_operator_process(monkeypatch, tmp_path, side, outcome):
    rclpy = pytest.importorskip("rclpy")
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import String

    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    monkeypatch.setenv("ROS_DOMAIN_ID", "197")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("SIDE", side)
    sides = ["left", "right"] if side == "dual" else [side]
    context = Context()
    context.init(args=[], domain_id=197)
    node = Node("fake_sync_feedback", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs = {side: node.create_publisher(String, f"/leader_arm/{side}/sync_progress", qos)
            for side in sides}
    received = []
    stops = []

    def on_sync(msg):
        received.append(msg.data)
        for side, pub in pubs.items():
            # Even an immediate reply must be visible in terminal B.
            pub.publish(String(data=feedback(side, "active" if outcome == "interrupt" else outcome, stamp=time.time(),
                                            text=f"[{side}] {outcome}").data))

    node.create_subscription(String, "/mode/switch_sync", on_sync, 10)
    node.create_subscription(String, "/mode/switch_stop", lambda msg: stops.append(msg.data), 10)
    # Retained feedback from an earlier attempt must never complete this one.
    for side, pub in pubs.items():
        pub.publish(String(data=feedback(side, "synced", stamp=1.0, text="old attempt").data))
    from ament_index_python.packages import get_package_share_directory
    script = Path(get_package_share_directory("factr_leader")) / "package.bash"
    operator = subprocess.Popen(["bash", "-c", 'source "$1"; declare -F ros2 >/dev/null || exit 99; ros2 "${@:2}"',
                                 "sync-test", str(script), *ARGS],
                                start_new_session=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        deadline = time.monotonic() + 12
        interrupted = False
        while operator.poll() is None and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if outcome == "interrupt" and received and not interrupted:
                # Signal the foreground group, as terminal Ctrl+C would.
                os.killpg(operator.pid, signal.SIGINT)
                interrupted = True
        assert operator.poll() is not None, "operator monitor did not finish"
        output = operator.communicate()[0]
        expected = 130 if outcome == "interrupt" else (0 if outcome == "synced" else 1)
        assert operator.returncode == expected, output
        assert received == ["switch_sync"]
        if outcome == "interrupt":
            assert "已退出同步显示" in output
        else:
            for selected in sides:
                assert f"[{selected}] {outcome}" in output
        assert stops == []
        assert "old attempt" not in output
    finally:
        if operator.poll() is None:
            operator.terminate()
            operator.wait(timeout=5)
        executor.shutdown()
        node.destroy_node()
        context.try_shutdown()
