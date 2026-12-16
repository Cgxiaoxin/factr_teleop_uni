# SPDX-License-Identifier: Apache-2.0
"""Drag / go_home behaviour of the bridge (no real WBC; services are stubbed)."""

from __future__ import annotations

import time
import types

import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from std_srvs.srv import SetBool, Trigger

from robot_msgs.msg import JointCommand

from wbc_robot_bridge.bridge_node import WbcRobotBridge
from wbc_robot_bridge.home_motion import ConvergenceMonitor
from wbc_robot_bridge.naming import LEFT_WBC_JOINTS, RIGHT_WBC_JOINTS


@pytest.fixture
def bridge(tmp_path):
    rclpy.init()
    node = WbcRobotBridge()
    node._mode_ready = True
    node._switch_cli = types.SimpleNamespace(service_is_ready=lambda: True)
    node._hold_cli = types.SimpleNamespace(
        service_is_ready=lambda: True, call_async=lambda req: None
    )
    node._switch_calls = []

    def fake_switch(mode, timeout_s=8.0):
        node._switch_calls.append(mode)
        return True, ""

    node._switch_blocking = fake_switch  # type: ignore[method-assign]
    node._velocity_limits = lambda: {  # type: ignore[method-assign]
        "left": (3.14159,) * 7,
        "right": (3.14159,) * 7,
    }
    node._home_monitor = ConvergenceMonitor(0.025, 0.0)
    pose = tmp_path / "home.yaml"
    pose.write_text(
        "home_poses_deg:\n"
        "  left_load:\n    left: [0,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,0]\n"
        "  left_unload:\n    left: [0,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,0]\n"
        "  right_load:\n    left: [0,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,0]\n"
        "  right_unload:\n    left: [0,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,0]\n"
    )
    node.set_parameters([Parameter("home_pose_file", value=str(pose))])
    node._pose_file = pose
    yield node
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def _feed(node, left=0.0, right=0.0):
    msg = JointState(header=Header(stamp=node.get_clock().now().to_msg()))
    msg.name = list(LEFT_WBC_JOINTS) + list(RIGHT_WBC_JOINTS)
    msg.position = [left] + [0.0] * 6 + [right] + [0.0] * 6
    node._on_joint_states(msg)


def _wait(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def _go_home(node, preset="left_load"):
    return node._handle_go_home(Trigger.Request(), Trigger.Response(), preset)


def _drag(node, enter):
    return node._handle_drag(SetBool.Request(data=enter), SetBool.Response())


def test_drag_enter_exit_blocks_streaming(bridge):
    _feed(bridge)
    resp = _drag(bridge, True)
    assert resp.success
    assert _wait(lambda: bridge._arm_phase == "drag")
    assert bridge._switch_calls == ["drag"]

    stamp = bridge.get_clock().now().to_msg()
    bridge._on_leader_command("left", JointState(header=Header(stamp=stamp), position=[0.1] * 7))
    bridge._on_absolute_command("left", JointState(header=Header(stamp=stamp), position=[0.1] * 7))
    assert bridge._pending == {}

    assert not _drag(bridge, True).success  # already in drag
    assert _drag(bridge, False).success
    assert _wait(lambda: bridge._arm_phase == "idle")
    assert bridge._switch_calls == ["drag", "impedance"]


def test_drag_exit_rejected_when_not_dragging(bridge):
    _feed(bridge)
    resp = _drag(bridge, False)
    assert not resp.success


def test_drag_failure_reports_failed(bridge):
    _feed(bridge)
    bridge._switch_blocking = lambda mode, timeout_s=8.0: (False, "boom")  # type: ignore[method-assign]
    assert _drag(bridge, True).success
    assert _wait(lambda: bridge._arm_phase == "failed")
    assert "boom" in bridge._arm_message


def test_drag_rejected_while_teleop_streaming(bridge):
    _feed(bridge)
    stamp = bridge.get_clock().now().to_msg()
    bridge._on_leader_command("left", JointState(header=Header(stamp=stamp), position=[0.0] * 7))
    resp = _drag(bridge, True)
    assert not resp.success and "遥操" in resp.message


def test_go_home_ramps_and_finishes(bridge):
    sent: list[JointCommand] = []
    bridge._joint_cmd_pub.publish = sent.append  # type: ignore[method-assign]
    _feed(bridge, left=0.3, right=-0.2)
    resp = _go_home(bridge)
    assert resp.success, resp.message
    assert _wait(lambda: bridge._arm_phase == "homing")
    assert bridge._gripper_target == {"left": 1.0, "right": 1.0}

    bridge._tick()
    first = sent[-1]
    # Starts from measured position, never jumps to the goal.
    assert first.position[first.name.index("Joint1_L")] == pytest.approx(0.3, abs=0.02)
    assert first.position[first.name.index("Joint1_R")] == pytest.approx(-0.2, abs=0.02)

    # Jump time past the planned duration with feedback on the goal.
    bridge._home_t0 -= 100.0
    _feed(bridge, left=0.01, right=-0.01)  # within 0.025 rad tolerance
    bridge._tick()
    assert bridge._arm_phase == "done"
    assert bridge._homed is True
    assert bridge._sessions["left"].last_command is None


def test_go_home_never_exceeds_speed_limit(bridge):
    sent: list[JointCommand] = []
    bridge._joint_cmd_pub.publish = sent.append  # type: ignore[method-assign]
    _feed(bridge, left=1.0)
    assert _go_home(bridge).success
    assert _wait(lambda: bridge._arm_phase == "homing")
    plan = bridge._home_plan
    assert plan is not None
    peak_allowed = 3.14159 * 0.08
    dt = 0.008
    prev = plan.sample(0.0)["left"][0]
    t = dt
    while t < plan.duration:
        cur = plan.sample(t)["left"][0]
        assert abs(cur - prev) / dt <= peak_allowed * 1.01
        prev, t = cur, t + dt


def test_go_home_from_drag_exits_drag_first(bridge):
    _feed(bridge, left=0.2)
    assert _drag(bridge, True).success
    assert _wait(lambda: bridge._arm_phase == "drag")
    assert _go_home(bridge).success
    assert _wait(lambda: bridge._arm_phase == "homing")
    assert bridge._switch_calls == ["drag", "impedance"]


def test_go_home_times_out_and_holds(bridge):
    held = []
    bridge._hold_cli = types.SimpleNamespace(
        service_is_ready=lambda: True, call_async=lambda req: held.append(req)
    )
    _feed(bridge, left=0.5)
    assert _go_home(bridge).success
    assert _wait(lambda: bridge._arm_phase == "homing")
    bridge._home_t0 -= 1000.0
    _feed(bridge, left=0.5)  # arm never moved
    bridge._tick()
    assert bridge._arm_phase == "failed"
    assert "超时" in bridge._arm_message
    assert held


def test_hold_cancels_homing(bridge):
    _feed(bridge, left=0.5)
    assert _go_home(bridge).success
    assert _wait(lambda: bridge._arm_phase == "homing")
    bridge._handle_hold(Trigger.Request(), Trigger.Response())
    assert bridge._arm_phase == "idle"
    assert bridge._home_plan is None
    bridge._tick()
    assert bridge._pending == {}


def test_go_home_rejects_out_of_limit_pose(bridge):
    _feed(bridge)
    bridge._pose_file.write_text(
        "home_poses_deg:\n  left_load:\n    left: [400,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,0]\n"
    )
    resp = _go_home(bridge)
    assert not resp.success and "限位" in resp.message
    assert bridge._arm_phase == "idle"


def test_go_home_rejects_stale_feedback(bridge):
    resp = _go_home(bridge)
    assert not resp.success and "反馈" in resp.message
    _feed(bridge)
    bridge._feedback_mono["left"] -= 5.0
    assert not _go_home(bridge).success


def test_go_home_rejects_bad_config(bridge):
    _feed(bridge)
    bridge._pose_file.write_text("home_poses_deg:\n  left_load:\n    left: [0,0]\n")
    resp = _go_home(bridge)
    assert not resp.success and "配置" in resp.message


def test_status_payload_published(bridge):
    seen = []
    bridge._arm_status_pub.publish = seen.append  # type: ignore[method-assign]
    _feed(bridge)
    assert _drag(bridge, True).success
    assert _wait(lambda: bridge._arm_phase == "drag")
    import json

    phases = [json.loads(m.data)["phase"] for m in seen]
    assert phases[-2:] == ["switching", "drag"] or phases[-1] == "drag"


def test_go_home_presets_use_their_own_pose(bridge):
    bridge._pose_file.write_text(
        "home_poses_deg:\n"
        "  left_unload:\n    left: [10,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,0]\n"
        "  right_unload:\n    left: [-20,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,0]\n"
    )
    _feed(bridge)
    assert _go_home(bridge, "right_unload").success
    assert _wait(lambda: bridge._arm_phase == "homing")
    assert bridge._home_plan.goal["left"][0] == pytest.approx(-20 * 3.14159265 / 180, abs=1e-4)
    assert bridge._status_payload()["home_preset"] == "right_unload"
    assert "右侧 · 下料 Home" in bridge._arm_message


def test_go_home_missing_preset_rejected(bridge):
    _feed(bridge)
    bridge._pose_file.write_text(
        "home_poses_deg:\n  left_load:\n    left: [0,0,0,0,0,0,0]\n    right: [0,0,0,0,0,0,0]\n"
    )
    resp = _go_home(bridge, "right_unload")
    assert not resp.success and "配置" in resp.message
