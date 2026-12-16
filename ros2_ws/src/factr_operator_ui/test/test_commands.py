from factr_operator_ui.commands import ALLOWED_OPS, command_allowed, validate_op
from factr_operator_ui.session_state import SessionLogic, SessionState, UiMode

HOME_OPS = (
    "go_home_left_load",
    "go_home_left_unload",
    "go_home_right_load",
    "go_home_right_unload",
)


def test_allowed_ops_exact_set():
    assert ALLOWED_OPS == frozenset(
        {
            "switch_sync",
            "switch_teleop",
            "switch_stop",
            "align_start",
            "align_cancel",
            "recorder_start",
            "recorder_stop",
            "start_policy",
            "takeover",
            "enter_teleop",
            "return",
            "emergency_stop",
            "hold_current",
            "stop_motion",
            "drag_start",
            "drag_stop",
            "go_home_left_load",
            "go_home_left_unload",
            "go_home_right_load",
            "go_home_right_unload",
            "leader_left_off",
            "leader_left_on",
            "leader_right_off",
            "leader_right_on",
        }
    )


def test_unknown_op_rejected():
    assert not validate_op("joint_control")
    assert validate_op("emergency_stop")


def test_return_only_in_human():
    s = SessionLogic()
    s.begin_start("thor", UiMode.dagger)
    s.precheck_ok()
    s.mark_ready()
    ok, _ = command_allowed(
        op="return",
        session=s,
        teleop_state=None,
        hitl_mode="AUTONOMOUS",
        align_status=None,
    )
    assert not ok
    ok, _ = command_allowed(
        op="return",
        session=s,
        teleop_state=None,
        hitl_mode="HUMAN",
        align_status=None,
    )
    assert ok


def test_enter_teleop_requires_handover_synced():
    s = SessionLogic()
    s.begin_start("thor", UiMode.dagger)
    s.precheck_ok()
    s.mark_ready()
    ok, _ = command_allowed(
        op="takeover",
        session=s,
        teleop_state=None,
        hitl_mode="HUMAN",
        align_status=None,
    )
    assert not ok
    ok, _ = command_allowed(
        op="takeover",
        session=s,
        teleop_state=None,
        hitl_mode="AUTONOMOUS",
        align_status=None,
    )
    assert ok
    ok, _ = command_allowed(
        op="enter_teleop",
        session=s,
        teleop_state="SYNCED",
        hitl_mode="AUTONOMOUS",
        align_status=None,
    )
    assert not ok
    ok, _ = command_allowed(
        op="enter_teleop",
        session=s,
        teleop_state="TELEOP_SYNCING",
        hitl_mode="HANDOVER_SYNC",
        align_status=None,
    )
    assert not ok
    ok, _ = command_allowed(
        op="enter_teleop",
        session=s,
        teleop_state="SYNCED",
        hitl_mode="HANDOVER_SYNC",
        align_status=None,
    )
    assert ok


def test_return_allowed_during_handover_sync():
    s = SessionLogic()
    s.begin_start("thor", UiMode.dagger)
    s.precheck_ok()
    s.mark_ready()
    ok, _ = command_allowed(
        op="return",
        session=s,
        teleop_state="SYNCED",
        hitl_mode="HANDOVER_SYNC",
        align_status=None,
    )
    assert ok


def test_emergency_stop_allowed_even_in_idle():
    s = SessionLogic()
    ok, reason = command_allowed(
        op="emergency_stop",
        session=s,
        teleop_state=None,
        hitl_mode=None,
        align_status=None,
    )
    assert ok
    assert reason == ""
    s.begin_start("thor", UiMode.teleop_record)
    ok, reason = command_allowed(
        op="emergency_stop",
        session=s,
        teleop_state=None,
        hitl_mode=None,
        align_status=None,
    )
    assert ok
    assert reason == ""


def test_switch_teleop_requires_synced_only():
    s = SessionLogic()
    s.begin_start("thor", UiMode.teleop_record)
    s.precheck_ok()
    s.mark_ready()
    ok, reason = command_allowed(
        op="switch_teleop",
        session=s,
        teleop_state="IDLE",
        hitl_mode=None,
        align_status="IDLE",
    )
    assert not ok
    assert "SYNCED" in reason
    ok, _ = command_allowed(
        op="switch_teleop",
        session=s,
        teleop_state="SYNCED",
        hitl_mode=None,
        align_status="IDLE",
    )
    assert ok
    ok, _ = command_allowed(
        op="switch_teleop",
        session=s,
        teleop_state="IDLE",
        hitl_mode=None,
        align_status="ALIGNED",
    )
    assert not ok


def test_teleop_ops_rejected_in_dagger_mode():
    s = SessionLogic()
    s.begin_start("thor", UiMode.dagger)
    s.precheck_ok()
    s.mark_ready()
    ok, _ = command_allowed(
        op="switch_sync",
        session=s,
        teleop_state="SYNCED",
        hitl_mode="AUTONOMOUS",
        align_status=None,
    )
    assert not ok


def test_commands_rejected_before_ready():
    s = SessionLogic()
    s.begin_start("thor", UiMode.teleop_record)
    ok, _ = command_allowed(
        op="switch_sync",
        session=s,
        teleop_state="SYNCED",
        hitl_mode=None,
        align_status=None,
    )
    assert not ok
    assert s.state() == SessionState.PRECHECK


def test_recorder_start_rejected_in_degraded_recorder_stop_allowed():
    s = SessionLogic()
    s.begin_start("thor", UiMode.teleop_record)
    s.precheck_ok()
    s.mark_ready()
    s.mark_degraded()
    assert s.state() == SessionState.DEGRADED

    ok, reason = command_allowed(
        op="recorder_start",
        session=s,
        teleop_state="TELEOP",
        hitl_mode=None,
        align_status="ALIGNED",
    )
    assert not ok
    assert reason == "系统降级，禁止新开录制"

    ok, reason = command_allowed(
        op="recorder_stop",
        session=s,
        teleop_state="TELEOP",
        hitl_mode=None,
        align_status="ALIGNED",
    )
    assert ok
    assert reason == ""


def test_switch_sync_blocked_when_both_leaders_off():
    session = SessionLogic()
    session.begin_start("thor", UiMode.teleop_record)
    session.precheck_ok()
    session.mark_ready()
    allowed, reason = command_allowed(
        op="switch_sync",
        session=session,
        teleop_state="IDLE",
        hitl_mode=None,
        align_status=None,
        leader_arms={"left_enabled": False, "right_enabled": False, "locked": False},
        leader_arm_gate_enabled=True,
    )
    assert not allowed
    assert "两侧" in reason or "关闭" in reason


def test_leader_off_blocked_when_locked():
    session = SessionLogic()
    session.begin_start("thor", UiMode.teleop_record)
    session.precheck_ok()
    session.mark_ready()
    allowed, _ = command_allowed(
        op="leader_left_off",
        session=session,
        teleop_state="SYNCED",
        hitl_mode=None,
        align_status=None,
        leader_arms={"left_enabled": True, "right_enabled": True, "locked": True},
        leader_arm_gate_enabled=True,
    )
    assert not allowed


def _ready_teleop():
    s = SessionLogic()
    s.begin_start("thor", UiMode.teleop_record)
    s.precheck_ok()
    s.mark_ready()
    return s


def _arm_ok(op, teleop_state=None, phase=None, session=None):
    return command_allowed(
        op=op,
        session=session or _ready_teleop(),
        teleop_state=teleop_state,
        hitl_mode=None,
        align_status=None,
        arm_status={"phase": phase} if phase else None,
    )


def test_go_home_and_drag_allowed_before_sync():
    for state in (None, "IDLE"):
        for op in HOME_OPS:
            assert _arm_ok(op, state)[0]
        assert _arm_ok("drag_start", state)[0]
    for op in HOME_OPS:
        assert _arm_ok(op, None, "done")[0]
        assert _arm_ok(op, None, "failed")[0]
        assert _arm_ok(op, None, "drag")[0]  # auto-exits drag first


def test_arm_ops_blocked_once_teleop_started():
    for state in ("TELEOP_SYNCING", "SYNCED", "TELEOP"):
        for op in (*HOME_OPS, "drag_start", "drag_stop"):
            ok, reason = _arm_ok(op, state)
            assert not ok and "停止遥操" in reason


def test_arm_ops_blocked_while_busy():
    for phase in ("switching", "homing"):
        for op in (*HOME_OPS, "drag_start", "drag_stop"):
            assert not _arm_ok(op, None, phase)[0]


def test_drag_toggle_rules():
    assert not _arm_ok("drag_start", None, "drag")[0]
    assert _arm_ok("drag_stop", None, "drag")[0]
    assert not _arm_ok("drag_stop", None, "idle")[0]
    assert not _arm_ok("drag_stop", None, None)[0]


def test_arm_ops_rejected_in_dagger_mode():
    s = SessionLogic()
    s.begin_start("thor", UiMode.dagger)
    s.precheck_ok()
    s.mark_ready()
    assert not _arm_ok("go_home_left_load", None, session=s)[0]


def test_arm_ops_need_ready_session():
    ok, _ = _arm_ok("go_home_left_load", None, session=SessionLogic())
    assert not ok


def test_sync_blocked_during_drag_or_home():
    for phase in ("drag", "switching", "homing"):
        ok, reason = _arm_ok("switch_sync", None, phase)
        assert not ok and "拖拽" in reason
    assert _arm_ok("switch_sync", None, "done")[0]
    assert _arm_ok("switch_sync", None, "idle")[0]
