from hitl_dagger.control_mode import ControlArbiterLogic, ControlModeState


def test_starts_idle():
    logic = ControlArbiterLogic()
    assert logic.mode() == ControlModeState.IDLE
    assert logic.active_source() == "idle"
    assert logic.teleop_requested() is False
    assert logic.should_publish_policy_abs() is False


def test_start_policy_then_takeover():
    logic = ControlArbiterLogic()
    assert logic.request_start_policy() is True
    assert logic.mode() == ControlModeState.AUTONOMOUS
    assert logic.should_publish_policy_abs() is True
    assert logic.request_takeover() is True
    assert logic.mode() == ControlModeState.HANDOVER_SYNC
    assert logic.active_source() == "hold"
    assert logic.teleop_requested() is False
    assert logic.should_publish_policy_abs() is False
    assert logic.sync_completed() is False
    assert logic.mode() == ControlModeState.HANDOVER_SYNC


def test_takeover_requires_autonomous():
    logic = ControlArbiterLogic()
    assert logic.request_takeover() is False
    logic.request_start_policy()
    assert logic.request_takeover() is True


def test_policy_abs_only_in_autonomous():
    logic = ControlArbiterLogic()
    assert logic.should_publish_policy_abs() is False
    logic.request_start_policy()
    assert logic.should_publish_policy_abs() is True
    logic.request_takeover()
    assert logic.should_publish_policy_abs() is False
    logic.request_enter_teleop()
    logic.sync_completed()
    assert logic.mode() == ControlModeState.HUMAN
    assert logic.should_publish_policy_abs() is False
    logic.request_stop()
    assert logic.mode() == ControlModeState.IDLE
    assert logic.should_publish_policy_abs() is False


def test_enter_teleop_then_sync_completed_reaches_human():
    logic = ControlArbiterLogic()
    logic.request_start_policy()
    logic.request_takeover()
    assert logic.request_enter_teleop() is True
    assert logic.teleop_requested() is True
    assert logic.sync_completed() is True
    assert logic.mode() == ControlModeState.HUMAN
    assert logic.active_source() == "teleop"
    assert logic.teleop_requested() is False


def test_enter_teleop_only_from_handover():
    logic = ControlArbiterLogic()
    assert logic.request_enter_teleop() is False
    logic.request_start_policy()
    logic.request_takeover()
    assert logic.request_enter_teleop() is True
    assert logic.request_enter_teleop() is False


def test_return_to_autonomous():
    logic = ControlArbiterLogic()
    assert logic.request_return() is False
    logic.request_start_policy()
    logic.request_takeover()
    logic.request_enter_teleop()
    logic.sync_completed()
    assert logic.request_return() is True
    assert logic.mode() == ControlModeState.AUTONOMOUS


def test_return_aborts_handover_sync():
    logic = ControlArbiterLogic()
    logic.request_start_policy()
    logic.request_takeover()
    assert logic.request_return() is True
    assert logic.mode() == ControlModeState.AUTONOMOUS
    assert logic.teleop_requested() is False


def test_takeover_ignored_when_not_autonomous():
    logic = ControlArbiterLogic()
    logic.request_start_policy()
    logic.request_takeover()
    assert logic.request_takeover() is False


def test_stop_from_any_state_goes_idle():
    logic = ControlArbiterLogic()
    assert logic.request_stop() is True
    assert logic.mode() == ControlModeState.IDLE

    logic.request_start_policy()
    logic.request_takeover()
    assert logic.request_stop() is True
    assert logic.mode() == ControlModeState.IDLE
    assert logic.teleop_requested() is False

    logic.request_start_policy()
    logic.request_takeover()
    logic.request_enter_teleop()
    logic.sync_completed()
    assert logic.mode() == ControlModeState.HUMAN
    assert logic.request_stop() is True
    assert logic.mode() == ControlModeState.IDLE
    assert logic.request_stop() is True


def test_sync_fault_then_stop_recovers_to_idle():
    logic = ControlArbiterLogic()
    logic.request_start_policy()
    logic.request_takeover()
    assert logic.report_sync_fault("right J1 out of bounds") is True
    assert logic.mode() == ControlModeState.FAULT
    assert logic.fault_reason() == "right J1 out of bounds"
    assert logic.active_source() == "fault"
    assert logic.request_takeover() is False
    assert logic.request_stop() is True
    assert logic.mode() == ControlModeState.IDLE
    assert logic.fault_reason() is None


def test_return_clears_fault_to_autonomous():
    logic = ControlArbiterLogic()
    logic.request_start_policy()
    logic.request_takeover()
    logic.report_sync_fault("both arms rejected")
    assert logic.request_return() is True
    assert logic.mode() == ControlModeState.AUTONOMOUS
