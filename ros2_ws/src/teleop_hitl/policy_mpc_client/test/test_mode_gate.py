from policy_mpc_client.mode_gate import ModeGate


def test_mode_gate_pauses_apply_outside_autonomous():
    g = ModeGate()
    g.on_mode("AUTONOMOUS")
    assert g.requests_allowed() and g.apply_allowed()
    g.on_mode("HUMAN")
    assert g.requests_allowed() and not g.apply_allowed()
    assert g.should_clear_buffer() is True
    assert g.should_clear_buffer() is False  # edge only once


def test_mode_gate_infer_during_handover_sync():
    g = ModeGate()
    g.on_mode("HANDOVER_SYNC")
    assert g.requests_allowed() and not g.apply_allowed()


def test_mode_gate_blocks_infer_outside_hitl_modes():
    g = ModeGate()
    for mode in ("", "IDLE", "FAULT", "TELEOP"):
        g.on_mode(mode)
        assert not g.requests_allowed() and not g.apply_allowed()


def test_mode_gate_starts_gated():
    g = ModeGate()
    assert not g.requests_allowed() and not g.apply_allowed()
    assert not g.should_clear_buffer()


def test_reenter_autonomous_clears_edge_once():
    g = ModeGate()
    g.on_mode("AUTONOMOUS")
    g.on_mode("HUMAN")
    assert g.should_clear_buffer() is True
    g.on_mode("AUTONOMOUS")
    assert g.requests_allowed() and g.apply_allowed()
    g.on_mode("HUMAN")
    assert g.should_clear_buffer() is True