"""Sync-start gate: WBC ready + continuous follower freshness before switch_sync."""

from hitl_dagger.sync_start_gate import SyncStartDecision, SyncStartGate


def _feed(gate: SyncStartGate, t0: float, duration_s: float, dt: float = 0.01) -> None:
    t = t0
    end = t0 + duration_s
    while t <= end + 1e-9:
        gate.note_feedback(t)
        t += dt


def test_waits_until_wbc_ready_even_if_feedback_fresh():
    gate = SyncStartGate(fresh_hold_s=0.2, max_wait_s=4.0, sample_stale_s=0.05)
    gate.arm(0.0)
    _feed(gate, 0.0, 0.3)
    assert gate.evaluate(0.3, wbc_ready=False) is SyncStartDecision.WAIT
    assert gate.evaluate(0.3, wbc_ready=True) is SyncStartDecision.READY


def test_requires_continuous_fresh_hold():
    gate = SyncStartGate(fresh_hold_s=0.4, max_wait_s=4.0, sample_stale_s=0.05)
    gate.arm(0.0)
    _feed(gate, 0.0, 0.2)
    assert gate.evaluate(0.2, wbc_ready=True) is SyncStartDecision.WAIT
    _feed(gate, 0.2, 0.25)
    assert gate.evaluate(0.45, wbc_ready=True) is SyncStartDecision.READY


def test_gap_resets_fresh_streak():
    gate = SyncStartGate(fresh_hold_s=0.3, max_wait_s=4.0, sample_stale_s=0.05)
    gate.arm(0.0)
    _feed(gate, 0.0, 0.25)
    # 0.2s gap > sample_stale_s → streak resets
    _feed(gate, 0.45, 0.2)
    assert gate.evaluate(0.65, wbc_ready=True) is SyncStartDecision.WAIT
    _feed(gate, 0.65, 0.15)
    assert gate.evaluate(0.80, wbc_ready=True) is SyncStartDecision.READY


def test_timeout_fail_closed():
    gate = SyncStartGate(fresh_hold_s=0.4, max_wait_s=1.0, sample_stale_s=0.05)
    gate.arm(0.0)
    assert gate.evaluate(1.0, wbc_ready=False) is SyncStartDecision.TIMEOUT
    assert gate.pending is False
    # After timeout, stays idle until re-armed
    assert gate.evaluate(1.5, wbc_ready=True) is SyncStartDecision.WAIT


def test_mark_fired_clears_pending():
    gate = SyncStartGate(fresh_hold_s=0.1, max_wait_s=4.0, sample_stale_s=0.05)
    gate.arm(0.0)
    _feed(gate, 0.0, 0.15)
    assert gate.evaluate(0.15, wbc_ready=True) is SyncStartDecision.READY
    gate.mark_fired()
    assert gate.pending is False
    assert gate.evaluate(0.2, wbc_ready=True) is SyncStartDecision.WAIT


def test_reset_clears_arm():
    gate = SyncStartGate()
    gate.arm(1.0)
    assert gate.pending is True
    gate.reset()
    assert gate.pending is False
