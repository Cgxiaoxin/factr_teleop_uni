"""ModeGate hooks in client_loop (no ROS / ZMQ)."""

import numpy as np

from policy_mpc_client.action_buffer import ACTION_DIM, ActionBuffer
from policy_mpc_client.client_loop import (
    accept_chunk,
    apply_next,
    consume_mode_edge,
    observation_request_allowed,
)
from policy_mpc_client.mode_gate import ModeGate
from policy_mpc_client.protocol import ACTION_DIM as PROTO_ACTION_DIM


class _FakePublisher:
    def __init__(self) -> None:
        self.publish_count = 0
        self.hold_count = 0

    def set_future_actions(self, _future) -> None:
        pass

    def publish_action(self, _action, enabled_arms=None) -> None:
        self.publish_count += 1

    def hold(self, timeout=None) -> None:
        self.hold_count += 1


def test_observation_blocked_outside_autonomous():
    gate = ModeGate()
    gate.on_mode("HUMAN")
    assert not observation_request_allowed(
        gate,
        ready=True,
        request_due=True,
        pending=0,
        max_pending=2,
        history_advanced=False,
        must_go=True,
        queue_len=0,
        observation_timestep=0,
        last_sent_timestep=-1,
    )


def test_accept_chunk_dropped_when_apply_gated():
    gate = ModeGate()
    gate.on_mode("HANDOVER_SYNC")
    buf = ActionBuffer("latest")
    chunk = np.zeros((2, PROTO_ACTION_DIM), np.float32)
    accepted, stale, status = accept_chunk(gate, buf, chunk, 0, 1)
    assert status == "dropped" and accepted == 0 and len(buf) == 0


def test_apply_next_skips_when_gated():
    gate = ModeGate()
    gate.on_mode("FAULT")
    buf = ActionBuffer("latest")
    buf.merge(np.zeros((1, ACTION_DIM), np.float32), 0)
    pub = _FakePublisher()
    assert apply_next(gate, buf, pub, future_horizon=50) is None
    assert pub.publish_count == 0


def test_consume_mode_edge_hold_and_clear():
    gate = ModeGate()
    gate.on_mode("AUTONOMOUS")
    gate.on_mode("HUMAN")
    buf = ActionBuffer("latest")
    buf.merge(np.ones((3, ACTION_DIM), np.float32), 0)
    pub = _FakePublisher()
    assert consume_mode_edge(gate, buf, pub, hold_on_clear=True) is True
    assert pub.hold_count == 1
    assert consume_mode_edge(gate, buf, pub, hold_on_clear=True) is False