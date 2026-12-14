"""ModeGate hooks in client_loop (no ROS / ZMQ)."""

import numpy as np

from policy_mpc_client.action_buffer import ACTION_DIM, ActionBuffer
from policy_mpc_client.client_loop import (
    accept_chunk,
    apply_next,
    consume_mode_edge,
    intention_from_policy_chunk,
    observation_request_allowed,
    publish_policy_intention_from_chunk,
)
from policy_mpc_client.mode_gate import ModeGate
from policy_mpc_client.protocol import ACTION_DIM as PROTO_ACTION_DIM


class _FakePublisher:
    def __init__(self) -> None:
        self.publish_count = 0
        self.hold_count = 0
        self.intentions: list[tuple[list[str], list[float]]] = []

    def set_future_actions(self, _future) -> None:
        pass

    def publish_action(self, _action, enabled_arms=None) -> None:
        self.publish_count += 1

    def publish_policy_intention(self, names, positions) -> None:
        self.intentions.append((list(names), [float(p) for p in positions]))

    def hold(self, timeout=None) -> None:
        self.hold_count += 1


def test_observation_allowed_in_human_when_inferring():
    gate = ModeGate()
    gate.on_mode("HUMAN")
    assert observation_request_allowed(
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


def test_observation_blocked_outside_infer_modes():
    gate = ModeGate()
    gate.on_mode("FAULT")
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


def test_publish_intention_when_chunk_infer_only():
    gate = ModeGate()
    gate.on_mode("HUMAN")
    buf = ActionBuffer("latest")
    chunk = np.zeros((1, PROTO_ACTION_DIM), np.float32)
    chunk[0, 0] = np.deg2rad(90.0)
    pub = _FakePublisher()
    publish_policy_intention_from_chunk(pub, chunk)
    accepted, _stale, status = accept_chunk(gate, buf, chunk, 0, 1)
    assert status == "dropped" and accepted == 0
    assert len(pub.intentions) == 1
    names, positions = pub.intentions[0]
    assert names[0] == "Joint1_L"
    assert np.isclose(positions[0], np.deg2rad(90.0))


def test_intention_uses_robot_units_from_policy_chunk():
    chunk = np.zeros((1, PROTO_ACTION_DIM), np.float32)
    chunk[0, 7] = np.deg2rad(45.0)
    names, positions = intention_from_policy_chunk(chunk)
    assert "Joint1_R" in names
    assert np.isclose(positions[names.index("Joint1_R")], np.deg2rad(45.0))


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