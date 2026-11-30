import numpy as np
from policy_mpc_client.action_buffer import ACTION_DIM, ActionBuffer


def test_merge_and_pop_in_order():
    buf = ActionBuffer(aggregate="latest")
    chunk = np.arange(3 * ACTION_DIM, dtype=np.float32).reshape(3, ACTION_DIM)
    accepted, stale = buf.merge(chunk, start_timestep=0)
    assert accepted == 3 and stale == 0
    t0, a0 = buf.pop_next()
    assert t0 == 0 and a0.shape == (ACTION_DIM,)


def test_stale_timesteps_ignored():
    buf = ActionBuffer(aggregate="latest")
    buf.merge(np.zeros((2, ACTION_DIM), np.float32), 0)
    buf.pop_next()
    accepted, stale = buf.merge(np.ones((2, ACTION_DIM), np.float32), 0)
    assert stale >= 1


def test_rtc_prefix_contiguous():
    buf = ActionBuffer(aggregate="latest")
    buf.merge(np.zeros((5, ACTION_DIM), np.float32), 0)
    buf.pop_next()
    prefix, pad = buf.snapshot_rtc_prefix(action_horizon=50, max_prefix=10)
    assert prefix.shape == (50, ACTION_DIM)
    assert pad.dtype == np.bool_
    assert pad[0] == False