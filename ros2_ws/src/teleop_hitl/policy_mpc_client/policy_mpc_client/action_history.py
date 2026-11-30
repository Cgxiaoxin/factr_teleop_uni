"""Fixed-horizon executed-action prefix carried in each observation."""

from __future__ import annotations

import numpy as np

from policy_mpc_client.protocol import ACTION_DIM


class ExecutedActionHistory:
    """Newest commands sit at the end of the horizon; missing steps are padded."""

    def __init__(self, horizon: int) -> None:
        if horizon <= 0:
            raise ValueError("history horizon must be positive")
        self.horizon = int(horizon)
        self._items: list[np.ndarray] = []

    def reset(self) -> None:
        self._items.clear()

    def append_policy_action(self, action: np.ndarray) -> None:
        vector = np.asarray(action, dtype=np.float32)
        if vector.shape != (ACTION_DIM,) or not np.isfinite(vector).all():
            raise ValueError(f"history action must be a finite ({ACTION_DIM},) vector")
        self._items.append(vector.copy())
        extra = len(self._items) - self.horizon
        if extra > 0:
            del self._items[:extra]

    def snapshot(self) -> tuple[np.ndarray, np.ndarray]:
        actions = np.zeros((self.horizon, ACTION_DIM), dtype=np.float32)
        is_pad = np.ones(self.horizon, dtype=np.bool_)
        count = len(self._items)
        if count:
            actions[-count:] = np.stack(self._items)
            is_pad[-count:] = False
        return actions, is_pad
