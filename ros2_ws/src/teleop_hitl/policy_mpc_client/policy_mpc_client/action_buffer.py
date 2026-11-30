"""Timestep-indexed action queue for policy MPC client."""

from __future__ import annotations

import numpy as np

ACTION_DIM = 16


class ActionBuffer:
    """Timestep-indexed action queue with native-LeRobot-style overlap aggregation."""

    def __init__(self, aggregate: str, ema_weight: float = 0.75) -> None:
        self.aggregate = aggregate
        self.ema_weight = ema_weight
        self._actions: dict[int, np.ndarray] = {}
        self.latest_executed = -1
        self._last_popped_timestep = -1
        self._last_popped_action: np.ndarray | None = None
        self.chunk_size = 1

    def __len__(self) -> int:
        return len(self._actions)

    def clear_pending(self) -> int:
        count = len(self._actions)
        self._actions.clear()
        return count

    def reset_phase(self, *, last_completed_timestep: int) -> int:
        """Drop queued/RTC state while preserving a monotonic sequence clock."""
        if last_completed_timestep < -1:
            raise ValueError("last completed timestep must be at least -1")
        count = self.clear_pending()
        self.latest_executed = int(last_completed_timestep)
        self._last_popped_timestep = -1
        self._last_popped_action = None
        self.chunk_size = 1
        return count

    def _combine(self, old: np.ndarray, new: np.ndarray) -> np.ndarray:
        if self.aggregate == "latest":
            return new
        if self.aggregate == "average":
            return (old + new) * 0.5
        if self.aggregate == "weighted_average":
            return old * (1.0 - self.ema_weight) + new * self.ema_weight
        if self.aggregate == "conservative":
            return old
        raise ValueError(f"unknown aggregation method {self.aggregate!r}")

    def merge(
        self,
        actions: np.ndarray,
        start_timestep: int,
        action_stride: int = 1,
    ) -> tuple[int, int]:
        actions = np.asarray(actions, dtype=np.float32)
        if actions.ndim != 2 or actions.shape[1] != ACTION_DIM:
            raise ValueError(f"action chunk must be [T,{ACTION_DIM}], got {actions.shape}")
        if action_stride <= 0:
            raise ValueError("action_stride must be positive")
        self.chunk_size = max(self.chunk_size, len(actions))
        accepted = stale = 0
        for offset in range(0, len(actions), action_stride):
            action = actions[offset]
            timestep = start_timestep + offset
            if timestep <= self.latest_executed:
                stale += 1
                continue
            old = self._actions.get(timestep)
            self._actions[timestep] = action.copy() if old is None else self._combine(old, action)
            accepted += 1
        return accepted, stale

    def pop_next(self) -> tuple[int, np.ndarray] | None:
        stale = [key for key in self._actions if key <= self.latest_executed]
        for key in stale:
            del self._actions[key]
        if not self._actions:
            return None
        timestep = min(self._actions)
        action = self._actions.pop(timestep)
        self.latest_executed = timestep
        self._last_popped_timestep = timestep
        self._last_popped_action = action.copy()
        return timestep, action

    def snapshot_rtc_prefix(
        self,
        *,
        action_horizon: int,
        max_prefix: int,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Return contiguous actions already committed at the current anchor."""
        if action_horizon <= 0:
            raise ValueError("RTC action horizon must be positive")
        if max_prefix < 0 or max_prefix > action_horizon:
            raise ValueError("RTC max prefix must be in [0, action_horizon]")
        prefix = np.zeros((action_horizon, ACTION_DIM), dtype=np.float32)
        is_pad = np.ones(action_horizon, dtype=np.bool_)
        if (
            max_prefix == 0
            or self._last_popped_action is None
            or self._last_popped_timestep != self.latest_executed
        ):
            return prefix, is_pad

        prefix[0] = self._last_popped_action
        is_pad[0] = False
        for offset in range(1, max_prefix):
            action = self._actions.get(self.latest_executed + offset)
            if action is None:
                break
            prefix[offset] = action
            is_pad[offset] = False
        return prefix, is_pad

    def snapshot_future_actions(self, horizon: int = 50) -> list[tuple[int, np.ndarray]]:
        """Contiguous targets following the popped action, with logical offsets."""
        future = []
        for offset in range(1, horizon):
            action = self._actions.get(self.latest_executed + offset)
            if action is None:
                break
            future.append((offset, action.copy()))
        return future