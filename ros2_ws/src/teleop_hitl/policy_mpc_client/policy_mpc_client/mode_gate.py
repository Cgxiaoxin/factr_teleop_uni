"""Gate policy observation requests and chunk apply on control mode (pure)."""

from __future__ import annotations


_INFER_MODES = frozenset({"AUTONOMOUS", "HANDOVER_SYNC", "HUMAN"})


class ModeGate:
    """Infer while AUTONOMOUS|HANDOVER_SYNC|HUMAN; apply trajectory only in AUTONOMOUS."""

    def __init__(self) -> None:
        self._mode = ""
        self._clear_pending = False

    def on_mode(self, mode: str) -> None:
        if self._mode == "AUTONOMOUS" and mode != "AUTONOMOUS":
            self._clear_pending = True
        self._mode = mode

    def requests_allowed(self) -> bool:
        return self._mode in _INFER_MODES

    def apply_allowed(self) -> bool:
        return self._mode == "AUTONOMOUS"

    def should_clear_buffer(self) -> bool:
        if self._clear_pending:
            self._clear_pending = False
            return True
        return False