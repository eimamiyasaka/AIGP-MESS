"""Mission interface and an idle-with-timeout default."""

from __future__ import annotations

import time
from typing import Protocol

from aigp.estimation.base import StateEstimate


class Mission(Protocol):
    def tick(self, state: StateEstimate) -> bool:
        """Return True to keep running, False to stop."""
        ...


class IdleMission:
    """Runs for a fixed wall-clock duration then stops."""

    def __init__(self, max_seconds: float) -> None:
        self._max_seconds = float(max_seconds)
        self._t0: float | None = None

    def tick(self, state: StateEstimate) -> bool:
        if self._t0 is None:
            self._t0 = time.monotonic()
        return (time.monotonic() - self._t0) < self._max_seconds
