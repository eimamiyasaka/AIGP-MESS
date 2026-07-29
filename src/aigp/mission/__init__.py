from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Protocol

from aigp.estimation import StateEstimate
from aigp.state.vehicle_state import GateInfo, VehicleState


@dataclass(frozen=True)
class MissionStatus:
    is_active: bool
    active_gate_index: int
    target_gate: GateInfo | None
    elapsed_s: float


class Mission(Protocol):
    def tick(self, estimate: StateEstimate, vehicle_state: VehicleState) -> bool:
        """Return True to keep running, False to stop."""
        ...

    def status(self) -> MissionStatus: ...


class RaceMission:
    """Runs until the race finishes or max_seconds elapses."""

    def __init__(self, max_seconds: float) -> None:
        self._max_seconds = float(max_seconds)
        self._t0: float | None = None
        self._last_status = MissionStatus(
            is_active=False, active_gate_index=0, target_gate=None, elapsed_s=0.0
        )

    def tick(self, estimate: StateEstimate, vehicle_state: VehicleState) -> bool:
        if self._t0 is None:
            self._t0 = time.monotonic()

        rs = vehicle_state.race_status
        gates = vehicle_state.track_gates
        idx = rs.active_gate_index
        target = gates[idx] if gates and idx < len(gates) else None
        elapsed = time.monotonic() - self._t0

        self._last_status = MissionStatus(
            is_active=rs.is_active,
            active_gate_index=idx,
            target_gate=target,
            elapsed_s=elapsed,
        )

        if rs.is_finished:
            return False
        return elapsed < self._max_seconds

    def status(self) -> MissionStatus:
        return self._last_status


# Imported last: vq2.py needs MissionStatus from this module (same
# partially-initialised-package pattern as aigp.estimation / aigp.perception).
from aigp.mission.vq2 import MissionGatedPlanner, VQ2Mission  # noqa: E402

__all__ = [
    "Mission",
    "MissionGatedPlanner",
    "MissionStatus",
    "RaceMission",
    "VQ2Mission",
]
