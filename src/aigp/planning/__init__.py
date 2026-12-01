from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from aigp.estimation import StateEstimate
from aigp.state.vehicle_state import VehicleState

Vec3 = tuple[float, float, float]


@dataclass(frozen=True)
class Setpoint:
    position: tuple[float, float, float]  # NED [m]
    yaw: float                             # [rad]
    # Per-leg speed cap [m/s]; None uses the controller's cruise cap. Lets the
    # Phase 4 planner slow individual legs (e.g. through gate planes).
    max_speed: float | None = None
    # Velocity mode (Phase 5): a world-NED velocity reference [m/s]. When set,
    # the controller bypasses its outer position loop entirely — position error
    # against the drifting local datum is meaningless at speed, so the planner
    # commands velocity directly (position is kept as the aim point for
    # logging/diagnostics only). Magnitude is still capped by max_speed.
    velocity: tuple[float, float, float] | None = None


class Planner(Protocol):
    def next_setpoint(
        self,
        estimate: StateEstimate,
        vehicle_state: VehicleState,
    ) -> Setpoint: ...


class HoverPlanner:
    """Commands a fixed hover position. Used as the no-op default."""

    def __init__(self, x: float, y: float, z: float, yaw: float = 0.0) -> None:
        self._setpoint = Setpoint(position=(x, y, z), yaw=yaw)

    def next_setpoint(
        self,
        estimate: StateEstimate,
        vehicle_state: VehicleState,
    ) -> Setpoint:
        return self._setpoint


# Imported last: gate_relative.py needs Setpoint from this module (same
# partially-initialised-package pattern as aigp.estimation / vio).
from aigp.planning.gate_relative import GateRelativePlanner  # noqa: E402

__all__ = ["GateRelativePlanner", "HoverPlanner", "Planner", "Setpoint"]
