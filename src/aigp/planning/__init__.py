from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from aigp.estimation import StateEstimate
from aigp.state.vehicle_state import VehicleState


@dataclass(frozen=True)
class Setpoint:
    position: tuple[float, float, float]  # NED [m]
    yaw: float                             # [rad]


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
