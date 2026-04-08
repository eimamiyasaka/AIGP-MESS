"""Planner interface and a hover default."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from aigp.estimation.base import StateEstimate


@dataclass(frozen=True)
class Setpoint:
    position: tuple[float, float, float]
    yaw: float


class Planner(Protocol):
    def next_setpoint(self, state: StateEstimate) -> Setpoint: ...


class HoverPlanner:
    """Always commands a fixed hover pose. Useful for smoke testing."""

    def __init__(self, x: float, y: float, z: float, yaw: float) -> None:
        self._setpoint = Setpoint(position=(x, y, z), yaw=yaw)

    def next_setpoint(self, state: StateEstimate) -> Setpoint:
        return self._setpoint
