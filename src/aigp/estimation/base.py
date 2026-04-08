"""Estimator interface and a passthrough default."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from aigp.comms.telemetry import TelemetrySnapshot
from aigp.perception.base import GateDetection


@dataclass(frozen=True)
class StateEstimate:
    position: tuple[float, float, float]
    velocity: tuple[float, float, float]
    yaw: float


_ZERO_VEC = (0.0, 0.0, 0.0)


class Estimator(Protocol):
    def update(
        self,
        telemetry: TelemetrySnapshot,
        detections: list[GateDetection],
    ) -> StateEstimate: ...


class PassthroughEstimator:
    """Mirrors raw telemetry into a StateEstimate. Zero-fill on missing data."""

    def update(
        self,
        telemetry: TelemetrySnapshot,
        detections: list[GateDetection],
    ) -> StateEstimate:
        position = telemetry.position_local or _ZERO_VEC
        velocity = telemetry.velocity_local or _ZERO_VEC
        yaw = telemetry.attitude_rpy[2] if telemetry.attitude_rpy is not None else 0.0
        return StateEstimate(position=position, velocity=velocity, yaw=yaw)
