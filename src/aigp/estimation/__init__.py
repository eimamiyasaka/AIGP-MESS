from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from aigp.perception import GateDetection
from aigp.state.vehicle_state import VehicleState

_ZERO: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class StateEstimate:
    position: tuple[float, float, float]      # NED [m]
    velocity: tuple[float, float, float]      # NED [m/s]
    attitude_rpy: tuple[float, float, float]  # roll, pitch, yaw [rad]


class Estimator(Protocol):
    def update(
        self,
        vehicle_state: VehicleState,
        detections: list[GateDetection],
    ) -> StateEstimate: ...


class PassthroughEstimator:
    """Passes raw odometry directly into StateEstimate. Zero-fill on missing data."""

    def update(
        self,
        vehicle_state: VehicleState,
        detections: list[GateDetection],
    ) -> StateEstimate:
        position = vehicle_state.odom_position or vehicle_state.position_ned or _ZERO
        velocity = vehicle_state.odom_velocity or vehicle_state.velocity_ned or _ZERO
        rpy = vehicle_state.attitude_rpy or _ZERO
        return StateEstimate(position=position, velocity=velocity, attitude_rpy=rpy)
