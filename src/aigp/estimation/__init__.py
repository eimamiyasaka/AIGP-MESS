from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from aigp.estimation.attitude import AttitudeEstimate, AttitudeFilter
from aigp.perception import GateDetection
from aigp.state.vehicle_state import VehicleState

__all__ = [
    "AttitudeEstimate",
    "AttitudeFilter",
    "Estimator",
    "PassthroughEstimator",
    "StateEstimate",
]

_ZERO: tuple[float, float, float] = (0.0, 0.0, 0.0)
_IDENTITY_QUAT: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)


@dataclass(frozen=True)
class StateEstimate:
    position: tuple[float, float, float]      # NED [m]
    velocity: tuple[float, float, float]      # world NED [m/s]
    attitude_rpy: tuple[float, float, float]  # roll, pitch, yaw [rad]
    attitude_quat: tuple[float, float, float, float] = _IDENTITY_QUAT  # (w, x, y, z)
    angular_velocity: tuple[float, float, float] = _ZERO  # body [rad/s]
    # Link-health flags (Phase 5's link-loss input): a source is stale when its
    # stream has not updated within the estimator's window (or never arrived).
    stale: bool = False
    stale_sources: tuple[str, ...] = ()


class Estimator(Protocol):
    def update(
        self,
        vehicle_state: VehicleState,
        detections: list[GateDetection],
    ) -> StateEstimate: ...


class PassthroughEstimator:
    """Passes raw odometry directly into StateEstimate. Zero-fill on missing data.

    Trivial no-op default only. On the VQ2 sim (`AIGP_3391`) the pose streams it
    reads no longer exist, so it yields zeros — VQ2 flight will use the Phase 2/4
    vision-inertial estimator (docs/plan2.md).
    """

    def update(
        self,
        vehicle_state: VehicleState,
        detections: list[GateDetection],
    ) -> StateEstimate:
        position = vehicle_state.odom_position or vehicle_state.position_ned or _ZERO
        velocity = vehicle_state.odom_velocity or vehicle_state.velocity_ned or _ZERO
        rpy = vehicle_state.attitude_rpy or _ZERO
        return StateEstimate(position=position, velocity=velocity, attitude_rpy=rpy)
