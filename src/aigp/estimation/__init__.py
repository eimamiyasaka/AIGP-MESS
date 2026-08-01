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
    "VisualInertialEstimator",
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
    # Vision gaps NEVER set stale (the controller zero-rates on it, which would
    # drop control mid-gate) — vision health is fix_age_s / position_sigma_m.
    stale: bool = False
    stale_sources: tuple[str, ...] = ()
    # Vision-fix health (Phase 4): age of the last accepted gate fix (None =
    # never fixed) and the estimator's drift uncertainty. At speed a 1 s
    # vision gap is metres of uncertainty — the Phase 5 planner slows on it.
    fix_age_s: float | None = None
    position_sigma_m: float = 0.0
    # Raw-detector activity (§13.16): age of the last tick on which ANY
    # detection arrived — associated, clustered, or rejected alike (None =
    # never). Distinguishes "camera sees nothing" from "sightings seen but
    # rejected", which fix_age_s cannot; the mission's blind-search exit
    # consumes it. Non-vision estimators leave it None.
    detection_age_s: float | None = None
    # The anchored gate (local frame), when one is held: the Phase 5 planner's
    # target. gate_index is the active_gate_index the anchor serves.
    gate_index: int | None = None
    gate_position: tuple[float, float, float] | None = None
    gate_normal: tuple[float, float, float] | None = None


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


# Imported last: vio.py needs StateEstimate from this module (same
# partially-initialised-package pattern as aigp.perception / gate_detector).
from aigp.estimation.vio import VisualInertialEstimator  # noqa: E402
