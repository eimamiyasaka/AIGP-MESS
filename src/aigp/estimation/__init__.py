from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Protocol

from aigp.perception import GateDetection
from aigp.state.vehicle_state import VehicleState, quat_to_rpy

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

    Trivial no-op default only — VQ flight uses :class:`PoseTelemetryEstimator`.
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


class PoseTelemetryEstimator:
    """Estimator over the live 3390 pose telemetry (plan v3, Phase 2).

    Sources, per docs/sim_findings.md:
      - position and WORLD velocity from ``LOCAL_POSITION_NED`` (the ODOMETRY
        velocity is body-frame and must not be used as world velocity);
      - attitude from the ``ODOMETRY`` quaternion (the ATTITUDE euler stream
        flickers its pitch sign near yaw = ±π and is never trusted);
      - angular rate from the ``HIGHRES_IMU`` gyro.

    Each source is flagged stale when its stream has not updated within
    ``stale_after_s`` (or never arrived); the mission layer treats sustained
    staleness as link loss. Stale sources hold their last value (zero-fill if
    they never arrived) — this estimator never extrapolates.

    Convention maps (Session 3d, 2026-07-27, fitted over the two divergent
    real-flight bundles): the LIVE sim exports a left-handed-engine attitude —
    its ODOMETRY quaternion needs the x and z vector components negated
    (``quat_signs = [1, -1, 1, -1]``, thrust-direction agreement 0.974 over
    676 samples) and its gyro is negated on ALL axes relative to true body
    rates (``gyro_signs = [-1, -1, -1]``). Defaults are identity, matching
    fake_sim; real-sim configs set both in ``[estimation]``.
    """

    def __init__(self, stale_after_s: float = 0.5,
                 quat_signs=(1.0, 1.0, 1.0, 1.0),
                 gyro_signs=(1.0, 1.0, 1.0)) -> None:
        self._stale_after_us = int(stale_after_s * 1e6)
        if len(quat_signs) != 4 or len(gyro_signs) != 3:
            raise ValueError(
                f"quat_signs needs 4 entries and gyro_signs 3, got "
                f"{quat_signs!r} / {gyro_signs!r}")
        self._quat_signs = tuple(float(s) for s in quat_signs)
        self._gyro_signs = tuple(float(s) for s in gyro_signs)

    def update(
        self,
        vehicle_state: VehicleState,
        detections: list[GateDetection],
    ) -> StateEstimate:
        now_us = int(time.time() * 1e6)
        checks = (
            ("local_position", vehicle_state.position_ned, vehicle_state.position_time_us),
            ("odometry", vehicle_state.odom_orientation, vehicle_state.odom_time_us),
            ("imu", vehicle_state.imu_gyro, vehicle_state.imu_time_us),
        )
        stale_sources = tuple(
            name for name, value, ts_us in checks
            if value is None or now_us - ts_us > self._stale_after_us
        )
        raw_quat = vehicle_state.odom_orientation or _IDENTITY_QUAT
        quat = tuple(s * c for s, c in zip(self._quat_signs, raw_quat, strict=True))
        raw_gyro = vehicle_state.imu_gyro or _ZERO
        gyro = tuple(s * c for s, c in zip(self._gyro_signs, raw_gyro, strict=True))
        return StateEstimate(
            position=vehicle_state.position_ned or _ZERO,
            velocity=vehicle_state.velocity_ned or _ZERO,
            attitude_rpy=quat_to_rpy(quat),
            attitude_quat=quat,
            angular_velocity=gyro,
            stale=bool(stale_sources),
            stale_sources=stale_sources,
        )
