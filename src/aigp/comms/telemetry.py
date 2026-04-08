"""Thread-safe telemetry snapshot used by the comms layer."""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass, replace

Vec3 = tuple[float, float, float]


@dataclass(frozen=True)
class TelemetrySnapshot:
    """Latest-known telemetry, all optional until first packet arrives."""

    timestamp_us: int = 0
    attitude_rpy: Vec3 | None = None  # roll, pitch, yaw [rad]
    angular_velocity: Vec3 | None = None  # roll/pitch/yaw rate [rad/s]
    position_local: Vec3 | None = None  # NED [m]
    velocity_local: Vec3 | None = None  # NED [m/s]
    imu_accel: Vec3 | None = None  # body [m/s^2]
    imu_gyro: Vec3 | None = None  # body [rad/s]
    last_heartbeat_us: int | None = None


class _TelemetryStore:
    """Mutable holder behind ``Link.latest()``. Lock-protected."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._snap = TelemetrySnapshot()

    def snapshot(self) -> TelemetrySnapshot:
        with self._lock:
            return self._snap

    def update_attitude(self, ts_us: int, roll: float, pitch: float, yaw: float,
                        rs: float, ps: float, ys: float) -> None:
        with self._lock:
            self._snap = replace(
                self._snap,
                timestamp_us=ts_us,
                attitude_rpy=(roll, pitch, yaw),
                angular_velocity=(rs, ps, ys),
            )

    def update_imu(self, ts_us: int, ax: float, ay: float, az: float,
                   gx: float, gy: float, gz: float) -> None:
        with self._lock:
            self._snap = replace(
                self._snap,
                timestamp_us=ts_us,
                imu_accel=(ax, ay, az),
                imu_gyro=(gx, gy, gz),
            )

    def update_odometry(self, ts_us: int, x: float, y: float, z: float,
                        vx: float, vy: float, vz: float,
                        q: tuple[float, float, float, float] | None) -> None:
        with self._lock:
            new_attitude = self._snap.attitude_rpy
            if q is not None:
                new_attitude = _quat_to_rpy(q)
            self._snap = replace(
                self._snap,
                timestamp_us=ts_us,
                position_local=(x, y, z),
                velocity_local=(vx, vy, vz),
                attitude_rpy=new_attitude,
            )

    def update_heartbeat(self, ts_us: int) -> None:
        with self._lock:
            self._snap = replace(self._snap, last_heartbeat_us=ts_us)


def _quat_to_rpy(q: tuple[float, float, float, float]) -> Vec3:
    """Convert MAVLink (w, x, y, z) quaternion to roll/pitch/yaw."""
    w, x, y, z = q
    # Standard ZYX intrinsic conversion.
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (roll, pitch, yaw)
