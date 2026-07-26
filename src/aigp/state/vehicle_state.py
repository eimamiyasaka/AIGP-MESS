from __future__ import annotations

import math
import threading
from dataclasses import dataclass, field, replace

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]  # w, x, y, z


@dataclass(frozen=True)
class GateInfo:
    gate_id: int
    position_ned: Vec3   # (x, y, z) metres
    orientation_ned: Quat  # (w, x, y, z)
    width: float
    height: float


@dataclass(frozen=True)
class RaceStatus:
    sim_boot_time_ms: int = 0
    race_start_boot_time_ms: int = -1
    race_finish_time_ns: int = -1
    active_gate_index: int = 0
    last_gate_race_time: int = -1

    @property
    def is_active(self) -> bool:
        return self.race_start_boot_time_ms >= 0 and self.race_finish_time_ns < 0

    @property
    def is_finished(self) -> bool:
        return self.race_finish_time_ns >= 0


@dataclass(frozen=True)
class VehicleState:
    timestamp_us: int = 0

    # Attitude (ATTITUDE msg)
    attitude_rpy: Vec3 | None = None          # roll, pitch, yaw [rad]
    angular_velocity: Vec3 | None = None      # roll/pitch/yaw rate [rad/s]
    attitude_time_ms: int = 0

    # Position / velocity NED (LOCAL_POSITION_NED msg)
    position_ned: Vec3 | None = None          # N, E, D [m]
    velocity_ned: Vec3 | None = None          # N, E, D [m/s]
    position_time_ms: int = 0                 # sim time_boot_ms (re-zeroes on reset)
    position_time_us: int = 0                 # wall-clock receive time [us]

    # Fused odometry (ODOMETRY msg)
    odom_position: Vec3 | None = None
    odom_velocity: Vec3 | None = None
    odom_orientation: Quat | None = None
    odom_time_us: int = 0

    # Raw IMU (HIGHRES_IMU msg)
    imu_accel: Vec3 | None = None             # body frame [m/s^2]
    imu_gyro: Vec3 | None = None              # body frame [rad/s]
    imu_time_us: int = 0

    # Motor feedback (ACTUATOR_OUTPUT_STATUS msg)
    motor_rpms: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)

    # Connection state
    armed: bool = False
    last_heartbeat_us: int | None = None

    # Race / track
    race_status: RaceStatus = field(default_factory=RaceStatus)
    track_gates: tuple[GateInfo, ...] = ()


class _VehicleStateStore:
    """Mutable holder behind MAVLinkBridge.latest(). Internal to comms layer."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._state = VehicleState()

    def snapshot(self) -> VehicleState:
        with self._lock:
            return self._state

    def update_attitude(self, ts_us: int, roll: float, pitch: float, yaw: float,
                        rs: float, ps: float, ys: float, time_ms: int) -> None:
        with self._lock:
            self._state = replace(
                self._state,
                timestamp_us=ts_us,
                attitude_rpy=(roll, pitch, yaw),
                angular_velocity=(rs, ps, ys),
                attitude_time_ms=time_ms,
            )

    def update_local_position(self, ts_us: int,
                              n: float, e: float, d: float,
                              vn: float, ve: float, vd: float,
                              time_ms: int) -> None:
        with self._lock:
            self._state = replace(
                self._state,
                timestamp_us=ts_us,
                position_ned=(n, e, d),
                velocity_ned=(vn, ve, vd),
                position_time_ms=time_ms,
                position_time_us=ts_us,
            )

    def update_odometry(self, ts_us: int,
                        x: float, y: float, z: float,
                        vx: float, vy: float, vz: float,
                        q: Quat | None) -> None:
        with self._lock:
            rpy = quat_to_rpy(q) if q is not None else self._state.attitude_rpy
            self._state = replace(
                self._state,
                timestamp_us=ts_us,
                odom_position=(x, y, z),
                odom_velocity=(vx, vy, vz),
                odom_orientation=q,
                odom_time_us=ts_us,
                attitude_rpy=rpy,
            )

    def update_imu(self, ts_us: int,
                   ax: float, ay: float, az: float,
                   gx: float, gy: float, gz: float) -> None:
        with self._lock:
            self._state = replace(
                self._state,
                timestamp_us=ts_us,
                imu_accel=(ax, ay, az),
                imu_gyro=(gx, gy, gz),
                imu_time_us=ts_us,
            )

    def update_heartbeat(self, ts_us: int, armed: bool) -> None:
        with self._lock:
            self._state = replace(self._state, last_heartbeat_us=ts_us, armed=armed)

    def update_motor_rpms(self, fl: float, fr: float, bl: float, br: float) -> None:
        with self._lock:
            self._state = replace(self._state, motor_rpms=(fl, fr, bl, br))

    def update_race_status(self, status: RaceStatus) -> None:
        with self._lock:
            self._state = replace(self._state, race_status=status)

    def update_track_gates(self, gates: tuple[GateInfo, ...]) -> None:
        with self._lock:
            self._state = replace(self._state, track_gates=gates)


def quat_to_rpy(q: Quat) -> Vec3:
    """Standard aerospace (ZYX) euler extraction from a (w, x, y, z) quaternion.

    This is the attitude path for the whole stack: the ODOMETRY quaternion is the
    preferred source because the sim's ATTITUDE euler stream flickers its pitch
    sign near yaw = ±π (docs/sim_findings.md §1)."""
    w, x, y, z = q
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return (roll, pitch, yaw)
