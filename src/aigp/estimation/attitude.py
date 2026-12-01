"""IMU-only attitude estimation: Mahony-style complementary filter (VQ2 Phase 2).

The accelerometer measures SPECIFIC FORCE, not gravity. At rest it reads the
support force (the tilted pad reads (-3.00, 0.00, -9.34), |a| = 9.81); in free
flight with only thrust it reads thrust along body -z regardless of attitude,
so during sustained acceleration there is no gravity information in it at all.
The gravity correction is therefore gated on | |a| - g | < accel_gate.

Known residual hole (unobservable, accepted for Phase 2): flying a small
sustained tilt at near-hover thrust keeps |a| inside the gate while the
direction reads "level" — kp is kept low so transient manoeuvres dominate,
and Phase 4 re-anchors attitude from gate sightings.

Yaw is gyro integration only (no magnetometer): a RELATIVE datum that drifts
and starts at zero when the filter initialises. Phase 4 corrects it from gate
sightings.

Conventions (docs/sim_findings2.md §3): the raw gyro arrives in the sim's
negated wire frame; `gyro_signs` (identity default, measured [-1,-1,-1] in
config/default.toml) maps it to true body rates at the input boundary. The
accel is already in the TRUE body frame.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from aigp.state.vehicle_state import VehicleState, quat_to_rpy

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]  # w, x, y, z


# ---- minimal quaternion math (deliberately local: tools/ must not be imported) ----


def _quat_normalize(q: Quat) -> Quat:
    n = math.sqrt(sum(c * c for c in q)) or 1.0
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def _quat_mul(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _euler_to_quat(roll: float, pitch: float, yaw: float) -> Quat:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def _down_body(q: Quat) -> Vec3:
    """World down (NED +z) expressed in the body frame: R(q)^T e_z.

    Depends on roll/pitch only — yaw drops out — which is what makes it both
    the correction axis and the yaw-invariant scoring metric."""
    w, x, y, z = q
    return (
        2.0 * (x * z - w * y),
        2.0 * (y * z + w * x),
        1.0 - 2.0 * (x * x + y * y),
    )


def _quat_from_accel(f: Vec3) -> Quat:
    """Roll/pitch from a trusted specific-force sample (f ~ -g * down_body), yaw 0.

    From f = (g sin(pitch), -g sin(roll) cos(pitch), -g cos(roll) cos(pitch)):
    the measured pad rest value (-3.00, 0, -9.34) yields pitch = -17.8 deg."""
    fx, fy, fz = f
    roll = math.atan2(-fy, -fz)
    pitch = math.atan2(fx, math.hypot(fy, fz))
    return _euler_to_quat(roll, pitch, 0.0)


# ---- filter ------------------------------------------------------------------------


@dataclass(frozen=True)
class AttitudeEstimate:
    quat: Quat            # body -> world (w, x, y, z); yaw component is RELATIVE
    rpy: Vec3             # roll, pitch absolute; yaw relative to init [rad]
    body_rates: Vec3      # true body rates: sign-mapped, bias-corrected [rad/s]
    gyro_bias: Vec3       # estimated bias of the sign-mapped gyro [rad/s]
    accel_trusted: bool   # gravity correction applied on this sample
    innovation_rad: float  # gravity-direction error at the last trusted sample
    converged: bool       # enough cumulative trusted-correction time to rely on
    t_us: int             # imu_time_us of this sample


class AttitudeFilter:
    """Consumes raw VehicleState IMU fields; every knob has a code default so an
    empty `[estimation]` section works (house style)."""

    def __init__(self, params: dict | None = None) -> None:
        p = dict(params or {})
        signs = tuple(float(s) for s in p.get("gyro_signs", (1.0, 1.0, 1.0)))
        if len(signs) != 3 or any(s not in (-1.0, 1.0) for s in signs):
            raise ValueError(f"gyro_signs must be three values of +-1, got {signs!r}")
        self._signs = signs
        self.kp = float(p.get("kp", 0.25))                    # gravity pull [1/s]
        self.ki = float(p.get("ki", 0.02))                    # bias drain [1/s^2]
        self.gravity = float(p.get("gravity", 9.81))
        self.accel_gate = float(p.get("accel_gate", 0.3))     # | |a|-g | window [m/s^2]
        self.bias_limit = float(p.get("bias_limit", 0.03))    # per-axis clamp [rad/s]
        self.bias_rate_max = float(p.get("bias_rate_max", 0.2))  # adapt only below [rad/s]
        self.max_dt = float(p.get("max_dt", 0.5))             # dropout threshold [s]
        self.converged_after_s = float(p.get("converged_after_s", 1.0))

        self._q: Quat | None = None
        self._bias = [0.0, 0.0, 0.0]
        self._prev_gyro: Vec3 | None = None   # sign-mapped, for trapezoidal integration
        self._last_t_us: int | None = None
        self._trusted_time = 0.0
        self._innovation = 0.0
        self._last: AttitudeEstimate | None = None

    @property
    def estimate(self) -> AttitudeEstimate | None:
        """Latest output; None until the first trusted accel sample initialises."""
        return self._last

    def update(self, vehicle_state: VehicleState) -> AttitudeEstimate | None:
        """Feed the latest snapshot. Re-seen samples (same imu_time_us) are ignored,
        so calling faster than the IMU arrives is safe."""
        accel, gyro = vehicle_state.imu_accel, vehicle_state.imu_gyro
        if accel is None or gyro is None:
            return self._last
        if self._last_t_us is not None and vehicle_state.imu_time_us <= self._last_t_us:
            return self._last
        return self.update_imu(accel, gyro, vehicle_state.imu_time_us)

    def update_imu(self, accel: Vec3, gyro: Vec3, t_us: int) -> AttitudeEstimate | None:
        """Core update on one raw IMU sample (gyro in the wire frame)."""
        mapped = (gyro[0] * self._signs[0], gyro[1] * self._signs[1], gyro[2] * self._signs[2])
        rates = [mapped[i] - self._bias[i] for i in range(3)]
        # Trapezoidal gyro integration: endpoint sampling of fast rate
        # transients (the sim's rate lag is ~50 ms, sampled at ~85 Hz) costs
        # ~1 deg per command step; averaging consecutive samples removes it.
        prev = self._prev_gyro or mapped
        mid = [0.5 * (prev[i] + mapped[i]) - self._bias[i] for i in range(3)]

        norm = math.sqrt(sum(a * a for a in accel))
        trusted = norm > 1e-9 and abs(norm - self.gravity) < self.accel_gate

        dt = 0.0
        dropout = False
        if self._last_t_us is not None:
            dt = (t_us - self._last_t_us) / 1e6
            if dt <= 0.0:
                return self._last
            if dt > self.max_dt:
                # Real dropout: the mid-gap motion is unknown, so integrating
                # endpoint rates across it would rotate arbitrarily far wrong.
                # Hold attitude and let the gated gravity correction re-pull.
                # (Moderate stalls BELOW max_dt integrate their full dt — a
                # clamp here would silently drop rotation, which is exactly
                # how the 60 s gate test first failed.)
                dropout = True
                dt = self.max_dt
        self._last_t_us = t_us
        self._prev_gyro = mapped

        if self._q is None:
            # Initialise roll/pitch from the first trusted sample; under
            # acceleration there is no attitude information to start from.
            if trusted:
                self._q = _quat_from_accel(accel)
                self._trusted_time += dt
            else:
                return None

        elif dt > 0.0:
            omega = [0.0, 0.0, 0.0] if dropout else mid
            if trusted:
                vm = (-accel[0] / norm, -accel[1] / norm, -accel[2] / norm)
                vp = _down_body(self._q)
                e = (
                    vm[1] * vp[2] - vm[2] * vp[1],
                    vm[2] * vp[0] - vm[0] * vp[2],
                    vm[0] * vp[1] - vm[1] * vp[0],
                )
                dot = max(-1.0, min(1.0, sum(m * p for m, p in zip(vm, vp, strict=True))))
                self._innovation = math.atan2(math.sqrt(sum(c * c for c in e)), dot)
                # Bias is a slow physical quantity: adapt it only quasi-static
                # (low rates), never while manoeuvring. An accel direction that
                # lies inside the norm gate (small tilt at near-hover thrust)
                # would otherwise pump false bias, which then corrupts the
                # attitude at integration speed for many seconds — measured as
                # the dominant error source in the 60 s gate flight.
                if math.sqrt(sum(r * r for r in rates)) < self.bias_rate_max:
                    lim = self.bias_limit
                    for i in range(3):
                        self._bias[i] = max(-lim, min(lim, self._bias[i] - self.ki * e[i] * dt))
                omega = [omega[i] + self.kp * e[i] for i in range(3)]
                self._trusted_time += dt

            w, x, y, z = self._q
            gx, gy, gz = omega
            self._q = _quat_normalize((
                w + 0.5 * dt * (-x * gx - y * gy - z * gz),
                x + 0.5 * dt * (w * gx + y * gz - z * gy),
                y + 0.5 * dt * (w * gy - x * gz + z * gx),
                z + 0.5 * dt * (w * gz + x * gy - y * gx),
            ))

        self._last = AttitudeEstimate(
            quat=self._q,
            rpy=quat_to_rpy(self._q),
            body_rates=(rates[0], rates[1], rates[2]),
            gyro_bias=(self._bias[0], self._bias[1], self._bias[2]),
            accel_trusted=trusted,
            innovation_rad=self._innovation,
            converged=self._trusted_time >= self.converged_after_s,
            t_us=t_us,
        )
        return self._last
