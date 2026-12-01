from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING, Protocol

from aigp.estimation import StateEstimate
from aigp.planning import Setpoint

if TYPE_CHECKING:
    from aigp.comms.mavlink_bridge import MAVLinkBridge

Vec3 = tuple[float, float, float]

_G_MIN_UP_FRAC = 0.05  # floor on the upward specific-force used for tilt extraction


class Controller(Protocol):
    def step(
        self,
        estimate: StateEstimate,
        setpoint: Setpoint,
        bridge: MAVLinkBridge,
    ) -> None: ...


class NoOpController:
    """Forwards position setpoints directly to the bridge. No control law."""

    def step(
        self,
        estimate: StateEstimate,
        setpoint: Setpoint,
        bridge: MAVLinkBridge,
    ) -> None:
        x, y, z = setpoint.position
        bridge.send_position_ned(x, y, z, yaw=setpoint.yaw)


def _wrap_pi(angle: float) -> float:
    """Wrap an angle to (-pi, pi]. The spawn yaw sits at ~ -pi, so every yaw error
    must go through this or the drone spins the long way around."""
    return math.atan2(math.sin(angle), math.cos(angle))


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _accel_to_tilt_thrust(
    a_des: Vec3,
    yaw: float,
    hover_thrust: float,
    gravity: float,
    tilt_max: float,
) -> tuple[float, float, float, bool]:
    """Desired world acceleration -> (roll_des, pitch_des, thrust, saturated).

    The required specific force is f = a_des - g_world (NED, z down). Its
    horizontal part, rotated into the current yaw frame, sets the tilt; its
    magnitude sets thrust around the hover constant (the sim's thrust model is
    linear through hover_thrust <-> 1 g). Tilt is norm-clamped to tilt_max and
    thrust to [0, 1]; `saturated` reports either clamp engaging so the caller
    can hold its integrator (anti-windup).
    """
    fn = a_des[0]
    fe = a_des[1]
    fu = gravity - a_des[2]  # upward specific force (positive = away from ground)
    # Demanding more than free fall would flip the tilt extraction; floor it.
    saturated = fu < gravity * _G_MIN_UP_FRAC
    fu_att = max(fu, gravity * _G_MIN_UP_FRAC)

    cy, sy = math.cos(yaw), math.sin(yaw)
    f_fwd = cy * fn + sy * fe
    f_right = -sy * fn + cy * fe

    # Small-angle-consistent inversion of thrust-along-body-(-z):
    # forward acceleration needs nose-DOWN (negative) pitch.
    pitch_des = math.atan2(-f_fwd, fu_att)
    roll_des = math.atan2(f_right, fu_att)

    tilt = math.hypot(roll_des, pitch_des)
    if tilt > tilt_max:
        scale = tilt_max / tilt
        roll_des *= scale
        pitch_des *= scale
        saturated = True

    f_mag = math.sqrt(fn * fn + fe * fe + fu * fu) if fu > 0.0 else max(fu, 0.0)
    thrust = hover_thrust * f_mag / gravity
    if thrust < 0.0 or thrust > 1.0:
        saturated = True
    thrust = _clamp(thrust, 0.0, 1.0)
    return roll_des, pitch_des, thrust, saturated


class CascadeRateController:
    """Position/velocity -> tilt+thrust -> body rates (plan v3, Phase 3).

    The only working control interface on the measured 3390 sim is
    ``bridge.send_rates`` (bit-16 rad/s body rates + normalised thrust); the sim
    tracks rate commands near-exactly but provides NO velocity damping and holds
    whatever attitude it has at zero rates (docs/sim_findings.md §3). All outer
    loops are closed here:

      outer   P    position error -> desired world velocity (magnitude-capped;
                   per-setpoint override via ``Setpoint.max_speed``). Bypassed
                   entirely when ``Setpoint.velocity`` is set (velocity mode,
                   Phase 5): the setpoint's world-velocity vector feeds the
                   middle loop directly, still magnitude-capped. The outer
                   loop is kept solely for hover/takeoff/recovery.
      middle  PI-D world velocity error -> desired acceleration -> tilt around
                   the current yaw + thrust around the hover constant
                   (conditional integration as anti-windup)
      inner   P    attitude error (vs the quaternion-derived rpy) -> body rates,
                   yaw error wrapped to +-pi (spawn sits at yaw ~ -pi)

    Velocity setpoints are measured-broken and are never emitted. If the
    estimate is stale (link loss) the command-loss behaviour is zero rates at
    hover thrust. All gains/caps come from the ``[control]`` config dict; every
    key has a default so an empty section works.
    """

    def __init__(self, config: dict | None = None) -> None:
        cfg = dict(config or {})
        # Hover/feed-forward thrust: real value only known to be < 0.30; default
        # matches the measured live/fake_sim hover so offline flight is neutral.
        self.hover_thrust = float(cfg.get("hover_thrust", 0.266))
        self.gravity = float(cfg.get("gravity", 9.81))
        self.pos_p = float(cfg.get("pos_p", 1.0))            # 1/s
        self.max_speed = float(cfg.get("max_speed", 3.0))    # m/s cruise cap
        self.vel_p = float(cfg.get("vel_p", 3.5))            # (m/s^2)/(m/s)
        self.vel_i = float(cfg.get("vel_i", 0.4))            # (m/s^2)/(m/s·s)
        self.vel_d = float(cfg.get("vel_d", 0.0))            # (m/s^2)/(m/s^2)
        self.i_limit = float(cfg.get("i_limit", 2.0))        # m/s^2 per axis
        self.tilt_max = float(cfg.get("tilt_max", 0.35))     # rad (~20 deg)
        self.att_p = float(cfg.get("att_p", 6.0))            # 1/s
        self.yaw_p = float(cfg.get("yaw_p", 3.0))            # 1/s
        self.max_rate = float(cfg.get("max_rate", 3.0))      # rad/s roll/pitch
        self.max_yaw_rate = float(cfg.get("max_yaw_rate", 1.5))  # rad/s
        # Sign map from TRUE body rates (the frame all cascade math runs in)
        # to the sim's COMMAND/gyro convention, applied only at the send
        # boundary. Session 3d (2026-07-27, fitted over both divergent-flight
        # bundles): with the estimator's quat convention corrected
        # (quat_signs [1,-1,1,-1]), the live sim's gyro/rate-command interface
        # is negated on ALL axes vs true rates (gain ~0.73) — real-sim configs
        # set [-1, -1, -1]. The default identity matches fake_sim.
        signs = cfg.get("rate_signs", (1.0, 1.0, 1.0))
        if len(signs) != 3:
            raise ValueError(f"rate_signs must have 3 entries, got {signs!r}")
        self.rate_signs = tuple(float(s) for s in signs)

        self._integral = [0.0, 0.0, 0.0]
        self._prev_vel_err: Vec3 | None = None
        self._last_t: float | None = None

    def reset(self) -> None:
        """Drop accumulated loop state (integrator, derivative memory)."""
        self._integral = [0.0, 0.0, 0.0]
        self._prev_vel_err = None
        self._last_t = None

    def step(
        self,
        estimate: StateEstimate,
        setpoint: Setpoint,
        bridge: MAVLinkBridge,
    ) -> None:
        if estimate.stale:
            # Command-loss behaviour: zero rates at hover thrust, no windup.
            self.reset()
            bridge.send_rates(0.0, 0.0, 0.0, self.hover_thrust)
            return

        now = time.monotonic()
        dt = now - self._last_t if self._last_t is not None else 0.0
        self._last_t = now
        if dt <= 0.0 or dt > 0.5:  # first step or a long stall — no memory to trust
            self._integral = [0.0, 0.0, 0.0]
            self._prev_vel_err = None
            dt = 0.0

        # Outer P: position error -> capped world-velocity reference — or, in
        # velocity mode, the setpoint's own velocity vector (still capped: the
        # cap is the safety envelope, whatever the planner asked for).
        if setpoint.velocity is not None:
            vel_des = list(setpoint.velocity)
        else:
            pos_err = [sp - est for sp, est in
                       zip(setpoint.position, estimate.position, strict=True)]
            vel_des = [self.pos_p * e for e in pos_err]
        cap = setpoint.max_speed if setpoint.max_speed is not None else self.max_speed
        speed = math.sqrt(sum(v * v for v in vel_des))
        if speed > cap > 0.0:
            vel_des = [v * cap / speed for v in vel_des]

        # Middle PI-D: velocity error -> desired world acceleration.
        vel_err = tuple(d - v for d, v in zip(vel_des, estimate.velocity, strict=True))
        a_des = [self.vel_p * e + i for e, i in zip(vel_err, self._integral, strict=True)]
        if self.vel_d > 0.0 and self._prev_vel_err is not None and dt > 0.0:
            for i in range(3):
                a_des[i] += self.vel_d * (vel_err[i] - self._prev_vel_err[i]) / dt
        self._prev_vel_err = vel_err

        roll, pitch, yaw = estimate.attitude_rpy
        roll_des, pitch_des, thrust, saturated = _accel_to_tilt_thrust(
            (a_des[0], a_des[1], a_des[2]),
            yaw, self.hover_thrust, self.gravity, self.tilt_max,
        )

        # Conditional integration: freeze while tilt/thrust saturate (anti-windup).
        if not saturated and dt > 0.0:
            for i in range(3):
                self._integral[i] = _clamp(
                    self._integral[i] + self.vel_i * vel_err[i] * dt,
                    -self.i_limit, self.i_limit,
                )

        # Inner P: attitude error -> body rates. Yaw error MUST wrap (spawn ~ -pi).
        roll_rate = _clamp(self.att_p * _wrap_pi(roll_des - roll),
                           -self.max_rate, self.max_rate)
        pitch_rate = _clamp(self.att_p * _wrap_pi(pitch_des - pitch),
                            -self.max_rate, self.max_rate)
        yaw_rate = _clamp(self.yaw_p * _wrap_pi(setpoint.yaw - yaw),
                          -self.max_yaw_rate, self.max_yaw_rate)
        sr, sp, sy = self.rate_signs
        bridge.send_rates(sr * roll_rate, sp * pitch_rate, sy * yaw_rate, thrust)
