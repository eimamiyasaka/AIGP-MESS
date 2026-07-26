"""Fake MAVLink simulator — faithful mirror of the measured `AIGP_VQ1_3390`.

Standalone process that speaks MAVLink v2 over UDP and reproduces what live probing
established about the real simulator (docs/sim_findings.md, Sessions 1-2b, 2026-07-25):

  * emits the full 3390 telemetry budget at the measured rates: ATTITUDE (~115 Hz),
    LOCAL_POSITION_NED (~94 Hz), ODOMETRY with quaternion (~73 Hz, body-frame
    velocity), HIGHRES_IMU (~95 Hz), ACTUATOR_OUTPUT_STATUS (~94 Hz), HEARTBEAT,
    TIMESYNC, and race status over ENCAPSULATED_DATA (~4 Hz);
  * transmits the REAL 6-gate map (chunked track data) at race start and after every
    reset — and nothing mid-session, exactly like the real sim;
  * spawns on the pad tilted 17.8 deg with yaw ~ -pi, nose toward the course;
  * runs rigid-body dynamics: body-rate commands tracked near-exactly (yaw ~0.89
    gain), thrust along body -z, gravity, and NO velocity damping anywhere;
  * mirrors the broken velocity setpoints (runaway), the legacy type-mask scaling
    (-2.57x inverted), and the motor differential pitch-sign quirk;
  * models the race protocol: auto-arm at session start, reset (COMMAND_LONG 31000)
    with a ~3.3 s countdown, false-start DSQ, gate-plane advancement, finish.

tools/probe.py and MAVLinkBridge are validated against the real sim — if this file
disagrees with what they expect, this file is wrong.

Optionally streams a crude synthetic camera (`--camera`) so the VisionBridge path can
be smoke-tested offline (each frame sent twice, like the real ~30 Hz stream).

Usage:
    uv run python tools/fake_sim.py
    uv run python tools/fake_sim.py --udp-url udpout:127.0.0.1:14550 --quiet
    uv run python tools/fake_sim.py --camera
"""

from __future__ import annotations

import argparse
import math
import os
import signal
import socket
import struct
import sys
import threading
import time
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

# ODOMETRY (331) and ACTUATOR_OUTPUT_STATUS (375) are MAVLink-2-only messages; the
# env var must be set BEFORE pymavlink is imported or its v1 message set is built
# without them (the real sim speaks MAVLink v2 per spec).
os.environ.setdefault("MAVLINK20", "1")

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from pymavlink import mavutil  # noqa: E402

from aigp.settings import FakeSimConfig, load_config  # noqa: E402

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]  # w, x, y, z

_IMU_FIELDS_ACCEL_GYRO = 0b0000_0000_0011_1111

# ENCAPSULATED_DATA dispatch bytes the bridge keys on.
_ENCAP_RACE_STATUS_ID = 1
_ENCAP_TRACK_INFO_ID = 2
_ENCAP_DATA_LEN = 253  # MAVLink ENCAPSULATED_DATA.data fixed length
_TRACK_TID = 1         # arbitrary transfer id for the (single) track transfer

_CMD_SIM_RESET = 31000

# SET_ATTITUDE_TARGET non-standard extension bit (3390): rates are true rad/s.
_ATT_RATES_RADS_BIT = 16
_ATT_ATTITUDE_IGNORE = mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE

# SET_POSITION_TARGET_LOCAL_NED type_mask bits.
_POS_X_IGNORE = mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
_POS_VX_IGNORE = mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE

_FRAME_LOCAL_NED = mavutil.mavlink.MAV_FRAME_LOCAL_NED
_FRAME_BODY_FRD = getattr(mavutil.mavlink, "MAV_FRAME_BODY_FRD", 12)

# The REAL 6-gate map, copied verbatim from docs/sim_findings.md §1 (Session 2b,
# 2026-07-25). Course runs along -x from the pad, ~160 m, descending ~26 m; every
# gate faces along x (quat = 90 deg about z). This is the sim-side ground truth —
# the CLIENT must always read it from track data, never hardcode it.
#   (gate_id, position_ned, quat_wxyz, width, height)
GATES: tuple[tuple[int, Vec3, Quat, float, float], ...] = (
    (0, (-23.30, -0.40, -0.03), (0.707, 0.0, 0.0, 0.707), 2.72, 2.72),
    (1, (-46.89, -2.50, 5.07), (0.707, 0.0, 0.0, 0.707), 2.72, 2.72),
    (2, (-74.59, 1.20, 13.67), (0.707, 0.0, 0.0, 0.707), 2.72, 2.72),
    (3, (-111.49, -5.10, 24.57), (0.707, 0.0, 0.0, 0.707), 2.72, 2.72),
    (4, (-135.49, -0.80, 25.36), (0.707, 0.0, 0.0, 0.707), 2.72, 2.72),
    (5, (-159.19, -4.40, 25.97), (0.707, 0.0, 0.0, 0.707), 2.72, 2.72),
)

# Spawn pose (measured at rest on the pad). The sim renders the pad tilt as
# "17.8 deg nose-up", but in the standard aerospace euler/quat convention used here
# the ONE attitude that reproduces every measured value at once —
# odom_quat ~ (0, -0.155, 0, -0.988), rest IMU (-3.00, 0.00, -9.34), and the drift
# toward -x under attitude-held thrust — is pitch = -0.311 rad with yaw ~ -pi.
# (The real ATTITUDE euler stream itself flickers the pitch sign; see the quirk in
# _send_attitude.) Yaw is nudged off exactly -pi only to keep atan2 extraction on
# the measured -3.140 branch.
_SPAWN_POS: Vec3 = (0.0, 0.0, 0.02)
_SPAWN_RPY: Vec3 = (0.0, -0.311, -3.1406)
_GROUND_D = 0.02          # NED down of the ground the pad sits on (measured rest pose)
_MOTOR_IDLE = 0.05        # actuator echo at rest (measured)

# Terrain profile. Measured at the pad: the drone rests pinned at d = 0.02 and ground
# scrapes spam threat-1 collisions (sim_findings §3). But a GLOBAL plane at pad level
# would contradict the other measured fact: the real gate map descends to d ≈ 26 m
# BELOW the pad (gates 1-5, §1), and the course must be flyable through each gate's
# full aperture. The canyon profile is unmeasured; the minimal model consistent with
# both facts is a plateau at the measured pad level through gate 0 (whose centre sits
# at pad level), then piecewise-linear descent gate-to-gate with the terrain held
# _TERRAIN_CLEARANCE below each gate centre so the whole aperture (outer half-height
# 1.36 m) stays airborne.
_TERRAIN_CLEARANCE = 3.0
_TERRAIN_STATIONS: tuple[tuple[float, float], ...] = (
    (GATES[0][1][0], _GROUND_D),
    *((g[1][0], g[1][2] + _TERRAIN_CLEARANCE) for g in GATES[1:]),
)


def _terrain_d(n: float) -> float:
    """NED-down of the ground under north-coordinate n (piecewise linear)."""
    if n >= _TERRAIN_STATIONS[0][0]:
        return _GROUND_D
    for (n1, d1), (n0, d0) in zip(_TERRAIN_STATIONS, _TERRAIN_STATIONS[1:], strict=False):
        if n >= n0:  # stations run toward -x: n1 > n >= n0
            t = (n1 - n) / (n1 - n0)
            return d1 + t * (d0 - d1)
    return _TERRAIN_STATIONS[-1][1]

# Velocity-setpoint runaway (measured broken — Session 2: a 4 s "1 m/s nose-forward"
# command produced ~15 m/s horizontal AWAY from the commanded direction and ~-28 m/s
# vertical, and momentum persisted undamped afterwards). We mirror it as an
# impulse-like runaway acceleration opposite the commanded horizontal vector and
# strongly upward, rather than ignoring the command, so any code path that
# accidentally sends velocity setpoints fails loudly offline too.
_RUNAWAY_GAIN = 4.0       # m/s^2 of runaway per commanded m/s

# Motor differential response (measured): FL/FR=0.40 / BL/BR=0.30 -> pitch rate
# -3.18 rad/s, i.e. commanding the "front" pair high pitches nose-DOWN — actuator
# indices 0/1 are really the rear pair (or pitch sign is inverted). -3.18 / 0.2
# total differential = -15.9. Roll/yaw motor mixing was never measured (motors are
# fallback only) and is deliberately not modelled.
_MOTOR_PITCH_GAIN = -15.9

# False-start motion thresholds (displacement / attitude change from spawn during
# the countdown). The real DSQ trigger granularity is unknown; these just need to
# catch any commanded motion.
_FALSE_START_POS_M = 0.05
_FALSE_START_ANG_RAD = 0.10

_STATIC_PIN_SPEED = 0.2   # below this horizontal speed, ground contact pins fully
_SCRAPE_IMPULSE = 0.01    # threat-1 impulse magnitude while scraping (measured ~0.01)


# ---- small quaternion/euler helpers (w, x, y, z) --------------------------------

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


def _quat_to_euler(q: Quat) -> Vec3:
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


def _quat_normalize(q: Quat) -> Quat:
    n = math.sqrt(sum(c * c for c in q)) or 1.0
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def _rot_body_to_world(q: Quat, v: Vec3) -> Vec3:
    w, x, y, z = q
    vx, vy, vz = v
    return (
        (1 - 2 * (y * y + z * z)) * vx + 2 * (x * y - z * w) * vy + 2 * (x * z + y * w) * vz,
        2 * (x * y + z * w) * vx + (1 - 2 * (x * x + z * z)) * vy + 2 * (y * z - x * w) * vz,
        2 * (x * z - y * w) * vx + 2 * (y * z + x * w) * vy + (1 - 2 * (x * x + y * y)) * vz,
    )


def _rot_world_to_body(q: Quat, v: Vec3) -> Vec3:
    w, x, y, z = q
    return _rot_body_to_world((w, -x, -y, -z), v)


def _pad_encap(payload: bytes) -> bytes:
    """Right-pad to the fixed ENCAPSULATED_DATA length; trailing pad is ignored on unpack."""
    if len(payload) > _ENCAP_DATA_LEN:
        raise ValueError(f"encapsulated payload too long: {len(payload)} > {_ENCAP_DATA_LEN}")
    return payload + bytes(_ENCAP_DATA_LEN - len(payload))


class Dynamics:
    """Thread-safe rigid-body integrator + race state machine (measured 3390).

    All mutation happens in :meth:`step` (the physics thread) and the command
    setters (the rx thread); readers take an immutable :meth:`snapshot`.
    """

    def __init__(self, cfg: FakeSimConfig) -> None:
        self._lock = threading.Lock()
        self._cfg = cfg
        self._spawn_quat = _euler_to_quat(*_SPAWN_RPY)

        # Rigid-body state.
        self._pos: list[float] = list(_SPAWN_POS)
        self._vel: list[float] = [0.0, 0.0, 0.0]          # world NED
        self._accel: list[float] = [0.0, 0.0, 0.0]        # world NED, actual (post-clamp)
        self._quat: Quat = self._spawn_quat
        self._rates: list[float] = [0.0, 0.0, 0.0]        # body rad/s

        # Last command. mode in {"idle", "rates", "motors", "vel"}.
        self._mode = "idle"
        self._rate_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._rate_cmd_rads = True                        # bit-16 set on the command?
        self._thrust_cmd = 0.0
        self._motor_cmd: tuple[float, float, float, float] = (_MOTOR_IDLE,) * 4
        self._vel_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)

        # Race state.
        self._armed = False
        self._session_started = False
        self._race_start_ms = -1
        self._active_gate_index = 0
        self._last_gate_race_time = -1
        self._finish_ns = -1
        self._dsq = False
        self._scraping = False
        self._track_bursts = 0    # pending track-data transmissions (consumed by sender)

    # ---- command setters (called from rx thread) --------------------------

    def set_armed(self, armed: bool) -> None:
        with self._lock:
            self._armed = armed

    def set_rates(self, roll: float, pitch: float, yaw: float, thrust: float,
                  rads: bool) -> None:
        with self._lock:
            self._mode = "rates"
            self._rate_cmd = (roll, pitch, yaw)
            self._rate_cmd_rads = rads
            self._thrust_cmd = thrust

    def set_motors(self, controls: tuple[float, float, float, float]) -> None:
        with self._lock:
            self._mode = "motors"
            self._motor_cmd = controls

    def set_velocity_target(self, vn: float, ve: float, vd: float) -> None:
        with self._lock:
            self._mode = "vel"
            self._vel_cmd = (vn, ve, vd)

    def reset(self, boot_ms: int) -> None:
        """MAVLINK_CMD_SIM_RESET (measured): respawn on the pad, KEEP ARMED, restart
        the countdown; active_gate_index / last_gate_race_time do NOT rewind.
        A reset clears a false-start DSQ (it starts a new run). What happens to
        finish state on a post-finish reset is unmeasured — left untouched."""
        with self._lock:
            self._pos = list(_SPAWN_POS)
            self._vel = [0.0, 0.0, 0.0]
            self._accel = [0.0, 0.0, 0.0]
            self._quat = self._spawn_quat
            self._rates = [0.0, 0.0, 0.0]
            self._mode = "idle"
            self._thrust_cmd = 0.0
            self._motor_cmd = (_MOTOR_IDLE,) * 4
            self._session_started = True
            self._armed = True
            self._race_start_ms = boot_ms + int(self._cfg.countdown_s * 1000)
            self._dsq = False
            self._scraping = False
            self._track_bursts += 1

    def consume_track_burst(self) -> bool:
        with self._lock:
            if self._track_bursts > 0:
                self._track_bursts -= 1
                return True
            return False

    # ---- physics step (called from physics thread) ------------------------

    def step(self, dt: float, boot_ms: int) -> None:
        if dt <= 0.0:
            return
        cfg = self._cfg
        g = cfg.gravity
        with self._lock:
            # Race session lifecycle: the VQ starts a session on its own shortly
            # after boot — the drone AUTO-ARMS and the start countdown begins
            # (race_start_boot_time_ms lands ~3.3 s later). Track data goes out at
            # every (re)start, never mid-session.
            if not self._session_started and boot_ms >= cfg.race_prep_delay_s * 1000.0:
                self._session_started = True
                self._armed = True
                self._race_start_ms = boot_ms + int(cfg.countdown_s * 1000)
                self._track_bursts += 1

            # Body-rate tracking: first-order lag onto the commanded rates. Measured:
            # pitch/roll track exactly (0.500/0.500), yaw with ~0.89 gain (0.443 for
            # 0.5 commanded). With bit 16 CLEAR the legacy scaling applies: inverted
            # and ~2.57x (only yaw was A/B-measured; assumed uniform across axes).
            if self._mode == "rates":
                rr, pr, yr = self._rate_cmd
                target = [rr, pr, yr * cfg.yaw_rate_gain]
                if not self._rate_cmd_rads:
                    target = [t * cfg.legacy_rate_scale for t in target]
                thrust = self._thrust_cmd
            elif self._mode == "motors":
                c = self._motor_cmd
                diff = (c[0] + c[1]) - (c[2] + c[3])
                target = [0.0, _MOTOR_PITCH_GAIN * diff, 0.0]
                thrust = sum(c) / 4.0
            else:
                target = [0.0, 0.0, 0.0]
                thrust = 0.0

            blend = min(dt / max(cfg.rate_tau_s, 1e-4), 1.0)
            for i in range(3):
                self._rates[i] += (target[i] - self._rates[i]) * blend

            # Quaternion integration (q_dot = 0.5 * q x omega).
            w, x, y, z = self._quat
            gx, gy, gz = self._rates
            self._quat = _quat_normalize((
                w + 0.5 * dt * (-x * gx - y * gy - z * gz),
                x + 0.5 * dt * (w * gx + y * gz - z * gy),
                y + 0.5 * dt * (w * gy - x * gz + z * gx),
                z + 0.5 * dt * (w * gz + x * gy - y * gx),
            ))

            # Forces: thrust along body -z (normalised so hover_thrust hovers),
            # gravity, and NO drag/damping of any kind — momentum persists until
            # actively countered (measured).
            if self._mode == "vel":
                # Total acceleration of the runaway caricature (gravity is swamped
                # by it, and a zero-velocity command leaves momentum untouched —
                # mirroring the measured "zero command did not brake it").
                vn, ve, _ = self._vel_cmd
                a_world = [
                    -_RUNAWAY_GAIN * vn,
                    -_RUNAWAY_GAIN * ve,
                    -2.0 * _RUNAWAY_GAIN * math.hypot(vn, ve),
                ]
            else:
                t_acc = thrust / max(cfg.hover_thrust, 1e-3) * g
                a_world = list(_rot_body_to_world(self._quat, (0.0, 0.0, -t_acc)))
                a_world[2] += g

            prev_vel = list(self._vel)
            prev_n = self._pos[0]
            for i in range(3):
                self._vel[i] += a_world[i] * dt
                self._pos[i] += self._vel[i] * dt

            # Ground contact (local terrain — see _terrain_d): pins the drone until
            # thrust exceeds weight. Arriving with horizontal momentum instead
            # slides it along the ground (no friction — nothing damps velocity),
            # which the real sim reports as threat-1 collisions at command rate.
            self._scraping = False
            ground_d = _terrain_d(self._pos[0])
            if self._pos[2] >= ground_d:
                self._pos[2] = ground_d
                impact_vd = max(self._vel[2], 0.0)
                if self._vel[2] > 0.0:
                    self._vel[2] = 0.0
                if a_world[2] >= 0.0:  # net push into the ground — contact holds
                    h_speed = math.hypot(self._vel[0], self._vel[1])
                    if h_speed < _STATIC_PIN_SPEED:
                        self._vel[0] = self._vel[1] = 0.0
                    else:
                        self._scraping = True
                if impact_vd > 0.5:
                    self._scraping = True  # slammed into the ground this step

            for i in range(3):
                self._accel[i] = (self._vel[i] - prev_vel[i]) / dt

            self._update_race(prev_n, boot_ms)

    def _update_race(self, prev_n: float, boot_ms: int) -> None:
        in_countdown = (not self._session_started) or (
            self._race_start_ms >= 0 and boot_ms < self._race_start_ms
        )
        if in_countdown and not self._dsq:
            # FALSE START: any motion before race_start_boot_time_ms elapses DSQs
            # the run (observed in the sim UI, 2026-07-25). The real DSQ telemetry
            # signature is unknown (sim_findings §1 TODO) — modelled here as
            # active_gate_index frozen for the rest of the run. THIS IS A GUESS
            # pending real measurement.
            moved = (
                math.dist(self._pos, _SPAWN_POS) > _FALSE_START_POS_M
                or 2.0 * math.acos(min(1.0, abs(
                    sum(a * b for a, b in zip(self._quat, self._spawn_quat, strict=True))
                ))) > _FALSE_START_ANG_RAD
            )
            if moved:
                self._dsq = True

        if (in_countdown or self._dsq or self._finish_ns >= 0
                or self._active_gate_index >= len(GATES)):
            return
        # Gate advancement: crossing the plane through the gate centre with normal
        # along x, travelling in the course direction (-x), in index order. The real
        # advance condition is UNCONFIRMED (sim_findings §4 TODO) — plane-crossing
        # is the working assumption; no aperture/radius check is applied.
        gate_n = GATES[self._active_gate_index][1][0]
        if prev_n > gate_n >= self._pos[0]:
            self._active_gate_index += 1
            # Units of last_gate_race_time are unobserved on the wire (-1 so far);
            # ms since race start is the working assumption.
            self._last_gate_race_time = boot_ms - self._race_start_ms
            if self._active_gate_index >= len(GATES):
                self._finish_ns = boot_ms * 1_000_000

    # ---- snapshot (called from sender threads) ----------------------------

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            if self._mode == "motors":
                motors = self._motor_cmd
            else:
                # What the real sim echoes while flying on rates+thrust is
                # unmeasured; idle is what it shows at rest.
                motors = (_MOTOR_IDLE,) * 4
            return {
                "pos": tuple(self._pos),
                "vel": tuple(self._vel),
                "accel": tuple(self._accel),
                "quat": self._quat,
                "rates": tuple(self._rates),
                "motors": motors,
                "armed": self._armed,
                "race_start_ms": self._race_start_ms,
                "active_gate_index": self._active_gate_index,
                "last_gate_race_time": self._last_gate_race_time,
                "finish_ns": self._finish_ns,
                "scraping": self._scraping,
            }


class FakeSim:
    def __init__(self, udp_url: str, cfg: FakeSimConfig, quiet: bool,
                 camera: bool) -> None:
        self._cfg = cfg
        self._quiet = quiet
        self._camera_enabled = camera or cfg.camera_enabled
        self._stop = threading.Event()
        self._send_lock = threading.Lock()
        self._t0 = time.monotonic()
        self._dyn = Dynamics(cfg)
        self._att_flip = False
        self._mav = mavutil.mavlink_connection(
            udp_url,
            source_system=cfg.system_id,
            source_component=cfg.component_id,
            dialect="common",
        )
        self._threads: list[threading.Thread] = []

    def _boot_ms(self) -> int:
        return int((time.monotonic() - self._t0) * 1000)

    # ---- telemetry senders ------------------------------------------------

    def _send_heartbeat(self, snap: dict) -> None:
        base_mode = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if snap["armed"] else 0
        with self._send_lock:
            self._mav.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_GENERIC,
                base_mode,
                0,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )

    def _send_timesync(self, snap: dict) -> None:
        with self._send_lock:
            self._mav.mav.timesync_send(0, time.time_ns())

    def _send_attitude(self, snap: dict) -> None:
        roll, pitch, yaw = _quat_to_euler(snap["quat"])
        # Real-sim quirk (measured): the ATTITUDE euler pitch alternates sign
        # between samples while roll/yaw stay fixed when yaw is near +-pi — an
        # euler-extraction artifact. Reproduced so downstream code is forced onto
        # the ODOMETRY quaternion, as on the real sim.
        self._att_flip = not self._att_flip
        if abs(abs(yaw) - math.pi) < 0.05 and self._att_flip:
            pitch = -pitch
        rr, pr, yr = snap["rates"]
        with self._send_lock:
            self._mav.mav.attitude_send(self._boot_ms(), roll, pitch, yaw, rr, pr, yr)

    def _send_local_position(self, snap: dict) -> None:
        n, e, d = snap["pos"]
        vn, ve, vd = snap["vel"]
        with self._send_lock:
            self._mav.mav.local_position_ned_send(self._boot_ms(), n, e, d, vn, ve, vd)

    def _send_odometry(self, snap: dict) -> None:
        n, e, d = snap["pos"]
        # ODOMETRY velocity is BODY-frame (child frame) on the real sim, unlike
        # LOCAL_POSITION_NED's world-frame velocity (measured during the runaway).
        vb = _rot_world_to_body(snap["quat"], snap["vel"])
        rr, pr, yr = snap["rates"]
        zeros21 = [0.0] * 21
        with self._send_lock:
            self._mav.mav.odometry_send(
                int(time.time() * 1e6),
                _FRAME_LOCAL_NED,
                _FRAME_BODY_FRD,
                n, e, d,
                list(snap["quat"]),
                vb[0], vb[1], vb[2],
                rr, pr, yr,
                zeros21, zeros21,
            )

    def _send_imu(self, snap: dict) -> None:
        # Specific force: f_body = R^T (a_world - g_world). At rest on the tilted
        # pad this yields the measured (-3.00, 0.00, -9.34).
        ax, ay, az = snap["accel"]
        f_body = _rot_world_to_body(
            snap["quat"], (ax, ay, az - self._cfg.gravity)
        )
        gx, gy, gz = snap["rates"]
        with self._send_lock:
            self._mav.mav.highres_imu_send(
                int(time.time() * 1e6),
                f_body[0], f_body[1], f_body[2],
                gx, gy, gz,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                _IMU_FIELDS_ACCEL_GYRO,
                0,
            )

    def _send_actuator_status(self, snap: dict) -> None:
        actuator = list(snap["motors"]) + [0.0] * 28
        with self._send_lock:
            self._mav.mav.actuator_output_status_send(
                int(time.time() * 1e6), 0b1111, actuator
            )

    def _send_race_status(self, snap: dict) -> None:
        # <BQqqIq>: type, sim_boot_ms, race_start_boot_ms, race_finish_ns,
        #           active_gate, last_gate.
        payload = struct.pack(
            "<BQqqIq",
            _ENCAP_RACE_STATUS_ID,
            self._boot_ms(),
            snap["race_start_ms"],
            snap["finish_ns"],
            snap["active_gate_index"],
            snap["last_gate_race_time"],
        )
        with self._send_lock:
            self._mav.mav.encapsulated_data_send(0, _pad_encap(payload))

    def _send_collision(self, snap: dict) -> None:
        with self._send_lock:
            self._mav.mav.collision_send(
                0,      # src
                1002,   # environment (1001 would be a gate)
                0,      # action
                1,      # threat_level 1: ground scrape (measured)
                0.0, 0.0,
                _SCRAPE_IMPULSE,
            )

    def _send_track_info(self) -> None:
        # Handshake (bridge reads .width as transfer id, .packets as chunk count),
        # then one chunk carrying the REAL gate map — 3390 sends genuine poses.
        gates = b"".join(
            struct.pack("<Hfffffffff", gid, *pos, *quat, w, h)
            for gid, pos, quat, w, h in GATES
        )
        track = struct.pack("<H", len(GATES)) + gates
        chunk = struct.pack("<BH", _ENCAP_TRACK_INFO_ID, _TRACK_TID) + track
        with self._send_lock:
            self._mav.mav.data_transmission_handshake_send(0, 0, _TRACK_TID, 0, 1, 0, 0)
            self._mav.mav.encapsulated_data_send(0, _pad_encap(chunk))
        if not self._quiet:
            print(f"[fake_sim] track data sent ({len(GATES)} gates)")

    # ---- synthetic camera (opt-in) ----------------------------------------

    def _camera_loop(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        dest = (self._cfg.camera_host, self._cfg.camera_port)
        w, h = self._cfg.camera_width, self._cfg.camera_height
        period = 1.0 / max(self._cfg.camera_hz, 1.0)
        frame_id = 0
        max_payload = 60000
        next_t = time.monotonic()
        while not self._stop.is_set():
            frame = self._render_frame(w, h)
            ok, buf = cv2.imencode(".jpg", frame)
            if ok:
                data = buf.tobytes()
                total = max(1, (len(data) + max_payload - 1) // max_payload)
                sim_time_ns = time.time_ns()
                # The real 3390 stream transmits every frame TWICE (~30 Hz unique,
                # ~60 Hz total) — reproduce it so de-dup logic is exercised offline.
                for _ in range(2):
                    for i in range(total):
                        payload = data[i * max_payload:(i + 1) * max_payload]
                        header = struct.pack(
                            "<IHHIIQ", frame_id, i, total, len(data), len(payload),
                            sim_time_ns,
                        )
                        try:
                            sock.sendto(header + payload, dest)
                        except OSError:
                            break
                frame_id += 1
            next_t += period
            self._stop.wait(max(0.0, next_t - time.monotonic()))
        sock.close()

    def _render_frame(self, w: int, h: int) -> np.ndarray:
        """A crude gate stand-in: red square frame on a dark background that grows
        as the drone approaches the active gate along -x. Not photorealistic — a
        placeholder so the vision path has bytes to decode offline."""
        frame = np.full((h, w, 3), 40, dtype=np.uint8)
        snap = self._dyn.snapshot()
        idx = snap["active_gate_index"]
        if idx < len(GATES):
            dist = max(0.5, snap["pos"][0] - GATES[idx][1][0])
            half = int(min(w, h) * 0.5 * (4.0 / dist))
            half = max(8, min(half, min(w, h) // 2 - 4))
            cx, cy = w // 2, h // 2
            cv2.rectangle(frame, (cx - half, cy - half), (cx + half, cy + half),
                          (80, 60, 230), 6)
        return frame

    # ---- receive / command handling ---------------------------------------

    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                msg = self._mav.recv_match(blocking=True, timeout=0.2)
            except Exception as e:
                print(f"[fake_sim] recv error: {e}", file=sys.stderr)
                continue
            if msg is None:
                continue
            self._handle_command(msg)

    def _handle_command(self, msg: Any) -> None:
        mtype = msg.get_type()
        if mtype == "COMMAND_LONG":
            if msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                # The VQ auto-arms, but an explicit arm command is accepted too
                # (the probe sends one for compatibility).
                self._dyn.set_armed(msg.param1 > 0.5)
                if not self._quiet:
                    print(f"[fake_sim] {'ARM' if msg.param1 > 0.5 else 'DISARM'}")
            elif msg.command == _CMD_SIM_RESET:
                # Reset restarts the sim boot clock (measured: race_start_boot_time_ms
                # 37845 -> 3298 across a reset, i.e. sim time re-zeroes).
                self._t0 = time.monotonic()
                self._dyn.reset(self._boot_ms())
                if not self._quiet:
                    print("[fake_sim] SIM RESET")
        elif mtype == "SET_ATTITUDE_TARGET":
            if msg.type_mask & _ATT_ATTITUDE_IGNORE:
                self._dyn.set_rates(
                    float(msg.body_roll_rate),
                    float(msg.body_pitch_rate),
                    float(msg.body_yaw_rate),
                    float(msg.thrust),
                    rads=bool(msg.type_mask & _ATT_RATES_RADS_BIT),
                )
            # else: attitude-quaternion setpoints — real-sim behaviour unmeasured;
            # ignored here.
        elif mtype == "SET_POSITION_TARGET_LOCAL_NED":
            mask = msg.type_mask
            if (mask & _POS_X_IGNORE) and not (mask & _POS_VX_IGNORE):
                self._dyn.set_velocity_target(msg.vx, msg.vy, msg.vz)
            # else: position setpoints — real-sim behaviour unknown (probe output was
            # drowned by collision spam); ignored as the conservative mirror.
        elif mtype == "SET_ACTUATOR_CONTROL_TARGET":
            controls = tuple(float(c) for c in list(msg.controls)[:4])
            if len(controls) == 4:
                self._dyn.set_motors(controls)  # type: ignore[arg-type]

    # ---- loops / lifecycle ------------------------------------------------

    def _physics_loop(self) -> None:
        period = 1.0 / max(self._cfg.physics_hz, 1.0)
        last = time.monotonic()
        next_t = last
        while not self._stop.is_set():
            now = time.monotonic()
            self._dyn.step(now - last, self._boot_ms())
            last = now
            next_t += period
            self._stop.wait(max(0.0, next_t - time.monotonic()))

    def _telemetry_loop(self) -> None:
        """Single sender thread multiplexing all paced streams at their measured
        rates (a per-stream thread each would drown in Windows timer granularity)."""
        cfg = self._cfg
        now = time.monotonic()
        streams = [
            # [period, next_due, sender]
            [1.0 / max(cfg.attitude_hz, 0.1), now, self._send_attitude],
            [1.0 / max(cfg.local_position_hz, 0.1), now, self._send_local_position],
            [1.0 / max(cfg.imu_hz, 0.1), now, self._send_imu],
            [1.0 / max(cfg.actuator_status_hz, 0.1), now, self._send_actuator_status],
            [1.0 / max(cfg.odometry_hz, 0.1), now, self._send_odometry],
            [1.0 / max(cfg.heartbeat_hz, 0.1), now, self._send_heartbeat],
            [1.0 / max(cfg.timesync_hz, 0.1), now, self._send_timesync],
            [1.0 / max(cfg.race_status_hz, 0.1), now, self._send_race_status],
        ]
        collision_period = 1.0 / max(cfg.collision_hz, 0.1)
        last_collision = 0.0
        while not self._stop.is_set():
            now = time.monotonic()
            snap = self._dyn.snapshot()
            for stream in streams:
                if now >= stream[1]:
                    try:
                        stream[2](snap)
                    except Exception as e:
                        print(f"[fake_sim] send error in {stream[2].__name__}: {e}",
                              file=sys.stderr)
                    stream[1] += stream[0]
                    if now - stream[1] > 0.5:  # fell far behind — resync, don't burst
                        stream[1] = now + stream[0]
            if self._dyn.consume_track_burst():
                try:
                    self._send_track_info()
                except Exception as e:
                    print(f"[fake_sim] track send error: {e}", file=sys.stderr)
            # Ground-scrape spam: the real sim emits threat-1 COLLISIONs at command
            # rate while scraping (the bridge rate-limits its *log*, not the wire).
            if snap["scraping"] and now - last_collision >= collision_period:
                last_collision = now
                try:
                    self._send_collision(snap)
                except Exception as e:
                    print(f"[fake_sim] collision send error: {e}", file=sys.stderr)
            time.sleep(0.001)

    def start(self) -> None:
        self._spawn(self._physics_loop, "fakesim-physics")
        self._spawn(self._telemetry_loop, "fakesim-tx")
        self._spawn(self._rx_loop, "fakesim-rx")
        if self._camera_enabled:
            self._spawn(self._camera_loop, "fakesim-cam")
        if not self._quiet:
            print(f"[fake_sim] streaming on {self._mav.address}"
                  f"{' + synthetic camera' if self._camera_enabled else ''}")
            print("[fake_sim] Ctrl+C to stop")

    def _spawn(self, target, name: str) -> None:
        t = threading.Thread(target=target, name=name, daemon=True)
        t.start()
        self._threads.append(t)

    def stop(self) -> None:
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)
        try:
            self._mav.close()
        except Exception:
            pass


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Fake MAVLink simulator (measured AIGP_VQ1_3390 mirror)")
    parser.add_argument("--config", type=Path, default=Path("config/default.toml"))
    parser.add_argument("--udp-url", type=str, default=None)
    parser.add_argument("--quiet", action="store_true")
    parser.add_argument("--camera", action="store_true",
                        help="stream a crude synthetic camera on the configured port")
    args = parser.parse_args()

    cfg = load_config(args.config).fake_sim
    url = args.udp_url or cfg.udp_url

    sim = FakeSim(url, cfg, args.quiet, args.camera)
    sim.start()

    def _shutdown(_signum, _frame) -> None:
        if not args.quiet:
            print("\n[fake_sim] shutting down")
        sim.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, _shutdown)
    try:
        signal.signal(signal.SIGTERM, _shutdown)
    except (AttributeError, ValueError):
        pass

    while True:
        time.sleep(1.0)


if __name__ == "__main__":
    raise SystemExit(main())
