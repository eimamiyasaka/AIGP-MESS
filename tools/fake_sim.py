"""Fake MAVLink simulator — faithful mirror of the measured `AIGP_3391` (VQ2).

Standalone process that speaks MAVLink v2 over UDP and reproduces what live probing
established about the real VQ2 simulator (docs/sim_findings2.md, 2026-07-27):

  * emits ONLY the surviving 3391 telemetry budget at the measured rates:
    HIGHRES_IMU (~85 Hz), ACTUATOR_OUTPUT_STATUS (~93.5 Hz), HEARTBEAT (~10 Hz),
    TIMESYNC (~9 Hz), race status over ENCAPSULATED_DATA (~4 Hz), COLLISION events.
    ATTITUDE / LOCAL_POSITION_NED / ODOMETRY are gone, and track data is NEVER
    transmitted (not nulled — absent);
  * mirrors the left-handed export conventions (camera-confirmed on 3391): the
    bit-16 rad/s rate-command interface and the exported gyro are both negated on
    all axes relative to true motion, so command->gyro agreement stays positive
    with gains roll 1.0 / pitch 1.0 / yaw ~0.886 and the legacy type-mask reads
    back -2.572x — while the *rendered* camera view rotates opposite the command,
    exactly like the live sim;
  * hover thrust 0.266 (measured), thrust along body -z, NO velocity damping,
    tilted 17.8-deg spawn at yaw ~ -pi, flat indoor floor with threat-1 scrape
    spam, broken velocity setpoints (runaway), false-start DSQ, gate-plane
    advancement with `last_gate_race_time` in NANOSECONDS since race start;
  * renders a geometrically exact synthetic camera (`--camera`): the VQ2-style
    course (glowing red square gates over a blue ribbon on a dark floor grid) is
    projected through the spec intrinsics (fx=fy=320, cx=320, cy=180) with the
    20-deg-up camera tilt, proper near-plane clipping, aperture holes, and
    painter-order occlusion. Every frame is transmitted twice (~30 Hz unique),
    like the real stream;
  * streams GROUND TRUTH (pose/velocity/attitude per state tick and per rendered
    frame, plus the course geometry) as JSON over a separate UDP port
    (`truth_port`). This side channel exists ONLY so offline tests can score
    estimators/detectors numerically — flight code must never read it.

tools/probe.py and MAVLinkBridge are validated against the real sim — if this file
disagrees with what they expect, this file is wrong.

Usage:
    uv run python tools/fake_sim.py
    uv run python tools/fake_sim.py --udp-url udpout:127.0.0.1:14550 --quiet
    uv run python tools/fake_sim.py --camera
"""

from __future__ import annotations

import argparse
import json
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

# ACTUATOR_OUTPUT_STATUS (375) is a MAVLink-2-only message; the env var must be
# set BEFORE pymavlink is imported or its v1 message set is built without it.
os.environ.setdefault("MAVLINK20", "1")

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from pymavlink import mavutil  # noqa: E402

from aigp.settings import FakeSimConfig, load_config  # noqa: E402

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]  # w, x, y, z

_IMU_FIELDS_ACCEL_GYRO = 0b0000_0000_0011_1111

_ENCAP_RACE_STATUS_ID = 1
_ENCAP_DATA_LEN = 253  # MAVLink ENCAPSULATED_DATA.data fixed length

_CMD_SIM_RESET = 31000

# SET_ATTITUDE_TARGET non-standard extension bit (measured on 3390 AND 3391):
# rates are true rad/s when set.
_ATT_RATES_RADS_BIT = 16
_ATT_ATTITUDE_IGNORE = mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE

_POS_X_IGNORE = mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
_POS_VX_IGNORE = mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE

# ---- course (sim-side ground truth) ---------------------------------------------
# 3391 transmits NO track data, so this course exists only inside the sim (race
# logic + renderer) and on the truth side channel. The real VQ2 course shape is
# unmeasured; this one exists to exercise what VQ1's straight line could not:
# real turns (including >90 deg cumulative heading change), so look-ahead,
# gate-relative guidance, and yaw-drift handling are testable offline.
# Flat indoor floor (hangar), gate centres 1.6-2.4 m above it.
GATE_OUTER_M = 2.72   # outer square edge (VQ1 track data read 2.72; assumed for VQ2)
GATE_INNER_M = 1.50   # inner aperture edge (VQ1 spec)

_COURSE_CENTRES: tuple[Vec3, ...] = (
    (-20.0, 0.0, -1.6),
    (-45.0, -4.0, -2.2),
    (-64.0, -16.0, -1.6),
    (-76.0, -36.0, -2.4),
    (-66.0, -55.0, -1.8),
    (-44.0, -62.0, -2.2),
    (-22.0, -57.0, -1.6),
    (-8.0, -42.0, -2.0),
)

# The "hard" course mirrors the measured live gate-3->4 stall (sim_findings2
# §12/§13): a ~7.8 m short leg into a ~110 deg turn followed by a ~30 m leg,
# so the post-turn gate is outside the look-through cone during the whole
# approach AND subtends only ~16 px from the turn — next-gate acquisition is
# possible only via the floor ribbon. Opt in with --course hard.
_HARD_COURSE_CENTRES: tuple[Vec3, ...] = (
    (-20.0, 0.0, -1.6),
    (-40.0, -6.0, -2.0),
    (-52.0, -14.0, -1.8),
    (-58.0, -19.0, -1.8),
    (-32.1, -34.1, -2.0),
    (-18.0, -44.0, -1.8),
)

_COURSES: dict[str, tuple[Vec3, ...]] = {
    "default": _COURSE_CENTRES,
    "hard": _HARD_COURSE_CENTRES,
}

_SPAWN_POS: Vec3 = (0.0, 0.0, 0.02)
_SPAWN_RPY: Vec3 = (0.0, -0.311, -3.1406)
_GROUND_D = 0.02          # NED down of the flat floor (measured rest pose)
_MOTOR_IDLE = 0.05        # actuator echo at rest (measured)


def _normalize2(x: float, y: float) -> tuple[float, float]:
    n = math.hypot(x, y) or 1.0
    return (x / n, y / n)


def _course_normals(centres: tuple[Vec3, ...]) -> tuple[Vec3, ...]:
    """Per-gate unit normal = horizontal direction of travel through the gate
    (from the previous course point toward the next). Gates are upright."""
    pts: list[Vec3] = [_SPAWN_POS, *centres]
    last = centres[-1]
    prev = centres[-2]
    pts.append((2 * last[0] - prev[0], 2 * last[1] - prev[1], last[2]))
    normals = []
    for i in range(1, len(pts) - 1):
        nx, ny = _normalize2(pts[i + 1][0] - pts[i - 1][0], pts[i + 1][1] - pts[i - 1][1])
        normals.append((nx, ny, 0.0))
    return tuple(normals)


def _build_gates(centres: tuple[Vec3, ...]) -> tuple[dict[str, Any], ...]:
    return tuple(
        {"id": i, "centre": c, "normal": n}
        for i, (c, n) in enumerate(zip(centres, _course_normals(centres),
                                       strict=True))
    )


GATES: tuple[dict[str, Any], ...] = _build_gates(_COURSE_CENTRES)


def select_course(name: str) -> None:
    """Rebind the module-level course (GATES/_GATE_QUADS) to the named layout.
    Every consumer (dynamics advancement, renderer, truth channel) reads the
    globals at call time, but call this BEFORE FakeSim starts anyway."""
    global _COURSE_CENTRES, GATES, _GATE_QUADS
    _COURSE_CENTRES = _COURSES[name]
    GATES = _build_gates(_COURSE_CENTRES)
    _GATE_QUADS = tuple(_gate_quads(g) for g in GATES)

# Gate advancement: signed distance along the gate normal flips + -> - while the
# lateral offset from the centre is within this bound. Plane-crossing itself is
# measured (VQ1); the lateral bound is a GUESS needed for a turning course (an
# infinite plane would advance gates from anywhere).
_GATE_LATERAL_BOUND_M = 3.0

# Velocity-setpoint runaway (measured broken on 3390; standing rule on 3391).
_RUNAWAY_GAIN = 4.0       # m/s^2 of runaway per commanded m/s

# Motor differential response, expressed in the WIRE (command/gyro) frame like
# every other measured control fact: front pair high reads a NEGATIVE pitch gyro
# (-2.93 rad/s for a 0.2 differential on 3391; -3.18 on 3390).
_MOTOR_PITCH_GAIN = -15.9

_FALSE_START_POS_M = 0.05
_FALSE_START_ANG_RAD = 0.10

_STATIC_PIN_SPEED = 0.2   # below this horizontal speed, ground contact pins fully
_SCRAPE_IMPULSE = 0.01    # threat-1 impulse magnitude while scraping (measured ~0.01)

# ---- camera geometry (spec + measured) ------------------------------------------
_CAM_TILT_RAD = math.radians(20.0)   # camera tilted 20 deg UP relative to body
_CAM_NEAR = 0.1                      # near-plane for polygon clipping [m]
_FX = _FY = 320.0                    # spec intrinsics at 640x360
_CX, _CY = 320.0, 180.0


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
    if len(payload) > _ENCAP_DATA_LEN:
        raise ValueError(f"encapsulated payload too long: {len(payload)} > {_ENCAP_DATA_LEN}")
    return payload + bytes(_ENCAP_DATA_LEN - len(payload))


# ---- projective renderer --------------------------------------------------------
# Geometrically exact by construction: world -> body (true attitude) -> camera
# (20 deg up-tilt, x=right=body y, y=down, z=forward) -> pinhole projection with
# the spec intrinsics, Sutherland-Hodgman near-plane clipping, and far-to-near
# painter ordering. Its job is to be ground truth for detector/PnP tests, not to
# be photorealistic.

def _cam_from_body() -> np.ndarray:
    t = _CAM_TILT_RAD
    x_cam = np.array([0.0, 1.0, 0.0])                       # body y (right)
    y_cam = np.array([math.sin(t), 0.0, math.cos(t)])       # "down" tilted with camera
    z_cam = np.array([math.cos(t), 0.0, -math.sin(t)])      # boresight, 20 deg up
    return np.stack([x_cam, y_cam, z_cam])


_R_CB = _cam_from_body()


def _rot_matrix(q: Quat) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def world_to_camera(pos: Vec3, quat: Quat, pts_world: np.ndarray) -> np.ndarray:
    """Map Nx3 world points into the camera frame (x right, y down, z forward)."""
    r_bw = _rot_matrix(quat).T          # world -> body
    rel = np.asarray(pts_world, dtype=float) - np.asarray(pos, dtype=float)
    return (_R_CB @ (r_bw @ rel.T)).T


def _project(pts_cam: np.ndarray, w: int, h: int) -> np.ndarray:
    """Pinhole projection of Nx3 camera points (all must have z > 0)."""
    sx, sy = w / 640.0, h / 360.0
    u = _FX * sx * pts_cam[:, 0] / pts_cam[:, 2] + _CX * sx
    v = _FY * sy * pts_cam[:, 1] / pts_cam[:, 2] + _CY * sy
    return np.stack([u, v], axis=1)


def _clip_near(poly_cam: np.ndarray) -> np.ndarray | None:
    """Sutherland-Hodgman clip of a camera-frame polygon against z >= _CAM_NEAR."""
    out: list[np.ndarray] = []
    n = len(poly_cam)
    for i in range(n):
        a, b = poly_cam[i], poly_cam[(i + 1) % n]
        a_in, b_in = a[2] >= _CAM_NEAR, b[2] >= _CAM_NEAR
        if a_in:
            out.append(a)
        if a_in != b_in:
            t = (_CAM_NEAR - a[2]) / (b[2] - a[2])
            out.append(a + t * (b - a))
    if len(out) < 3:
        return None
    return np.array(out)


def _clip_segment(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
    a_in, b_in = a[2] >= _CAM_NEAR, b[2] >= _CAM_NEAR
    if not a_in and not b_in:
        return None
    if a_in and b_in:
        return a, b
    t = (_CAM_NEAR - a[2]) / (b[2] - a[2])
    p = a + t * (b - a)
    return (a, p) if a_in else (p, b)


def _gate_quads(gate: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    """(outer, inner) 4x3 world-frame corner arrays for a gate, CCW."""
    c = np.array(gate["centre"])
    n = np.array(gate["normal"])
    up = np.array([0.0, 0.0, -1.0])                  # NED up; gates are upright
    lat = np.cross(up, n)
    lat /= np.linalg.norm(lat) or 1.0
    quads = []
    for half in (GATE_OUTER_M / 2.0, GATE_INNER_M / 2.0):
        quads.append(np.array([
            c + half * (-lat) + half * up,
            c + half * lat + half * up,
            c + half * lat - half * up,
            c + half * (-lat) - half * up,
        ]))
    return quads[0], quads[1]


_GATE_QUADS = tuple(_gate_quads(g) for g in GATES)

# Floor grid extent (metres) and spacing — dark hangar floor markings.
_GRID_RANGE_N = (-100.0, 20.0)
_GRID_RANGE_E = (-90.0, 25.0)
_GRID_STEP = 10.0

_COL_BG = (18, 18, 18)
_COL_GRID = (52, 48, 46)
_COL_RIBBON = (255, 160, 40)      # glowing blue (BGR)
_COL_RIBBON_CORE = (255, 230, 170)
_COL_GATE = (30, 30, 235)         # glowing red (BGR)


def _draw_world_line(frame: np.ndarray, pos: Vec3, quat: Quat, a_w, b_w,
                     color, thickness: int, w: int, h: int) -> None:
    seg = world_to_camera(pos, quat, np.array([a_w, b_w]))
    clipped = _clip_segment(seg[0], seg[1])
    if clipped is None:
        return
    px = _project(np.stack(clipped), w, h).astype(np.int32)
    cv2.line(frame, tuple(px[0]), tuple(px[1]), color, thickness, cv2.LINE_AA)


def render_view(pos: Vec3, quat: Quat, w: int = 640, h: int = 360,
                gates: tuple[dict[str, Any], ...] | None = None) -> np.ndarray:
    """Render the course from a drone pose (true attitude quat). Pure function —
    unit tests call it directly with known poses."""
    frame = np.full((h, w, 3), _COL_BG, dtype=np.uint8)

    # Floor grid.
    n0, n1 = _GRID_RANGE_N
    e0, e1 = _GRID_RANGE_E
    n = n0
    while n <= n1:
        _draw_world_line(frame, pos, quat, (n, e0, _GROUND_D), (n, e1, _GROUND_D),
                         _COL_GRID, 1, w, h)
        n += _GRID_STEP
    e = e0
    while e <= e1:
        _draw_world_line(frame, pos, quat, (n0, e, _GROUND_D), (n1, e, _GROUND_D),
                         _COL_GRID, 1, w, h)
        e += _GRID_STEP

    # Blue course ribbon along the floor through the gate ground-projections.
    ribbon = [(_SPAWN_POS[0], _SPAWN_POS[1], _GROUND_D)] + [
        (g["centre"][0], g["centre"][1], _GROUND_D) for g in (gates or GATES)
    ]
    for a, b in zip(ribbon, ribbon[1:], strict=False):
        _draw_world_line(frame, pos, quat, a, b, _COL_RIBBON, 5, w, h)
        _draw_world_line(frame, pos, quat, a, b, _COL_RIBBON_CORE, 1, w, h)

    # Gates, far to near (painter's algorithm), each an annulus (even-odd fill).
    gate_list = gates or GATES
    quads = [_gate_quads(g) for g in gate_list] if gates else list(_GATE_QUADS)
    order = sorted(
        range(len(gate_list)),
        key=lambda i: -float(np.linalg.norm(np.array(gate_list[i]["centre"]) - np.array(pos))),
    )
    for i in order:
        outer, inner = quads[i]
        polys = []
        for quad in (outer, inner):
            cam = world_to_camera(pos, quat, quad)
            clipped = _clip_near(cam)
            if clipped is None:
                continue
            polys.append(_project(clipped, w, h).astype(np.int32))
        if polys:
            cv2.fillPoly(frame, polys, _COL_GATE, cv2.LINE_AA)
    return frame


class Dynamics:
    """Thread-safe rigid-body integrator + race state machine (measured 3391).

    Internally everything is in the TRUE frame; the left-handed export lives at
    the boundaries: rate commands come in wire-frame (negated) and the exported
    gyro is wire-frame again, so wire-in == wire-out while the world turns the
    other way.
    """

    def __init__(self, cfg: FakeSimConfig) -> None:
        self._lock = threading.Lock()
        self._cfg = cfg
        self._spawn_quat = _euler_to_quat(*_SPAWN_RPY)

        # Rigid-body state (true frame).
        self._pos: list[float] = list(_SPAWN_POS)
        self._prev_pos: list[float] = list(_SPAWN_POS)
        self._vel: list[float] = [0.0, 0.0, 0.0]          # world NED
        self._accel: list[float] = [0.0, 0.0, 0.0]        # world NED, actual
        self._quat: Quat = self._spawn_quat
        self._rates: list[float] = [0.0, 0.0, 0.0]        # TRUE body rad/s

        # Last command. mode in {"idle", "rates", "motors", "vel"}.
        self._mode = "idle"
        self._rate_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._rate_cmd_rads = True
        self._thrust_cmd = 0.0
        self._motor_cmd: tuple[float, float, float, float] = (_MOTOR_IDLE,) * 4
        self._vel_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)

        # Race state.
        self._armed = False
        self._session_started = False
        self._race_start_ms = -1
        self._active_gate_index = 0
        self._last_gate_race_time = -1     # NANOSECONDS since race start (measured)
        self._finish_ns = -1
        self._dsq = False
        self._scraping = False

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
        """MAVLINK_CMD_SIM_RESET (measured): respawn on the pad, KEEP ARMED,
        restart the countdown; active_gate_index / last_gate_race_time do NOT
        rewind. A reset clears a false-start DSQ. NO track data goes out (3391
        never transmits it)."""
        with self._lock:
            self._pos = list(_SPAWN_POS)
            self._prev_pos = list(_SPAWN_POS)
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

    # ---- physics step (called from physics thread) ------------------------

    def step(self, dt: float, boot_ms: int) -> None:
        if dt <= 0.0:
            return
        cfg = self._cfg
        g = cfg.gravity
        with self._lock:
            if not self._session_started and boot_ms >= cfg.race_prep_delay_s * 1000.0:
                self._session_started = True
                self._armed = True
                self._race_start_ms = boot_ms + int(cfg.countdown_s * 1000)

            # Wire-frame rate target: exactly what the gyro should read back
            # (measured: 0.5 commands read 0.500 roll/pitch, 0.443 yaw; legacy
            # mask -2.572x). The TRUE rates are the negation of the wire frame
            # (left-handed export, camera-confirmed).
            if self._mode == "rates":
                rr, pr, yr = self._rate_cmd
                wire = [rr, pr, yr * cfg.yaw_rate_gain]
                if not self._rate_cmd_rads:
                    wire = [t * cfg.legacy_rate_scale for t in wire]
                thrust = self._thrust_cmd
            elif self._mode == "motors":
                c = self._motor_cmd
                diff = (c[0] + c[1]) - (c[2] + c[3])
                wire = [0.0, _MOTOR_PITCH_GAIN * diff, 0.0]
                thrust = sum(c) / 4.0
            else:
                wire = [0.0, 0.0, 0.0]
                thrust = 0.0
            target = [-t for t in wire]   # true body rates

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
            # gravity, and NO drag/damping of any kind (measured near hover; the
            # real sim's vertical drag at speed is deliberately not modelled yet).
            if self._mode == "vel":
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
            self._prev_pos = list(self._pos)
            for i in range(3):
                self._vel[i] += a_world[i] * dt
                self._pos[i] += self._vel[i] * dt

            # Ground contact (flat indoor floor): pins the drone until thrust
            # exceeds weight; horizontal momentum slides it (threat-1 spam).
            self._scraping = False
            if self._pos[2] >= _GROUND_D:
                self._pos[2] = _GROUND_D
                impact_vd = max(self._vel[2], 0.0)
                if self._vel[2] > 0.0:
                    self._vel[2] = 0.0
                if a_world[2] >= 0.0:
                    h_speed = math.hypot(self._vel[0], self._vel[1])
                    if h_speed < _STATIC_PIN_SPEED:
                        self._vel[0] = self._vel[1] = 0.0
                    else:
                        self._scraping = True
                if impact_vd > 0.5:
                    self._scraping = True

            for i in range(3):
                self._accel[i] = (self._vel[i] - prev_vel[i]) / dt

            self._update_race(boot_ms)

    def _update_race(self, boot_ms: int) -> None:
        in_countdown = (not self._session_started) or (
            self._race_start_ms >= 0 and boot_ms < self._race_start_ms
        )
        if in_countdown and not self._dsq:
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
        # Gate advancement: crossing the gate-local plane in the travel
        # direction (signed distance along the gate normal flips - -> +) within
        # the lateral bound, in index order.
        gate = GATES[self._active_gate_index]
        c, n = gate["centre"], gate["normal"]
        s_prev = sum((p - ci) * ni for p, ci, ni in zip(self._prev_pos, c, n, strict=True))
        s_now = sum((p - ci) * ni for p, ci, ni in zip(self._pos, c, n, strict=True))
        if s_prev < 0.0 <= s_now:
            rel = [p - ci for p, ci in zip(self._pos, c, strict=True)]
            lat = [r - s_now * ni for r, ni in zip(rel, n, strict=True)]
            if math.sqrt(sum(v * v for v in lat)) <= _GATE_LATERAL_BOUND_M:
                self._active_gate_index += 1
                # Measured semantics: ns since race start; the race ends exactly
                # on the final crossing with race_finish_time_ns equal to it.
                self._last_gate_race_time = (boot_ms - self._race_start_ms) * 1_000_000
                if self._active_gate_index >= len(GATES):
                    self._finish_ns = self._last_gate_race_time

    # ---- snapshot (called from sender threads) ----------------------------

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            if self._mode == "motors":
                motors = self._motor_cmd
            else:
                motors = (_MOTOR_IDLE,) * 4
            return {
                "pos": tuple(self._pos),
                "vel": tuple(self._vel),
                "accel": tuple(self._accel),
                "quat": self._quat,
                "rates": tuple(self._rates),          # TRUE body rates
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
                 camera: bool, truth_port: int | None = None) -> None:
        self._cfg = cfg
        self._quiet = quiet
        self._camera_enabled = camera or cfg.camera_enabled
        self._stop = threading.Event()
        self._send_lock = threading.Lock()
        self._t0 = time.monotonic()
        self._dyn = Dynamics(cfg)
        self._mav = mavutil.mavlink_connection(
            udp_url,
            source_system=cfg.system_id,
            source_component=cfg.component_id,
            dialect="common",
        )
        self._truth_dest = ("127.0.0.1", truth_port or cfg.truth_port)
        self._truth_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._threads: list[threading.Thread] = []

    def _boot_ms(self) -> int:
        return int((time.monotonic() - self._t0) * 1000)

    # ---- telemetry senders (3391 budget ONLY) ------------------------------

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

    def _send_imu(self, snap: dict) -> None:
        # Specific force in the TRUE body frame: f = R^T (a_world - g_world); at
        # rest on the tilted pad this yields the measured (-3.00, 0.00, -9.34).
        # The GYRO is exported NEGATED (wire frame) — measured on 3391: it agrees
        # with the command while the camera view turns the other way.
        ax, ay, az = snap["accel"]
        f_body = _rot_world_to_body(snap["quat"], (ax, ay, az - self._cfg.gravity))
        gx, gy, gz = snap["rates"]
        with self._send_lock:
            self._mav.mav.highres_imu_send(
                int(time.time() * 1e6),
                f_body[0], f_body[1], f_body[2],
                -gx, -gy, -gz,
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
                0, 1002, 0, 1, 0.0, 0.0, _SCRAPE_IMPULSE,
            )

    # ---- ground-truth side channel (tests/dev only) ------------------------

    def _truth_send(self, obj: dict) -> None:
        try:
            self._truth_sock.sendto(json.dumps(obj).encode(), self._truth_dest)
        except OSError:
            pass

    def _send_truth_state(self, snap: dict) -> None:
        self._truth_send({
            "t": "state",
            "boot_ms": self._boot_ms(),
            "pos": list(snap["pos"]),
            "vel": list(snap["vel"]),
            "quat": list(snap["quat"]),
            "rates": list(snap["rates"]),
            "armed": snap["armed"],
        })

    def _send_truth_gates(self, snap: dict) -> None:
        self._truth_send({
            "t": "gates",
            "outer_m": GATE_OUTER_M,
            "inner_m": GATE_INNER_M,
            "gates": [
                {"id": g["id"], "centre": list(g["centre"]), "normal": list(g["normal"])}
                for g in GATES
            ],
        })

    # ---- synthetic camera ---------------------------------------------------

    def _camera_loop(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        dest = (self._cfg.camera_host, self._cfg.camera_port)
        w, h = self._cfg.camera_width, self._cfg.camera_height
        period = 1.0 / max(self._cfg.camera_hz, 1.0)
        frame_id = 0
        max_payload = 60000
        next_t = time.monotonic()
        while not self._stop.is_set():
            snap = self._dyn.snapshot()
            frame = render_view(snap["pos"], snap["quat"], w, h)
            ok, buf = cv2.imencode(".jpg", frame)
            if ok:
                data = buf.tobytes()
                total = max(1, (len(data) + max_payload - 1) // max_payload)
                sim_time_ns = time.time_ns()
                # Ground truth for THIS rendered frame, keyed by frame_id.
                self._truth_send({
                    "t": "frame",
                    "frame_id": frame_id,
                    "sim_time_ns": sim_time_ns,
                    "pos": list(snap["pos"]),
                    "vel": list(snap["vel"]),
                    "quat": list(snap["quat"]),
                })
                # The real stream transmits every frame TWICE (~30 Hz unique,
                # ~60 Hz total) — reproduce it so de-dup logic is exercised.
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

    # ---- receive / command handling ---------------------------------------

    def _rx_loop(self) -> None:
        last_err = 0.0
        while not self._stop.is_set():
            try:
                msg = self._mav.recv_match(blocking=True, timeout=0.2)
            except Exception as e:
                # On Windows, sending UDP to a not-yet-bound client queues ICMP
                # port-unreachable errors that surface as recv failures (10022/
                # 10054) until the client connects. Back off and rate-limit the
                # log instead of spamming at full speed.
                now = time.monotonic()
                if now - last_err > 5.0:
                    last_err = now
                    print(f"[fake_sim] recv error (harmless until a client binds): {e}",
                          file=sys.stderr)
                self._stop.wait(0.05)
                continue
            if msg is None:
                continue
            self._handle_command(msg)

    def _handle_command(self, msg: Any) -> None:
        mtype = msg.get_type()
        if mtype == "COMMAND_LONG":
            if msg.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                self._dyn.set_armed(msg.param1 > 0.5)
                if not self._quiet:
                    print(f"[fake_sim] {'ARM' if msg.param1 > 0.5 else 'DISARM'}")
            elif msg.command == _CMD_SIM_RESET:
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
        elif mtype == "SET_POSITION_TARGET_LOCAL_NED":
            mask = msg.type_mask
            if (mask & _POS_X_IGNORE) and not (mask & _POS_VX_IGNORE):
                self._dyn.set_velocity_target(msg.vx, msg.vy, msg.vz)
            # else: position setpoints — accepted and ignored (conservative).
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
        rates. Only the surviving 3391 streams — plus the truth side channel."""
        cfg = self._cfg
        now = time.monotonic()
        streams = [
            # [period, next_due, sender]
            [1.0 / max(cfg.imu_hz, 0.1), now, self._send_imu],
            [1.0 / max(cfg.actuator_status_hz, 0.1), now, self._send_actuator_status],
            [1.0 / max(cfg.heartbeat_hz, 0.1), now, self._send_heartbeat],
            [1.0 / max(cfg.timesync_hz, 0.1), now, self._send_timesync],
            [1.0 / max(cfg.race_status_hz, 0.1), now, self._send_race_status],
            [1.0 / max(cfg.truth_hz, 0.1), now, self._send_truth_state],
            [1.0, now, self._send_truth_gates],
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
                  f"{' + synthetic camera' if self._camera_enabled else ''}"
                  f" (truth -> udp:{self._truth_dest[1]})")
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
        try:
            self._truth_sock.close()
        except Exception:
            pass


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Fake MAVLink simulator (measured AIGP_3391 mirror)")
    parser.add_argument("--config", type=Path, default=Path("config/default.toml"))
    parser.add_argument("--udp-url", type=str, default=None)
    parser.add_argument("--quiet", action="store_true")
    parser.add_argument("--camera", action="store_true",
                        help="stream the projective synthetic camera on the configured port")
    parser.add_argument("--camera-port", type=int, default=None,
                        help="override the camera stream UDP port")
    parser.add_argument("--truth-port", type=int, default=None,
                        help="override the ground-truth side-channel UDP port")
    parser.add_argument("--course", choices=sorted(_COURSES), default=None,
                        help="course layout (default: [fake_sim] course key)")
    args = parser.parse_args()

    cfg = load_config(args.config).fake_sim
    if args.camera_port is not None:
        import dataclasses
        cfg = dataclasses.replace(cfg, camera_port=args.camera_port)
    select_course(args.course or cfg.course)
    url = args.udp_url or cfg.udp_url

    sim = FakeSim(url, cfg, args.quiet, args.camera, truth_port=args.truth_port)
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
