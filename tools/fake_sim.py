"""Fake MAVLink simulator stub — faithful to `AIGP_3379`.

Standalone process that speaks MAVLink v2 over UDP. It mirrors the *surviving*
telemetry of the updated simulator and nothing else:

  * emits HIGHRES_IMU, race status, a poseless track header, heartbeat;
  * does NOT emit ATTITUDE / LOCAL_POSITION_NED / ODOMETRY (disabled in AIGP_3379).
    (Motor outputs / ACTUATOR_OUTPUT_STATUS survive in the real sim but have no send
    helper in this pymavlink dialect, so they are not reproduced offline.)
  * nulls gate positions/orientations/dimensions in the track header (also like the sim);
  * models arming and integrates *commanded* motion, advancing `active_gate_index`
    when the drone crosses a gate plane — so the control/guidance loop is testable offline.

The dynamics are a deliberately simple commanded-motion model (velocity/position
setpoints are integrated faithfully; attitude/motor commands use a coarse stand-in).
It is enough to exercise the stack offline; the real flight dynamics and control
authority are measured against the live sim (see docs/sim_findings.md).

Optionally streams a crude synthetic camera (`--camera`) so the VisionBridge path can
be smoke-tested offline. The real sim's camera is the actual perception target, so this
is off by default.

Usage:
    uv run python tools/fake_sim.py
    uv run python tools/fake_sim.py --udp-url udpout:127.0.0.1:14550 --quiet
    uv run python tools/fake_sim.py --camera
"""

from __future__ import annotations

import argparse
import math
import signal
import socket
import struct
import sys
import threading
import time
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from pymavlink import mavutil  # noqa: E402

from aigp.settings import FakeSimConfig, load_config  # noqa: E402

Vec3 = tuple[float, float, float]

_GRAVITY = 9.80665
_IMU_FIELDS_ACCEL_GYRO = 0b0000_0000_0011_1111

# ENCAPSULATED_DATA dispatch bytes the bridge keys on.
_ENCAP_RACE_STATUS_ID = 1
_ENCAP_TRACK_INFO_ID = 2
_ENCAP_DATA_LEN = 253  # MAVLink ENCAPSULATED_DATA.data fixed length
_TRACK_TID = 1         # arbitrary transfer id for the (single) track transfer

_CMD_SIM_RESET = 31000

# SET_POSITION_TARGET_LOCAL_NED type_mask bits.
_POS_X_IGNORE = mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE
_POS_VX_IGNORE = mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE

# Offline ground-truth gate geometry. Collinear along +N so a constant northward
# velocity threads all three (keeps the advance path deterministic and testable).
# The real sim nulls these in telemetry; we transmit them nulled too. Gates face +N
# (identity orientation), so the pass plane is N == centre_x with normal +N.
GATE_CENTERS: tuple[Vec3, ...] = (
    (5.0, 0.0, -2.0),
    (10.0, 0.0, -2.0),
    (15.0, 0.0, -2.0),
)
_GATE_WIDTH = 1.5
_GATE_HEIGHT = 1.5


def _pad_encap(payload: bytes) -> bytes:
    """Right-pad to the fixed ENCAPSULATED_DATA length; trailing pad is ignored on unpack."""
    if len(payload) > _ENCAP_DATA_LEN:
        raise ValueError(f"encapsulated payload too long: {len(payload)} > {_ENCAP_DATA_LEN}")
    return payload + bytes(_ENCAP_DATA_LEN - len(payload))


class Dynamics:
    """Thread-safe commanded-motion integrator + race state machine.

    All mutation happens in :meth:`step` (the physics thread) and the command
    setters (the rx thread); readers take an immutable :meth:`snapshot`.
    """

    def __init__(self, cfg: FakeSimConfig) -> None:
        self._lock = threading.Lock()
        self._cfg = cfg

        # Kinematic state (NED).
        self._pos: list[float] = [0.0, 0.0, float(cfg.start_altitude_m)]
        self._vel: list[float] = [0.0, 0.0, 0.0]
        self._accel: list[float] = [0.0, 0.0, 0.0]  # world-frame, for IMU
        self._yaw = 0.0

        # Commanded target. mode in {"idle", "vel", "pos"}; "idle" holds position.
        self._mode = "idle"
        self._target_vel: list[float] = [0.0, 0.0, 0.0]
        self._target_pos: list[float] = list(self._pos)
        self._target_yaw = 0.0

        # Arm / race state.
        self._armed = False
        self._arm_boot_ms: int | None = None
        self._race_start_ms = -1
        self._active_gate_index = 0
        self._last_gate_race_time = -1
        self._finish_ns = -1

    # ---- command setters (called from rx thread) --------------------------

    def set_armed(self, armed: bool, boot_ms: int) -> None:
        with self._lock:
            if armed and not self._armed:
                self._arm_boot_ms = boot_ms
            self._armed = armed

    def set_velocity_target(self, vn: float, ve: float, vd: float) -> None:
        with self._lock:
            self._mode = "vel"
            self._target_vel = [vn, ve, vd]

    def set_position_target(self, x: float, y: float, z: float, yaw: float) -> None:
        with self._lock:
            self._mode = "pos"
            self._target_pos = [x, y, z]
            self._target_yaw = yaw

    def set_collective(self, collective: float) -> None:
        """Coarse stand-in for attitude/motor commands: collective trims altitude rate."""
        with self._lock:
            self._mode = "vel"
            # Map collective around a 0.5 hover point to a vertical (D) velocity.
            self._target_vel = [0.0, 0.0, -(collective - 0.5) * 2.0 * self._cfg.max_speed_mps]

    def reset(self) -> None:
        with self._lock:
            self._pos = [0.0, 0.0, float(self._cfg.start_altitude_m)]
            self._vel = [0.0, 0.0, 0.0]
            self._accel = [0.0, 0.0, 0.0]
            self._yaw = 0.0
            self._mode = "idle"
            self._target_vel = [0.0, 0.0, 0.0]
            self._target_pos = list(self._pos)
            self._target_yaw = 0.0
            self._armed = False
            self._arm_boot_ms = None
            self._race_start_ms = -1
            self._active_gate_index = 0
            self._last_gate_race_time = -1
            self._finish_ns = -1

    # ---- physics step (called from physics thread) ------------------------

    def step(self, dt: float, boot_ms: int) -> None:
        if dt <= 0.0:
            return
        with self._lock:
            self._update_race_lifecycle(boot_ms)
            target_vel = self._resolve_target_velocity()

            tau = max(self._cfg.velocity_tau_s, 1e-3)
            blend = min(dt / tau, 1.0)
            prev_n = self._pos[0]
            for i in range(3):
                a = (target_vel[i] - self._vel[i]) / tau
                self._accel[i] = a
                self._vel[i] += (target_vel[i] - self._vel[i]) * blend
                self._pos[i] += self._vel[i] * dt
            if self._mode == "pos":
                self._yaw += (self._target_yaw - self._yaw) * blend

            self._maybe_advance(prev_n, boot_ms)

    def _resolve_target_velocity(self) -> list[float]:
        if self._mode == "pos":
            gain = self._cfg.position_gain
            vmax = self._cfg.max_speed_mps
            v = [(self._target_pos[i] - self._pos[i]) * gain for i in range(3)]
            speed = math.sqrt(sum(c * c for c in v))
            if speed > vmax and speed > 0.0:
                v = [c * vmax / speed for c in v]
            return v
        if self._mode == "vel":
            return list(self._target_vel)
        return [0.0, 0.0, 0.0]  # idle: hold

    def _update_race_lifecycle(self, boot_ms: int) -> None:
        if self._race_start_ms < 0 and self._armed and self._arm_boot_ms is not None:
            if boot_ms - self._arm_boot_ms >= self._cfg.race_start_delay_s * 1000.0:
                self._race_start_ms = boot_ms

    def _race_active(self) -> bool:
        return self._race_start_ms >= 0 and self._finish_ns < 0

    def _maybe_advance(self, prev_n: float, boot_ms: int) -> None:
        if not self._race_active():
            return
        idx = self._active_gate_index
        if idx >= len(GATE_CENTERS):
            return
        cx, cy, cz = GATE_CENTERS[idx]
        if not (prev_n < cx <= self._pos[0]):
            return  # only count a forward (+N) crossing of the gate plane
        lateral = math.hypot(self._pos[1] - cy, self._pos[2] - cz)
        if lateral > self._cfg.capture_radius_m:
            return  # flew past wide — a miss, index does not advance
        self._active_gate_index += 1
        self._last_gate_race_time = int((boot_ms - self._race_start_ms) / 1000.0)
        if self._active_gate_index >= len(GATE_CENTERS):
            self._finish_ns = boot_ms * 1_000_000

    # ---- snapshot (called from sender threads) ----------------------------

    def snapshot(self) -> dict[str, Any]:
        with self._lock:
            return {
                "pos": tuple(self._pos),
                "vel": tuple(self._vel),
                "accel": tuple(self._accel),
                "yaw": self._yaw,
                "armed": self._armed,
                "race_start_ms": self._race_start_ms,
                "active_gate_index": self._active_gate_index,
                "last_gate_race_time": self._last_gate_race_time,
                "finish_ns": self._finish_ns,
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

    def _send_heartbeat(self) -> None:
        armed = self._dyn.snapshot()["armed"]
        base_mode = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
        with self._send_lock:
            self._mav.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_GENERIC,
                base_mode,
                0,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )

    def _send_imu(self) -> None:
        snap = self._dyn.snapshot()
        ax_w, ay_w, az_w = snap["accel"]
        yaw = snap["yaw"]
        # Rotate world accel into body (FRD) and add the gravity reaction in z.
        c, s = math.cos(yaw), math.sin(yaw)
        ax_b = c * ax_w + s * ay_w
        ay_b = -s * ax_w + c * ay_w
        az_b = az_w - _GRAVITY
        gyro_z = 0.0  # yaw rate is small in this model
        with self._send_lock:
            self._mav.mav.highres_imu_send(
                int(time.time() * 1e6),
                ax_b, ay_b, az_b,
                0.0, 0.0, gyro_z,
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                _IMU_FIELDS_ACCEL_GYRO,
                0,
            )

    def _send_race_status(self) -> None:
        # <BQqqIq>: type, sim_boot_ms, race_start_boot_ms, race_finish_ns,
        #           active_gate, last_gate.
        snap = self._dyn.snapshot()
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

    def _send_track_info(self) -> None:
        # Handshake (bridge reads .width as transfer id, .packets as chunk count),
        # then one chunk. Gate poses/dimensions are NULLED to mirror AIGP_3379 — only
        # the gate count and ids survive.
        gates = b"".join(
            struct.pack("<Hfffffffff", gid, 0, 0, 0, 0, 0, 0, 0, 0, 0)
            for gid in range(len(GATE_CENTERS))
        )
        track = struct.pack("<H", len(GATE_CENTERS)) + gates
        chunk = struct.pack("<BH", _ENCAP_TRACK_INFO_ID, _TRACK_TID) + track
        with self._send_lock:
            self._mav.mav.data_transmission_handshake_send(0, 0, _TRACK_TID, 0, 1, 0, 0)
            self._mav.mav.encapsulated_data_send(0, _pad_encap(chunk))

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
                for i in range(total):
                    payload = data[i * max_payload:(i + 1) * max_payload]
                    header = struct.pack(
                        "<IHHIIQ", frame_id, i, total, len(data), len(payload), sim_time_ns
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
        """A crude gate stand-in: grey frame with a rectangle that grows as we
        approach the active gate. Not photorealistic — a placeholder so the vision
        path has bytes to decode offline."""
        frame = np.full((h, w, 3), 60, dtype=np.uint8)
        snap = self._dyn.snapshot()
        idx = snap["active_gate_index"]
        if idx < len(GATE_CENTERS):
            dist = max(0.5, GATE_CENTERS[idx][0] - snap["pos"][0])
            half = int(min(w, h) * 0.5 * (2.0 / dist))
            half = max(8, min(half, min(w, h) // 2 - 4))
            cx, cy = w // 2, h // 2
            cv2.rectangle(frame, (cx - half, cy - half), (cx + half, cy + half),
                          (0, 200, 0), 6)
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
                self._dyn.set_armed(msg.param1 > 0.5, self._boot_ms())
                if not self._quiet:
                    print(f"[fake_sim] {'ARM' if msg.param1 > 0.5 else 'DISARM'}")
            elif msg.command == _CMD_SIM_RESET:
                self._dyn.reset()
                if not self._quiet:
                    print("[fake_sim] SIM RESET")
        elif mtype == "SET_POSITION_TARGET_LOCAL_NED":
            self._handle_position_target(msg)
        elif mtype == "SET_ATTITUDE_TARGET":
            self._dyn.set_collective(float(msg.thrust))
        elif mtype == "SET_ACTUATOR_CONTROL_TARGET":
            controls = list(msg.controls)[:4]
            self._dyn.set_collective(sum(controls) / 4.0 if controls else 0.0)
        if not self._quiet and mtype in (
            "SET_POSITION_TARGET_LOCAL_NED", "SET_ATTITUDE_TARGET",
            "SET_ACTUATOR_CONTROL_TARGET",
        ):
            print(f"[fake_sim] RX {mtype}")

    def _handle_position_target(self, msg: Any) -> None:
        mask = msg.type_mask
        if not (mask & _POS_X_IGNORE):
            self._dyn.set_position_target(msg.x, msg.y, msg.z, msg.yaw)
        elif not (mask & _POS_VX_IGNORE):
            self._dyn.set_velocity_target(msg.vx, msg.vy, msg.vz)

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

    def _pace(self, hz: float, fn) -> None:
        period = 1.0 / max(hz, 0.1)
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                fn()
            except Exception as e:
                print(f"[fake_sim] send error in {fn.__name__}: {e}", file=sys.stderr)
            next_t += period
            sleep_for = next_t - time.monotonic()
            if sleep_for > 0:
                self._stop.wait(sleep_for)
            else:
                next_t = time.monotonic()

    def start(self) -> None:
        paced = [
            (self._cfg.heartbeat_hz, self._send_heartbeat, "hb"),
            (self._cfg.imu_hz, self._send_imu, "imu"),
            (self._cfg.race_status_hz, self._send_race_status, "race"),
            (self._cfg.track_hz, self._send_track_info, "track"),
        ]
        for hz, fn, name in paced:
            self._spawn(self._pace, (hz, fn), f"fakesim-{name}")
        self._spawn(self._physics_loop, (), "fakesim-physics")
        self._spawn(self._rx_loop, (), "fakesim-rx")
        if self._camera_enabled:
            self._spawn(self._camera_loop, (), "fakesim-cam")
        if not self._quiet:
            print(f"[fake_sim] streaming on {self._mav.address}"
                  f"{' + synthetic camera' if self._camera_enabled else ''}")
            print("[fake_sim] Ctrl+C to stop")

    def _spawn(self, target, args: tuple, name: str) -> None:
        t = threading.Thread(target=target, args=args, name=name, daemon=True)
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
    parser = argparse.ArgumentParser(description="Fake MAVLink simulator stub (AIGP_3379)")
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
