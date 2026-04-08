"""Fake MAVLink simulator stub.

Runs a standalone process that speaks MAVLink v2 over UDP to the contestant
``Link``. Emits canned telemetry (slow horizontal circle) and prints any
received control commands. **No physics**: this is just enough wiring for the
rest of the stack to develop against without simulator access.

Usage:
    uv run python tools/fake_sim.py
    uv run python tools/fake_sim.py --udp-url udpout:127.0.0.1:14550 --quiet
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any

# Allow ``python tools/fake_sim.py`` from the repo root without installing.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from pymavlink import mavutil  # noqa: E402

from aigp.config import load_config  # noqa: E402

_FRAME_LOCAL_NED = mavutil.mavlink.MAV_FRAME_LOCAL_NED
_FRAME_BODY_FRD = mavutil.mavlink.MAV_FRAME_BODY_FRD

# HIGHRES_IMU fields_updated: accel (bits 0..2) + gyro (bits 3..5).
_IMU_FIELDS_ACCEL_GYRO = 0b0000_0000_0011_1111

_GRAVITY = 9.80665


def _rpy_to_quat(roll: float, pitch: float, yaw: float) -> list[float]:
    """ZYX intrinsic -> (w, x, y, z), MAVLink ordering."""
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [w, x, y, z]


class FakeSim:
    def __init__(self, udp_url: str, cfg: Any, quiet: bool) -> None:
        self._url = udp_url
        self._cfg = cfg
        self._quiet = quiet
        self._stop = threading.Event()
        self._send_lock = threading.Lock()
        self._t0 = time.monotonic()
        self._mav = mavutil.mavlink_connection(
            udp_url,
            source_system=cfg.system_id,
            source_component=cfg.component_id,
            dialect="common",
        )
        self._threads: list[threading.Thread] = []

    # ---- trajectory ------------------------------------------------------

    def _state(self) -> dict[str, float]:
        """Position, velocity, yaw at the current time."""
        t = time.monotonic() - self._t0
        r = float(self._cfg.circle_radius_m)
        v = float(self._cfg.circle_speed_mps)
        z = float(self._cfg.circle_altitude_m)
        omega = v / r if r > 0 else 0.0
        x = r * math.cos(omega * t)
        y = r * math.sin(omega * t)
        vx = -r * omega * math.sin(omega * t)
        vy = r * omega * math.cos(omega * t)
        yaw = math.atan2(vy, vx)
        return {"x": x, "y": y, "z": z, "vx": vx, "vy": vy, "vz": 0.0, "yaw": yaw}

    # ---- senders ---------------------------------------------------------

    def _send_heartbeat(self) -> None:
        with self._send_lock:
            self._mav.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_GENERIC,
                mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED,
                0,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )

    def _send_attitude(self) -> None:
        s = self._state()
        with self._send_lock:
            self._mav.mav.attitude_send(
                int((time.monotonic() - self._t0) * 1000),
                0.0,  # roll
                0.0,  # pitch
                s["yaw"],
                0.0, 0.0, 0.0,
            )

    def _send_imu(self) -> None:
        # Body-frame: gravity in -z (NED), tiny noise to avoid dead pixels.
        with self._send_lock:
            self._mav.mav.highres_imu_send(
                int(time.time() * 1e6),
                0.0, 0.0, -_GRAVITY,
                0.0, 0.0, 0.0,
                0.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 0.0,
                _IMU_FIELDS_ACCEL_GYRO,
                0,
            )

    def _send_odometry(self) -> None:
        s = self._state()
        q = _rpy_to_quat(0.0, 0.0, s["yaw"])
        cov = [float("nan")] * 21  # MAVLink convention for "unknown"
        with self._send_lock:
            self._mav.mav.odometry_send(
                int(time.time() * 1e6),
                _FRAME_LOCAL_NED,
                _FRAME_BODY_FRD,
                s["x"], s["y"], s["z"],
                q,
                s["vx"], s["vy"], s["vz"],
                0.0, 0.0, 0.0,
                cov,
                cov,
                0,
                0,
                0,
            )

    # ---- receive ---------------------------------------------------------

    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                msg = self._mav.recv_match(blocking=True, timeout=0.2)
            except Exception as e:
                print(f"[fake_sim] recv error: {e}", file=sys.stderr)
                continue
            if msg is None:
                continue
            mtype = msg.get_type()
            if mtype in ("SET_POSITION_TARGET_LOCAL_NED", "SET_ATTITUDE_TARGET"):
                if not self._quiet:
                    print(f"[fake_sim] RX {mtype}: {msg.to_dict()}")

    # ---- pacing ----------------------------------------------------------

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
                next_t = time.monotonic()  # we fell behind, resync

    def start(self) -> None:
        streams: list[tuple[float, Any, str]] = [
            (self._cfg.heartbeat_hz, self._send_heartbeat, "hb"),
            (self._cfg.attitude_hz, self._send_attitude, "att"),
            (self._cfg.imu_hz, self._send_imu, "imu"),
            (self._cfg.odometry_hz, self._send_odometry, "odom"),
        ]
        for hz, fn, name in streams:
            t = threading.Thread(
                target=self._pace, args=(hz, fn), name=f"fakesim-{name}", daemon=True
            )
            t.start()
            self._threads.append(t)
        rx = threading.Thread(target=self._rx_loop, name="fakesim-rx", daemon=True)
        rx.start()
        self._threads.append(rx)
        if not self._quiet:
            print(f"[fake_sim] streaming on {self._url}")
            print("[fake_sim] Ctrl+C to stop")

    def stop(self) -> None:
        self._stop.set()
        for t in self._threads:
            t.join(timeout=1.0)
        try:
            self._mav.close()
        except Exception:
            pass


def main() -> int:
    parser = argparse.ArgumentParser(description="Fake MAVLink simulator stub")
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("config/default.toml"),
        help="path to a config file (defaults to config/default.toml)",
    )
    parser.add_argument(
        "--udp-url",
        type=str,
        default=None,
        help="override the [fake_sim] udp_url from config",
    )
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args()

    cfg = load_config(args.config).fake_sim
    url = args.udp_url or cfg.udp_url

    sim = FakeSim(url, cfg, args.quiet)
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
