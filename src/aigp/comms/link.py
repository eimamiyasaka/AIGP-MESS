"""MAVLink v2 UDP link wrapping ``pymavlink``.

The Link class:
  - opens a single UDP MAVLink connection
  - runs a daemon receiver thread that decodes telemetry and updates a
    thread-safe snapshot
  - runs a daemon heartbeat thread independent of any other loop
  - exposes thread-safe send methods for the two control messages we care about
  - exposes ``latest()`` for the rest of the stack and ``metrics()`` for
    health monitoring

Designed to be used as a context manager:

    with Link(cfg.link) as link:
        snap = link.latest()
        link.send_position_target_local_ned(0, 0, -2, yaw=0)
"""

from __future__ import annotations

import logging
import threading
import time
from collections import defaultdict, deque
from typing import Any

from pymavlink import mavutil

from aigp.comms.telemetry import TelemetrySnapshot, _TelemetryStore
from aigp.config import LinkConfig
from aigp.logging_setup import JsonlWriter

log = logging.getLogger(__name__)

# SET_POSITION_TARGET_LOCAL_NED type_mask: use position + yaw, ignore everything else.
# Bits: 0-2 pos, 3-5 vel, 6-8 accel, 9 force, 10 yaw, 11 yaw_rate. Set bit = ignore.
_POS_TARGET_USE_POS_YAW = 0b0000_1011_1111_1000

# SET_ATTITUDE_TARGET type_mask: use attitude (quat) + thrust, ignore body rates.
_ATT_TARGET_USE_ATTITUDE = 0b00000111

_FRAME_LOCAL_NED = mavutil.mavlink.MAV_FRAME_LOCAL_NED
_HEARTBEAT_TYPE = mavutil.mavlink.MAV_TYPE_GCS
_HEARTBEAT_AUTOPILOT = mavutil.mavlink.MAV_AUTOPILOT_INVALID
_RX_TIMEOUT_S = 0.2


class Link:
    def __init__(
        self,
        cfg: LinkConfig,
        telemetry_writer: JsonlWriter | None = None,
        commands_writer: JsonlWriter | None = None,
    ) -> None:
        self._cfg = cfg
        self._telemetry_writer = telemetry_writer
        self._commands_writer = commands_writer

        self._mav: Any = None
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        self._rx_thread: threading.Thread | None = None
        self._hb_thread: threading.Thread | None = None

        self._store = _TelemetryStore()
        self._counts: dict[str, int] = defaultdict(int)
        self._last_seen_us: dict[str, int] = {}
        self._rx_times: dict[str, deque[float]] = defaultdict(lambda: deque(maxlen=200))
        self._t_start = 0.0

    # ---- lifecycle -------------------------------------------------------

    def __enter__(self) -> Link:
        log.info("opening MAVLink connection: %s", self._cfg.udp_url)
        self._mav = mavutil.mavlink_connection(
            self._cfg.udp_url,
            source_system=self._cfg.system_id,
            source_component=self._cfg.component_id,
            dialect="common",
        )
        self._stop.clear()
        self._t_start = time.monotonic()
        self._rx_thread = threading.Thread(
            target=self._rx_loop, name="aigp-link-rx", daemon=True
        )
        self._hb_thread = threading.Thread(
            target=self._hb_loop, name="aigp-link-hb", daemon=True
        )
        self._rx_thread.start()
        self._hb_thread.start()
        return self

    def __exit__(self, *exc: object) -> None:
        log.info("closing MAVLink connection")
        self._stop.set()
        for t in (self._rx_thread, self._hb_thread):
            if t is not None:
                t.join(timeout=2.0)
        if self._mav is not None:
            try:
                self._mav.close()
            except Exception:  # pragma: no cover - best effort on shutdown
                pass
            self._mav = None

    # ---- public api ------------------------------------------------------

    def latest(self) -> TelemetrySnapshot:
        return self._store.snapshot()

    def metrics(self) -> dict[str, Any]:
        now = time.monotonic()
        rates: dict[str, float] = {}
        for msg, times in self._rx_times.items():
            if len(times) < 2:
                rates[msg] = 0.0
                continue
            window = now - times[0]
            rates[msg] = (len(times) - 1) / window if window > 0 else 0.0
        return {
            "uptime_s": now - self._t_start,
            "counts": dict(self._counts),
            "last_seen_us": dict(self._last_seen_us),
            "rates_hz": rates,
        }

    def send_position_target_local_ned(
        self, x: float, y: float, z: float, yaw: float = 0.0
    ) -> None:
        if self._mav is None:
            return
        with self._send_lock:
            self._mav.mav.set_position_target_local_ned_send(
                int((time.monotonic() - self._t_start) * 1000),
                self._cfg.system_id,
                0,  # target component (autopilot)
                _FRAME_LOCAL_NED,
                _POS_TARGET_USE_POS_YAW,
                x, y, z,
                0.0, 0.0, 0.0,  # vel ignored
                0.0, 0.0, 0.0,  # accel ignored
                yaw,
                0.0,  # yaw_rate ignored
            )
        self._log_command("SET_POSITION_TARGET_LOCAL_NED",
                          {"x": x, "y": y, "z": z, "yaw": yaw})

    def send_attitude_target(
        self,
        q: tuple[float, float, float, float],
        thrust: float,
    ) -> None:
        if self._mav is None:
            return
        with self._send_lock:
            self._mav.mav.set_attitude_target_send(
                int((time.monotonic() - self._t_start) * 1000),
                self._cfg.system_id,
                0,
                _ATT_TARGET_USE_ATTITUDE,
                list(q),
                0.0, 0.0, 0.0,  # body rates ignored
                thrust,
            )
        self._log_command("SET_ATTITUDE_TARGET", {"q": list(q), "thrust": thrust})

    # ---- internals -------------------------------------------------------

    def _hb_loop(self) -> None:
        period = 1.0 / max(self._cfg.heartbeat_hz, 0.5)
        while not self._stop.is_set():
            try:
                with self._send_lock:
                    if self._mav is not None:
                        self._mav.mav.heartbeat_send(
                            _HEARTBEAT_TYPE,
                            _HEARTBEAT_AUTOPILOT,
                            0, 0, 0,
                        )
            except Exception as e:
                log.warning("heartbeat send failed: %s", e)
            self._stop.wait(period)

    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                msg = self._mav.recv_match(blocking=True, timeout=_RX_TIMEOUT_S)
            except Exception as e:
                log.warning("recv failed: %s", e)
                self._stop.wait(0.1)
                continue
            if msg is None:
                continue
            self._handle_message(msg)

    def _handle_message(self, msg: Any) -> None:
        mtype = msg.get_type()
        if mtype == "BAD_DATA":
            return
        now_us = int(time.time() * 1e6)
        self._counts[mtype] += 1
        self._last_seen_us[mtype] = now_us
        self._rx_times[mtype].append(time.monotonic())

        if mtype == "ATTITUDE":
            self._store.update_attitude(
                now_us,
                msg.roll, msg.pitch, msg.yaw,
                msg.rollspeed, msg.pitchspeed, msg.yawspeed,
            )
        elif mtype == "HIGHRES_IMU":
            self._store.update_imu(
                now_us,
                msg.xacc, msg.yacc, msg.zacc,
                msg.xgyro, msg.ygyro, msg.zgyro,
            )
        elif mtype == "ODOMETRY":
            q = tuple(msg.q) if hasattr(msg, "q") and msg.q is not None else None
            self._store.update_odometry(
                now_us,
                msg.x, msg.y, msg.z,
                msg.vx, msg.vy, msg.vz,
                q,  # type: ignore[arg-type]
            )
        elif mtype == "HEARTBEAT":
            self._store.update_heartbeat(now_us)

        self._log_telemetry(mtype, msg)

    def _log_telemetry(self, mtype: str, msg: Any) -> None:
        if self._telemetry_writer is None:
            return
        try:
            payload = msg.to_dict()
        except Exception:
            payload = {"raw": str(msg)}
        self._telemetry_writer.write({
            "t_us": int(time.time() * 1e6),
            "type": mtype,
            "msg": payload,
        })

    def _log_command(self, cmd: str, fields: dict[str, Any]) -> None:
        if self._commands_writer is None:
            return
        self._commands_writer.write({
            "t_us": int(time.time() * 1e6),
            "cmd": cmd,
            "fields": fields,
        })
