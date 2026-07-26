from __future__ import annotations

import logging
import struct
import threading
import time
from collections import defaultdict, deque
from collections.abc import Callable
from typing import Any

from pymavlink import mavutil

from aigp.state.vehicle_state import GateInfo, RaceStatus, VehicleState, _VehicleStateStore

log = logging.getLogger(__name__)

_ENCAPSULATED_RACE_STATUS_ID = 1
_ENCAPSULATED_TRACK_INFO_ID = 2

_CMD_SIM_RESET = 31000

# SET_POSITION_TARGET_LOCAL_NED type_mask: position + yaw only
_POS_USE_POS_YAW = 0b0000_1011_1111_1000

# SET_ATTITUDE_TARGET type_mask flags.
#
# Sim revision 3390 adds a non-standard extension bit (16 — unused by the
# ATTITUDE_TARGET_TYPEMASK enum, which only defines 1/2/4/64/128). Setting it
# makes the sim interpret body_*_rate as documented physical rad/s. Without it
# the sim keeps the pre-3390 legacy scaling. New integrations should opt in.
_ATT_DCL_BODY_RATES_RADS = 16
_ATT_USE_RATES = (
    mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE | _ATT_DCL_BODY_RATES_RADS
)
_ATT_USE_ATTITUDE = 0b00000111

_FRAME_NED = mavutil.mavlink.MAV_FRAME_LOCAL_NED
_HB_TYPE = mavutil.mavlink.MAV_TYPE_GCS
_HB_AUTOPILOT = mavutil.mavlink.MAV_AUTOPILOT_INVALID
_RX_TIMEOUT = 0.2
_TIMESYNC_HZ = 10


class MAVLinkBridge:
    """MAVLink connection to the simulator.

    Owns the UDP socket, receiver thread, heartbeat thread, and timesync
    thread. Writes all incoming telemetry into an internal VehicleState store.
    Use as a context manager.

        with MAVLinkBridge("udpin:127.0.0.1:14550") as bridge:
            bridge.arm()
            snap = bridge.latest()
            bridge.send_rates(0.0, -0.3, 0.0, 0.6)
    """

    def __init__(
        self,
        udp_url: str,
        system_id: int = 1,
        component_id: int = 191,
        heartbeat_hz: float = 2.0,
        telemetry_writer: Any | None = None,
        commands_writer: Any | None = None,
        on_collision: Callable[[int, int, float], None] | None = None,
    ) -> None:
        self._udp_url = udp_url
        self._system_id = system_id
        self._component_id = component_id
        self._heartbeat_hz = heartbeat_hz
        self._telemetry_writer = telemetry_writer
        self._commands_writer = commands_writer
        # Called from the rx thread as (id, threat_level, impulse) per COLLISION
        # message; id 1001 = gate, 1002 = environment.
        self._on_collision = on_collision

        self._store = _VehicleStateStore()
        self._mav: Any = None
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        self._t_start = 0.0

        # Track data chunk reassembly: transfer_id -> {seq: bytes}
        self._track_chunks: dict[int, dict[int, bytes]] = {}
        self._track_expected: dict[int, int] = {}
        self._last_track_count: int | None = None
        self._last_collision_log_t = 0.0

        self._counts: dict[str, int] = defaultdict(int)
        self._rx_times: dict[str, deque[float]] = defaultdict(lambda: deque(maxlen=200))

    # ---- lifecycle --------------------------------------------------------

    def __enter__(self) -> MAVLinkBridge:
        log.info("opening MAVLink connection: %s", self._udp_url)
        self._mav = mavutil.mavlink_connection(
            self._udp_url,
            source_system=self._system_id,
            source_component=self._component_id,
            dialect="common",
        )
        self._stop.clear()
        self._t_start = time.monotonic()
        for target, name in (
            (self._rx_loop, "aigp-mav-rx"),
            (self._hb_loop, "aigp-mav-hb"),
            (self._ts_loop, "aigp-mav-ts"),
        ):
            t = threading.Thread(target=target, name=name, daemon=True)
            t.start()
        return self

    def __exit__(self, *exc: object) -> None:
        log.info("closing MAVLink connection")
        self._stop.set()
        if self._mav is not None:
            try:
                self._mav.close()
            except Exception:
                pass
            self._mav = None

    # ---- public api -------------------------------------------------------

    def latest(self) -> VehicleState:
        return self._store.snapshot()

    def metrics(self) -> dict[str, Any]:
        now = time.monotonic()
        rates: dict[str, float] = {}
        for mtype, times in self._rx_times.items():
            if len(times) < 2:
                rates[mtype] = 0.0
                continue
            window = now - times[0]
            rates[mtype] = (len(times) - 1) / window if window > 0 else 0.0
        return {
            "uptime_s": now - self._t_start,
            "counts": dict(self._counts),
            "rates_hz": rates,
        }

    # ---- send commands ----------------------------------------------------

    def arm(self) -> None:
        self._command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1.0)

    def disarm(self) -> None:
        self._command_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=0.0)

    def reset_sim(self) -> None:
        self._command_long(_CMD_SIM_RESET)

    def send_rates(self, roll_rate: float, pitch_rate: float, yaw_rate: float,
                   thrust: float, *, rads: bool = True) -> None:
        """Body-rate [rad/s] + normalised thrust setpoint. Lowest-latency control mode.

        With ``rads=True`` (default) the sim-3390 rad/s extension bit is set
        (type_mask 144) and rates are interpreted as physical rad/s.
        ``rads=False`` sends the standard mask (128) and gets the pre-3390
        legacy scaling — only useful for the Phase 0 A/B calibration.
        """
        if self._mav is None:
            return
        type_mask = (
            _ATT_USE_RATES if rads
            else mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE
        )
        with self._send_lock:
            self._mav.mav.set_attitude_target_send(
                self._boot_ms(),
                self._mav.target_system,
                self._mav.target_component,
                type_mask,
                [1.0, 0.0, 0.0, 0.0],
                roll_rate, pitch_rate, yaw_rate,
                thrust,
            )
        self._log_cmd("SET_ATTITUDE_TARGET",
                      {"roll_rate": roll_rate, "pitch_rate": pitch_rate,
                       "yaw_rate": yaw_rate, "thrust": thrust,
                       "type_mask": type_mask})

    def send_attitude(self, q: tuple[float, float, float, float],
                      thrust: float) -> None:
        """Quaternion (w,x,y,z) + thrust setpoint."""
        if self._mav is None:
            return
        with self._send_lock:
            self._mav.mav.set_attitude_target_send(
                self._boot_ms(),
                self._mav.target_system,
                self._mav.target_component,
                _ATT_USE_ATTITUDE,
                list(q),
                0.0, 0.0, 0.0,
                thrust,
            )
        self._log_cmd("SET_ATTITUDE_TARGET", {"q": list(q), "thrust": thrust})

    def send_position_ned(self, x: float, y: float, z: float,
                          yaw: float = 0.0) -> None:
        """Position setpoint in NED frame [m]."""
        if self._mav is None:
            return
        with self._send_lock:
            self._mav.mav.set_position_target_local_ned_send(
                self._boot_ms(),
                self._mav.target_system,
                self._mav.target_component,
                _FRAME_NED,
                _POS_USE_POS_YAW,
                x, y, z,
                0.0, 0.0, 0.0,
                0.0, 0.0, 0.0,
                yaw, 0.0,
            )
        self._log_cmd("SET_POSITION_TARGET_LOCAL_NED", {"x": x, "y": y, "z": z, "yaw": yaw})

    def send_velocity_ned(self, vn: float, ve: float, vd: float) -> None:
        """Velocity setpoint in NED frame [m/s]."""
        vel_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )
        if self._mav is None:
            return
        with self._send_lock:
            self._mav.mav.set_position_target_local_ned_send(
                self._boot_ms(),
                self._mav.target_system,
                self._mav.target_component,
                _FRAME_NED,
                vel_mask,
                0.0, 0.0, 0.0,
                vn, ve, vd,
                0.0, 0.0, 0.0,
                0.0, 0.0,
            )
        self._log_cmd("SET_POSITION_TARGET_LOCAL_NED", {"vn": vn, "ve": ve, "vd": vd})

    def send_motors(self, fl: float, fr: float, bl: float, br: float) -> None:
        """Direct per-motor commands, normalised 0–1."""
        if self._mav is None:
            return
        with self._send_lock:
            self._mav.mav.set_actuator_control_target_send(
                int(time.time() * 1e6),
                0,  # group_mlx — must precede the target ids (fixed in client v4)
                self._mav.target_system,
                self._mav.target_component,
                [fl, fr, bl, br, 0.0, 0.0, 0.0, 0.0],
            )
        self._log_cmd("SET_ACTUATOR_CONTROL_TARGET", {"fl": fl, "fr": fr, "bl": bl, "br": br})

    # ---- internals --------------------------------------------------------

    def _boot_ms(self) -> int:
        return int((time.monotonic() - self._t_start) * 1000)

    def _command_long(self, command: int, p1: float = 0.0, p2: float = 0.0,
                      p3: float = 0.0, p4: float = 0.0, p5: float = 0.0,
                      p6: float = 0.0, p7: float = 0.0) -> None:
        if self._mav is None:
            return
        with self._send_lock:
            self._mav.mav.command_long_send(
                self._mav.target_system,
                self._mav.target_component,
                command, 0,
                p1, p2, p3, p4, p5, p6, p7,
            )

    def _log_cmd(self, cmd: str, fields: dict) -> None:
        if self._commands_writer is None:
            return
        try:
            self._commands_writer.write({
                "t_us": int(time.time() * 1e6),
                "cmd": cmd,
                "fields": fields,
            })
        except Exception:
            pass

    def _hb_loop(self) -> None:
        period = 1.0 / max(self._heartbeat_hz, 0.5)
        while not self._stop.is_set():
            if self._mav is not None:
                try:
                    with self._send_lock:
                        self._mav.mav.heartbeat_send(_HB_TYPE, _HB_AUTOPILOT, 0, 0, 0)
                except Exception as e:
                    log.debug("heartbeat send failed: %s", e)
            self._stop.wait(period)

    def _ts_loop(self) -> None:
        period = 1.0 / _TIMESYNC_HZ
        while not self._stop.is_set():
            if self._mav is not None:
                try:
                    with self._send_lock:
                        self._mav.mav.timesync_send(int(time.time_ns()), 0)
                except Exception as e:
                    log.debug("timesync send failed: %s", e)
            self._stop.wait(period)

    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            try:
                msg = self._mav.recv_match(blocking=True, timeout=_RX_TIMEOUT)
            except Exception as e:
                if self._stop.is_set():
                    break  # socket closed during shutdown — expected, not an error
                log.warning("recv failed: %s", e)
                self._stop.wait(0.1)
                continue
            if msg is not None:
                self._handle(msg)

    def _handle(self, msg: Any) -> None:
        mtype = msg.get_type()
        if mtype == "BAD_DATA":
            return

        now_us = int(time.time() * 1e6)
        self._counts[mtype] += 1
        self._rx_times[mtype].append(time.monotonic())

        if mtype == "HEARTBEAT":
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self._store.update_heartbeat(now_us, armed)

        elif mtype == "ATTITUDE":
            self._store.update_attitude(
                now_us,
                msg.roll, msg.pitch, msg.yaw,
                msg.rollspeed, msg.pitchspeed, msg.yawspeed,
                msg.time_boot_ms,
            )

        elif mtype == "LOCAL_POSITION_NED":
            self._store.update_local_position(
                now_us,
                msg.x, msg.y, msg.z,
                msg.vx, msg.vy, msg.vz,
                msg.time_boot_ms,
            )

        elif mtype == "ODOMETRY":
            q = tuple(msg.q) if msg.q is not None else None
            self._store.update_odometry(
                now_us,
                msg.x, msg.y, msg.z,
                msg.vx, msg.vy, msg.vz,
                q,  # type: ignore[arg-type]
            )

        elif mtype == "HIGHRES_IMU":
            self._store.update_imu(
                now_us,
                msg.xacc, msg.yacc, msg.zacc,
                msg.xgyro, msg.ygyro, msg.zgyro,
            )

        elif mtype == "ACTUATOR_OUTPUT_STATUS":
            a = msg.actuator
            self._store.update_motor_rpms(a[0], a[1], a[2], a[3])

        elif mtype == "ENCAPSULATED_DATA":
            self._handle_encapsulated(msg)

        elif mtype == "DATA_TRANSMISSION_HANDSHAKE":
            tid = msg.width
            self._track_chunks[tid] = {}
            self._track_expected[tid] = msg.packets

        elif mtype == "COLLISION":
            # Ground scrapes emit threat-1 collisions at command rate (observed
            # 2026-07-25) — rate-limit the INFO log so it cannot drown a session.
            now_mono = time.monotonic()
            if now_mono - self._last_collision_log_t >= 1.0:
                log.info("collision id=%s threat=%s impulse=%.3f kg·m/s",
                         msg.id, msg.threat_level, msg.horizontal_minimum_delta)
                self._last_collision_log_t = now_mono
            else:
                log.debug("collision id=%s threat=%s impulse=%.3f kg·m/s",
                          msg.id, msg.threat_level, msg.horizontal_minimum_delta)
            if self._on_collision is not None:
                try:
                    self._on_collision(msg.id, msg.threat_level,
                                       msg.horizontal_minimum_delta)
                except Exception:
                    log.exception("on_collision callback raised")

        if self._telemetry_writer is not None:
            try:
                self._telemetry_writer.write({
                    "t_us": now_us,
                    "type": mtype,
                    "msg": msg.to_dict(),
                })
            except Exception:
                pass

    def _handle_encapsulated(self, msg: Any) -> None:
        raw = bytes(msg.data)
        if not raw:
            return
        if raw[0] == _ENCAPSULATED_RACE_STATUS_ID:
            self._parse_race_status(raw)
        elif raw[0] == _ENCAPSULATED_TRACK_INFO_ID:
            self._handle_track_chunk(msg, raw)

    def _parse_race_status(self, raw: bytes) -> None:
        try:
            _, sim_ms, start_ms, finish_ns, active_gate, last_gate = \
                struct.unpack_from("<BQqqIq", raw)
            self._store.update_race_status(RaceStatus(
                sim_boot_time_ms=sim_ms,
                race_start_boot_time_ms=start_ms,
                race_finish_time_ns=finish_ns,
                active_gate_index=active_gate,
                last_gate_race_time=last_gate,
            ))
        except struct.error as e:
            log.warning("race status parse error: %s", e)

    def _handle_track_chunk(self, msg: Any, raw: bytes) -> None:
        try:
            _, tid = struct.unpack_from("<BH", raw)
        except struct.error:
            return
        if tid not in self._track_expected:
            return
        self._track_chunks[tid][msg.seqnr] = raw[3:]
        expected = self._track_expected[tid]
        if len(self._track_chunks[tid]) == expected:
            full = b"".join(self._track_chunks[tid][i] for i in range(expected))
            del self._track_chunks[tid], self._track_expected[tid]
            self._parse_track_data(full)

    def _parse_track_data(self, payload: bytes) -> None:
        try:
            (num_gates,) = struct.unpack_from("<H", payload)
            payload = payload[2:]
            gates: list[GateInfo] = []
            for _ in range(num_gates):
                gid, nx, ny, nz, qw, qx, qy, qz, w, h = struct.unpack_from(
                    "<Hfffffffff", payload
                )
                payload = payload[38:]
                gates.append(GateInfo(
                    gate_id=gid,
                    position_ned=(nx, ny, nz),
                    orientation_ned=(qw, qx, qy, qz),
                    width=w,
                    height=h,
                ))
            self._store.update_track_gates(tuple(gates))
            # The sim retransmits track data continuously; only log a change.
            if len(gates) != self._last_track_count:
                log.info("track data: %d gates received", len(gates))
                self._last_track_count = len(gates)
            else:
                log.debug("track data: %d gates received (unchanged)", len(gates))
        except struct.error as e:
            log.warning("track data parse error: %s", e)
