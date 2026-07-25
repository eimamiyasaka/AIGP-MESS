"""Ground-truth & connectivity probe for the AIGP sim (VQ1 Phase 0).

Re-measures `AIGP_VQ1_3390` after the updates that disabled attitude/position/odometry
telemetry, nulled the gate map, and changed the send path (motor arg order, rad/s
extension bit). Connects a MAVLinkBridge (and, for the camera check, a VisionBridge)
to the sim — real or fake_sim — and reports the facts the rest of the VQ1 stack bets on:

  --observe        (default) surviving telemetry rates, absent streams, gate count /
                   nulled poses, race status, collisions, and the FPV camera —
                   including unique-frame_id cadence and an optional saved frame
                   corpus (--save-frames).
  --control-check  arm and characterise control authority: velocity setpoint,
                   self-stabilisation dwells, hover-thrust sweep, per-axis rate
                   calibration, the 3390 rad/s extension-bit A/B, and motors.
  --advance-check  drive gently forward and watch how active_gate_index advances.
  --reset-check    capture race status, send MAVLINK_CMD_SIM_RESET, and report
                   what changes over the next 10 s (index, start time, arm state).

This is instrumentation only: no physics, no perception, no flying the full course.
Paste the output into docs/sim_findings.md.

Usage:
    uv run python tools/probe.py                          # observe via config/default.toml
    uv run python tools/probe.py --duration 60 --save-frames runs/corpus_3390
    uv run python tools/probe.py --control-check
    uv run python tools/probe.py --advance-check
    uv run python tools/probe.py --reset-check
"""

from __future__ import annotations

import argparse
import logging
import math
import sys
import threading
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from aigp.comms.mavlink_bridge import MAVLinkBridge  # noqa: E402
from aigp.comms.vision_bridge import VisionBridge  # noqa: E402
from aigp.settings import Config, load_config  # noqa: E402
from aigp.state.vehicle_state import VehicleState  # noqa: E402

# Streams the old sim sent that the VQ-style sim disables. The probe asserts absence.
_DISABLED_STREAMS = ("ATTITUDE", "LOCAL_POSITION_NED", "ODOMETRY")

_G = 9.81  # expected |specific force| at rest and in steady hover [m/s^2]


def _fmt_vec(v: tuple[float, ...] | None, nd: int = 2) -> str:
    if v is None:
        return "None"
    return "(" + ", ".join(f"{x:.{nd}f}" for x in v) + ")"


def _mean_vec(vs: list[tuple[float, float, float]]) -> tuple[float, float, float] | None:
    if not vs:
        return None
    n = len(vs)
    return (sum(v[0] for v in vs) / n, sum(v[1] for v in vs) / n, sum(v[2] for v in vs) / n)


def _mag(v: tuple[float, float, float] | None) -> float:
    if v is None:
        return 0.0
    return (v[0] ** 2 + v[1] ** 2 + v[2] ** 2) ** 0.5


class _FrameCounter:
    """Thread-safe sink for VisionBridge frames.

    Counts total decodes AND distinct frame_ids (resolves the "~500 fps" question:
    unique ≈ 30/s means we decode duplicates; unique ≈ 500/s means the stream is
    genuinely uncapped). Optionally saves a de-duplicated, time-subsampled corpus.
    """

    def __init__(self, save_dir: Path | None = None, save_period_s: float = 0.5) -> None:
        self._lock = threading.Lock()
        self.count = 0
        self.duplicates = 0
        self.saved = 0
        self.unique_ids: set[int] = set()
        self.min_id: int | None = None
        self.max_id: int | None = None
        self.last_shape: tuple[int, ...] | None = None
        self.first_t: float | None = None
        self.last_t: float | None = None
        self._save_dir = save_dir
        self._save_period_s = save_period_s
        self._last_save_t = 0.0
        if save_dir is not None:
            save_dir.mkdir(parents=True, exist_ok=True)

    def on_frame(self, frame_id: int, image, sim_time_ns: int) -> None:
        save_path: Path | None = None
        with self._lock:
            now = time.monotonic()
            if self.first_t is None:
                self.first_t = now
            self.last_t = now
            self.count += 1
            self.last_shape = tuple(image.shape)
            if frame_id in self.unique_ids:
                self.duplicates += 1
            else:
                self.unique_ids.add(frame_id)
                self.min_id = frame_id if self.min_id is None else min(self.min_id, frame_id)
                self.max_id = frame_id if self.max_id is None else max(self.max_id, frame_id)
                if (self._save_dir is not None
                        and now - self._last_save_t >= self._save_period_s):
                    self._last_save_t = now
                    save_path = self._save_dir / f"frame_{frame_id:08d}_{sim_time_ns}.jpg"
        if save_path is not None:
            cv2.imwrite(str(save_path), image)
            with self._lock:
                self.saved += 1

    def stats(self) -> dict:
        with self._lock:
            window = 0.0
            if self.first_t is not None and self.last_t is not None:
                window = self.last_t - self.first_t
            unique = len(self.unique_ids)
            total_fps = (self.count - 1) / window if window > 0 and self.count >= 2 else 0.0
            unique_fps = (unique - 1) / window if window > 0 and unique >= 2 else 0.0
            span = (self.max_id - self.min_id + 1) if unique else 0
            return {
                "total": self.count,
                "total_fps": total_fps,
                "unique": unique,
                "unique_fps": unique_fps,
                "duplicates": self.duplicates,
                "min_id": self.min_id,
                "max_id": self.max_id,
                "id_gaps": span - unique,
                "saved": self.saved,
                "shape": self.last_shape,
            }


def _print_camera(counter: _FrameCounter) -> None:
    s = counter.stats()
    print(f"  camera: total={s['total']} ({s['total_fps']:.1f} fps)  "
          f"unique={s['unique']} ({s['unique_fps']:.1f} fps)  "
          f"duplicates={s['duplicates']}  resolution={s['shape']}")
    print(f"          frame_id min={s['min_id']} max={s['max_id']} "
          f"id_gaps={s['id_gaps']}  saved={s['saved']}")


class _CollisionLog:
    """Records COLLISION events with the active_gate_index sampled at event time.

    Note: race status arrives at only ~4 Hz, so the index sampled here is
    "just before/at" the event; watch the next race-status prints for a rewind.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.events: list[dict] = []
        self.bridge: MAVLinkBridge | None = None  # set after the bridge is created

    def on_collision(self, collision_id: int, threat_level: int, impulse: float) -> None:
        idx = None
        if self.bridge is not None:
            idx = self.bridge.latest().race_status.active_gate_index
        with self._lock:
            self.events.append({
                "t": time.monotonic(),
                "id": collision_id,  # 1001 = gate, 1002 = environment
                "threat_level": threat_level,
                "impulse": impulse,
                "gate_index_at_event": idx,
            })

    def report(self, bridge: MAVLinkBridge) -> None:
        with self._lock:
            events = list(self.events)
        print(f"  collision events: {len(events)}")
        for e in events:
            kind = {1001: "gate", 1002: "environment"}.get(e["id"], "?")
            print(f"    t={e['t']:.1f} id={e['id']} ({kind}) threat={e['threat_level']} "
                  f"impulse={e['impulse']:.3f} kg·m/s  "
                  f"gate_index_at_event={e['gate_index_at_event']}")
        if events:
            print(f"    active_gate_index now: "
                  f"{bridge.latest().race_status.active_gate_index} "
                  f"(compare with gate_index_at_event for a rewind)")


def _print_rates(bridge: MAVLinkBridge) -> None:
    m = bridge.metrics()
    print(f"  uptime: {m['uptime_s']:.1f}s")
    print("  message rates (Hz) / counts:")
    rates: dict[str, float] = m["rates_hz"]
    counts: dict[str, int] = m["counts"]
    for mtype in sorted(counts):
        print(f"    {mtype:32s} {rates.get(mtype, 0.0):7.1f} Hz   n={counts[mtype]}")
    if not counts:
        print("    (no messages received yet)")
    present = [s for s in _DISABLED_STREAMS if s in counts]
    if present:
        print(f"  pose telemetry arriving (absent on 3379, observed back on 3390): {present}")
    else:
        print(f"  pose telemetry absent (as on 3379): {', '.join(_DISABLED_STREAMS)}")


def _print_gates(state: VehicleState) -> None:
    gates = state.track_gates
    print(f"  track header: {len(gates)} gate(s)")
    nulled = all(
        g.position_ned == (0.0, 0.0, 0.0) and g.width == 0.0 and g.height == 0.0
        for g in gates
    )
    if gates:
        print(f"  per-gate poses nulled: {nulled} "
              f"(VQ-style sim nulls positions/orientations/dimensions)")
        for g in gates:
            print(f"    id={g.gate_id:3d}  pos_ned={_fmt_vec(g.position_ned)}  "
                  f"quat={_fmt_vec(g.orientation_ned, 3)}  w={g.width:.2f} h={g.height:.2f}")


def _print_race(state: VehicleState) -> None:
    rs = state.race_status
    print(
        f"  race_status: active_gate={rs.active_gate_index} "
        f"last_gate_race_time={rs.last_gate_race_time} "
        f"is_active={rs.is_active} is_finished={rs.is_finished} "
        f"(start_ms={rs.race_start_boot_time_ms} finish_ns={rs.race_finish_time_ns})"
    )


def _print_imu(state: VehicleState) -> None:
    print(f"  imu_accel={_fmt_vec(state.imu_accel)}  imu_gyro={_fmt_vec(state.imu_gyro, 3)}  "
          f"motor_rpms={_fmt_vec(state.motor_rpms)}")


def _print_pose(state: VehicleState) -> None:
    """Print attitude/position/odometry if present. These were absent in the
    3379 probing but were observed arriving on 3390 (2026-07-25) — capture the
    actual values so we can e.g. cross-check the tilted rest accelerometer."""
    if state.attitude_rpy is not None:
        print(f"  attitude_rpy={_fmt_vec(state.attitude_rpy, 3)} rad  "
              f"angular_velocity={_fmt_vec(state.angular_velocity, 3)}")
    if state.position_ned is not None:
        print(f"  position_ned={_fmt_vec(state.position_ned)}  "
              f"velocity_ned={_fmt_vec(state.velocity_ned)}")
    if state.odom_position is not None:
        print(f"  odom_position={_fmt_vec(state.odom_position)}  "
              f"odom_velocity={_fmt_vec(state.odom_velocity)}  "
              f"odom_quat={_fmt_vec(state.odom_orientation, 3)}")


def observe(bridge: MAVLinkBridge, cfg: Config, duration: float,
            collisions: _CollisionLog, save_dir: Path | None) -> None:
    print(f"=== OBSERVE ({duration:.0f}s) ===")
    if save_dir is not None:
        print(f"  saving de-duplicated frames (~2/s) to {save_dir}")
    counter = _FrameCounter(save_dir=save_dir)
    with VisionBridge(counter.on_frame, host=cfg.vision.host, port=cfg.vision.port):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            state = bridge.latest()
            print(f"\n[t={time.monotonic():.1f}] armed={state.armed}")
            _print_rates(bridge)
            _print_imu(state)
            _print_pose(state)
            _print_gates(state)
            _print_race(state)
            _print_camera(counter)
            print(f"  collisions seen: {len(collisions.events)}")
            time.sleep(3.0)
    print("\n  final camera stats:")
    _print_camera(counter)
    collisions.report(bridge)
    print("=== OBSERVE done ===")


def _stream(bridge: MAVLinkBridge, send, seconds: float, hz: float = 20.0) -> None:
    period = 1.0 / hz
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        send()
        time.sleep(period)


def _stream_sample(bridge: MAVLinkBridge, send, seconds: float,
                   hz: float = 20.0, settle_frac: float = 0.5) -> dict:
    """Stream send() at hz for seconds; sample the IMU after settle_frac of the
    window has elapsed. Returns mean accel/gyro and the peak |gyro| component."""
    period = 1.0 / hz
    start = time.monotonic()
    deadline = start + seconds
    t_sample = start + seconds * settle_frac
    accels: list[tuple[float, float, float]] = []
    gyros: list[tuple[float, float, float]] = []
    gyro_peak = 0.0
    while time.monotonic() < deadline:
        send()
        s = bridge.latest()
        if time.monotonic() >= t_sample and s.imu_accel is not None and s.imu_gyro is not None:
            accels.append(s.imu_accel)
            gyros.append(s.imu_gyro)
            gyro_peak = max(gyro_peak, max(abs(x) for x in s.imu_gyro))
        time.sleep(period)
    return {"accel": _mean_vec(accels), "gyro": _mean_vec(gyros), "gyro_peak": gyro_peak}


def _settle(bridge: MAVLinkBridge, seconds: float = 3.0) -> None:
    _stream(bridge, lambda: bridge.send_velocity_ned(0.0, 0.0, 0.0), seconds)


def _forward_ned(bridge: MAVLinkBridge, speed: float = 1.0) -> tuple[float, float]:
    """Horizontal NED velocity along the drone's current nose direction.

    On the 3390 start pad the drone faces yaw ≈ -pi (south), so a hardcoded
    "north" command would fly it backwards, away from the course. Falls back
    to north if attitude telemetry is unavailable.
    """
    att = bridge.latest().attitude_rpy
    if att is None:
        return (speed, 0.0)
    yaw = att[2]
    return (speed * math.cos(yaw), speed * math.sin(yaw))


def _wait_race_active(bridge: MAVLinkBridge, timeout: float = 15.0) -> None:
    print("  waiting for race_status.is_active before motion commands ...")
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if bridge.latest().race_status.is_active:
            break
        time.sleep(0.1)
    if not bridge.latest().race_status.is_active:
        print(f"  WARNING: race did not become active within {timeout:.0f}s; continuing anyway")
    else:
        print("  race is active; waiting 3s before starting checks")
        time.sleep(3.0)


def control_check(bridge: MAVLinkBridge, collisions: _CollisionLog,
                  hover_thrust_override: float | None = None) -> None:
    print("=== CONTROL CHECK ===")
    print("  No position/attitude telemetry — response is judged from the IMU,")
    print("  active_gate_index, and (on the real sim) the camera / sim window.")
    print("  If a section ends with the drone tumbled or displaced, run --reset-check")
    print("  and repeat that section: results from a bad initial condition are worthless.\n")
    bridge.arm()
    time.sleep(1.0)
    print(f"  armed={bridge.latest().armed}")
    _wait_race_active(bridge)

    # -- 1. velocity setpoint ------------------------------------------------
    vn, ve = _forward_ned(bridge, 1.0)
    print(f"\n-- [1/7] velocity setpoint: 1 m/s along current nose direction "
          f"(vn={vn:.2f}, ve={ve:.2f}) for 4 s")
    _print_pose(bridge.latest())
    r = _stream_sample(bridge, lambda: bridge.send_velocity_ned(vn, ve, 0.0), 4.0)
    print(f"  mean accel={_fmt_vec(r['accel'])} mean gyro={_fmt_vec(r['gyro'], 3)} "
          f"gyro_peak={r['gyro_peak']:.3f}")
    _print_pose(bridge.latest())
    _settle(bridge)

    # -- 2. zero-velocity dwell ----------------------------------------------
    print("\n-- [2/7] self-stabilisation dwell: zero velocity for 10 s")
    print("  (does gyro stay near zero, or drift/oscillate? watch the sim window too)")
    r = _stream_sample(bridge, lambda: bridge.send_velocity_ned(0.0, 0.0, 0.0),
                       10.0, settle_frac=0.0)
    print(f"  mean accel={_fmt_vec(r['accel'])} mean gyro={_fmt_vec(r['gyro'], 3)} "
          f"gyro_peak={r['gyro_peak']:.3f}")
    _print_pose(bridge.latest())

    # -- 3. hover-thrust sweep -----------------------------------------------
    print("\n-- [3/7] hover-thrust sweep: zero rates (rad/s mask), thrust 0.30 -> 0.70")
    best_thrust: float | None = None
    best_err = float("inf")
    for i in range(9):
        thrust = 0.30 + 0.05 * i
        r = _stream_sample(bridge, lambda t=thrust: bridge.send_rates(0.0, 0.0, 0.0, t), 3.0)
        mag = _mag(r["accel"])
        err = abs(mag - _G)
        pos = bridge.latest().position_ned
        print(f"  thrust={thrust:.2f}  mean accel={_fmt_vec(r['accel'])} |a|={mag:.2f}  "
              f"mean gyro={_fmt_vec(r['gyro'], 3)}  pos_ned={_fmt_vec(pos)}")
        if r["accel"] is not None and err < best_err:
            best_err = err
            best_thrust = thrust
    hover = hover_thrust_override if hover_thrust_override is not None else best_thrust
    if hover is None:
        hover = 0.5
        print("  WARNING: no IMU samples during sweep; falling back to hover=0.50")
    print(f"  hover thrust estimate: {hover:.2f} "
          f"(|specific force| closest to g={_G}; sanity-check against the sim window —")
    print("   a drone resting on the ground also reads |a|=g, so confirm it actually lifts)")
    _settle(bridge)

    # -- 4. per-axis rate calibration ----------------------------------------
    print("\n-- [4/7] rate calibration: 0.5 rad/s per axis at hover thrust, 3 s each")
    print("  (yaw first — it spins in place, the safe axis to learn sign/axis mapping on)")
    axes = [
        ("yaw",   (0.0, 0.0, 0.5)),
        ("pitch", (0.0, 0.5, 0.0)),
        ("roll",  (0.5, 0.0, 0.0)),
    ]
    for name, (rr, pr, yr) in axes:
        r = _stream_sample(
            bridge,
            lambda rr=rr, pr=pr, yr=yr: bridge.send_rates(rr, pr, yr, hover), 3.0)
        print(f"  {name:5s}: commanded 0.5 rad/s -> mean gyro={_fmt_vec(r['gyro'], 3)} "
              f"(readback ~0.5 on the matching axis means bit 16 is honoured)")
        _print_pose(bridge.latest())
        _settle(bridge)

    # -- 5. rad/s extension bit A/B ------------------------------------------
    print("\n-- [5/7] bit-16 A/B: yaw 0.5 rad/s with type_mask 144 (set) vs 128 (clear)")
    r_set = _stream_sample(
        bridge, lambda: bridge.send_rates(0.0, 0.0, 0.5, hover, rads=True), 3.0)
    _settle(bridge)
    r_clear = _stream_sample(
        bridge, lambda: bridge.send_rates(0.0, 0.0, 0.5, hover, rads=False), 3.0)
    _settle(bridge)
    gz_set = r_set["gyro"][2] if r_set["gyro"] is not None else 0.0
    gz_clear = r_clear["gyro"][2] if r_clear["gyro"] is not None else 0.0
    print(f"  mask=144 (rad/s):  mean gyro={_fmt_vec(r_set['gyro'], 3)}")
    print(f"  mask=128 (legacy): mean gyro={_fmt_vec(r_clear['gyro'], 3)}")
    if abs(gz_set) > 1e-3:
        print(f"  legacy/rads gyro-z ratio: {gz_clear / gz_set:.3f} "
              f"(the legacy scaling factor)")
    else:
        print("  legacy/rads ratio: n/a (no yaw response with bit set)")

    # -- 6. hover dwell on rates ---------------------------------------------
    print("\n-- [6/7] self-stabilisation dwell: hover thrust + zero rates for 10 s")
    r = _stream_sample(
        bridge, lambda: bridge.send_rates(0.0, 0.0, 0.0, hover), 10.0, settle_frac=0.0)
    print(f"  mean accel={_fmt_vec(r['accel'])} mean gyro={_fmt_vec(r['gyro'], 3)} "
          f"gyro_peak={r['gyro_peak']:.3f}")
    _print_pose(bridge.latest())
    _settle(bridge)

    # -- 7. motors -----------------------------------------------------------
    print("\n-- [7/7] motors (send_motors, corrected v4 arg order)")
    print(f"  collective at hover value {hover:.2f} for 3 s ...")
    r = _stream_sample(
        bridge, lambda: bridge.send_motors(hover, hover, hover, hover), 3.0)
    print(f"  mean accel={_fmt_vec(r['accel'])} mean gyro={_fmt_vec(r['gyro'], 3)} "
          f"motor_rpms={_fmt_vec(bridge.latest().motor_rpms)}")
    hi, lo = min(hover + 0.05, 1.0), max(hover - 0.05, 0.0)
    print(f"  differential pair FL/FR={hi:.2f} BL/BR={lo:.2f} for 2 s "
          f"(expect a pitch-axis gyro response if FL/FR are the front motors) ...")
    r = _stream_sample(
        bridge, lambda: bridge.send_motors(hi, hi, lo, lo), 2.0)
    print(f"  mean accel={_fmt_vec(r['accel'])} mean gyro={_fmt_vec(r['gyro'], 3)}")
    _print_pose(bridge.latest())
    _settle(bridge)

    print()
    collisions.report(bridge)
    print("=== CONTROL CHECK done ===")


def advance_check(bridge: MAVLinkBridge, collisions: _CollisionLog) -> None:
    print("=== ADVANCE CHECK ===")
    state = bridge.latest()
    n_gates = len(state.track_gates)
    print(f"  track header reports {n_gates} gate(s); poses are nulled, so we steer blind")
    print("  by driving gently forward and watching the scoring signal.")
    bridge.arm()
    time.sleep(1.0)

    last_idx = state.race_status.active_gate_index
    last_time = state.race_status.last_gate_race_time
    print(f"  start active_gate_index={last_idx} last_gate_race_time={last_time}")

    deadline = time.monotonic() + 25.0
    while time.monotonic() < deadline:
        # Recompute each iteration so we keep following the nose as yaw changes.
        vn, ve = _forward_ned(bridge, 1.0)
        bridge.send_velocity_ned(vn, ve, 0.0)
        rs = bridge.latest().race_status
        if rs.active_gate_index != last_idx or rs.last_gate_race_time != last_time:
            print(f"  [t={time.monotonic():.1f}] active_gate_index {last_idx}->"
                  f"{rs.active_gate_index}  last_gate_race_time {last_time}->"
                  f"{rs.last_gate_race_time}  is_finished={rs.is_finished}")
            last_idx = rs.active_gate_index
            last_time = rs.last_gate_race_time
        if rs.is_finished:
            print("  race finished.")
            break
        time.sleep(0.05)
    collisions.report(bridge)
    print("=== ADVANCE CHECK done ===")


def reset_check(bridge: MAVLinkBridge) -> None:
    print("=== RESET CHECK ===")
    before = bridge.latest()
    print("  before reset:")
    print(f"    armed={before.armed}")
    _print_race(before)
    _print_imu(before)
    _print_pose(before)

    print("  sending MAVLINK_CMD_SIM_RESET (31000), watching for 10 s ...")
    bridge.reset_sim()
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        time.sleep(1.0)
        s = bridge.latest()
        print(f"  [t={time.monotonic():.1f}] armed={s.armed}")
        _print_race(s)
        _print_imu(s)
        _print_pose(s)

    after = bridge.latest()
    b, a = before.race_status, after.race_status
    print("\n  summary (before -> after):")
    print(f"    active_gate_index:       {b.active_gate_index} -> {a.active_gate_index}")
    print(f"    race_start_boot_time_ms: {b.race_start_boot_time_ms} -> "
          f"{a.race_start_boot_time_ms}")
    print(f"    race_finish_time_ns:     {b.race_finish_time_ns} -> {a.race_finish_time_ns}")
    print(f"    armed:                   {before.armed} -> {after.armed} "
          f"(if True -> False, re-arm is required after a reset)")
    print("  (whether the drone visibly re-spawned must be judged from the sim window)")
    print("=== RESET CHECK done ===")


def main() -> int:
    parser = argparse.ArgumentParser(description="AIGP sim ground-truth probe (VQ1 Phase 0)")
    parser.add_argument("--config", type=Path, default=Path("config/default.toml"))
    parser.add_argument("--udp-url", type=str, default=None,
                        help="override config link.udp_url")
    parser.add_argument("--duration", type=float, default=30.0,
                        help="observe duration in seconds")
    parser.add_argument("--save-frames", type=Path, default=None, metavar="DIR",
                        help="observe mode: save de-duplicated frames (~2/s) to DIR")
    parser.add_argument("--control-check", action="store_true",
                        help="arm and characterise control authority (see module docstring)")
    parser.add_argument("--advance-check", action="store_true",
                        help="drive forward and watch active_gate_index")
    parser.add_argument("--reset-check", action="store_true",
                        help="send MAVLINK_CMD_SIM_RESET and report its observed effect")
    parser.add_argument("--hover-thrust", type=float, default=None,
                        help="control-check: skip trusting the sweep and use this value")
    args = parser.parse_args()

    # The bridge logs collisions and track data at INFO; without this they are silent.
    logging.basicConfig(level=logging.INFO,
                        format="%(levelname)s %(name)s: %(message)s")

    cfg = load_config(args.config)
    url = args.udp_url or cfg.link.udp_url
    print(f"connecting: {url}")

    collisions = _CollisionLog()
    with MAVLinkBridge(
        url,
        system_id=cfg.link.system_id,
        component_id=cfg.link.component_id,
        heartbeat_hz=cfg.link.heartbeat_hz,
        on_collision=collisions.on_collision,
    ) as bridge:
        collisions.bridge = bridge
        time.sleep(2.0)  # let some telemetry land before reporting
        if args.control_check:
            control_check(bridge, collisions, hover_thrust_override=args.hover_thrust)
        elif args.advance_check:
            advance_check(bridge, collisions)
        elif args.reset_check:
            reset_check(bridge)
        else:
            observe(bridge, cfg, args.duration, collisions, args.save_frames)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
