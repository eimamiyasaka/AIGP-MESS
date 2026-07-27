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
  --thrust-check   focused hover-thrust bracket: reset, sweep 0.10 -> 0.95 from
                   rest, estimate hover from the airborne IMU specific force,
                   verify with a short dwell, reset. (Session 3 follow-up: the
                   first real flight_check diverged with hover=0.25 while
                   commanding a mean of 0.84 — "hover < 0.30" does not hold.)

This is instrumentation only: no physics, no perception, no flying the full course.
Paste the output into docs/sim_findings.md.

VQ2 (`AIGP_3391`) additions: every airborne check falls back to the IMU
specific-force magnitude when LOCAL_POSITION_NED is absent (the announced VQ2
telemetry budget); `--ignore-pose` forces those fallback paths for offline
testing against fake_sim; `--control-check --save-frames DIR` records every
unique camera frame during the rate pulses (scene motion is the only absolute
rotation-direction reference if the pose streams are gone); and
`--corpus-flight` flies an open-loop takeoff + slow yaw scan + forward pulse
to capture a varied frame corpus.

Usage:
    uv run python tools/probe.py                          # observe via config/default.toml
    uv run python tools/probe.py --duration 60 --save-frames runs/corpus_3391
    uv run python tools/probe.py --control-check --save-frames runs/corpus_3391_pulses
    uv run python tools/probe.py --advance-check
    uv run python tools/probe.py --reset-check
    uv run python tools/probe.py --thrust-check
    uv run python tools/probe.py --corpus-flight --save-frames runs/corpus_3391_flight
"""

from __future__ import annotations

import argparse
import contextlib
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

# --ignore-pose: pretend the pose streams are absent, to exercise the VQ2
# (telemetry-gone) code paths against fake_sim before a live session.
_IGNORE_POSE = False


def _pose_z(state: VehicleState) -> tuple[float, float]:
    """(z, vz) from LOCAL_POSITION_NED; NaN when absent or --ignore-pose is set."""
    z = vz = float("nan")
    if not _IGNORE_POSE:
        if state.position_ned is not None:
            z = state.position_ned[2]
        if state.velocity_ned is not None:
            vz = state.velocity_ned[2]
    return z, vz


def _accel_mag(r: dict) -> float:
    a = r["accel"]
    return math.sqrt(sum(c * c for c in a)) if a is not None else float("nan")


def _airborne(z: float, amag: float, g: float = 9.81) -> bool:
    """Airborne test that survives a missing position stream.

    With z available: left the pad. Without it: while ground-pinned the IMU
    reads ~1 g regardless of thrust; once airborne the specific-force magnitude
    is g*thrust/hover, so a sustained departure from g means flight.
    """
    if math.isfinite(z):
        return z < -0.3
    return math.isfinite(amag) and abs(amag - g) > 0.8


def _fmt_vec(v: tuple[float, ...] | None, nd: int = 2) -> str:
    if v is None:
        return "None"
    return "(" + ", ".join(f"{x:.{nd}f}" for x in v) + ")"


def _mean_vec(vs: list[tuple[float, float, float]]) -> tuple[float, float, float] | None:
    if not vs:
        return None
    n = len(vs)
    return (sum(v[0] for v in vs) / n, sum(v[1] for v in vs) / n, sum(v[2] for v in vs) / n)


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
        print(f"  pose telemetry arriving (present on 3390, GONE on 3391): {present}")
    else:
        print(f"  pose telemetry absent (as measured on 3391): "
              f"{', '.join(_DISABLED_STREAMS)}")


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


def _reset_and_settle(bridge: MAVLinkBridge, wait_s: float = 3.0) -> None:
    """Reset the sim to a clean pad state between experiments.

    Session 2 (2026-07-25) showed resets are cheap and reliable: the timer
    restarts, the drone respawns on the pad still armed, and the gate index
    holds. Isolating every experiment behind a reset prevents the state
    contamination that poisoned the first control-check run.
    """
    bridge.reset_sim()
    time.sleep(wait_s)
    bridge.arm()  # no-op on the real sim (auto-armed); fake_sim needs it after reset
    # A reset restarts a countdown (race_start_boot_time_ms lands ~3.3 s after
    # boot). Moving before it elapses DSQs the run as a false start (observed
    # 2026-07-25) — wait for the start time to pass before any motion command.
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        rs = bridge.latest().race_status
        if rs.race_start_boot_time_ms >= 0 and \
                rs.sim_boot_time_ms >= rs.race_start_boot_time_ms:
            break
        time.sleep(0.1)
    s = bridge.latest()
    rs = s.race_status
    if rs.race_start_boot_time_ms < 0 or rs.sim_boot_time_ms < rs.race_start_boot_time_ms:
        print("  [reset] WARNING: race start time did not elapse within 10 s; "
              "motion now may be a false start")
    print(f"  [reset] armed={s.armed} start_ms={s.race_status.race_start_boot_time_ms} "
          f"sim_ms={s.race_status.sim_boot_time_ms} pos_ned={_fmt_vec(s.position_ned)}")


def _takeoff(bridge: MAVLinkBridge, hover: float, seconds: float = 1.5) -> None:
    """Lift off the pad with rates+thrust so rotation checks run airborne."""
    _stream(bridge, lambda: bridge.send_rates(0.0, 0.0, 0.0, min(hover + 0.10, 1.0)),
            seconds)


def _forward_ned(bridge: MAVLinkBridge, speed: float = 1.0) -> tuple[float, float]:
    """Horizontal NED velocity along the drone's current nose direction.

    On the 3390 start pad the drone faces yaw ≈ -pi (south), so a hardcoded
    "north" command would fly it backwards, away from the course. Falls back
    to north if attitude telemetry is unavailable.
    """
    att = None if _IGNORE_POSE else bridge.latest().attitude_rpy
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


def control_check(bridge: MAVLinkBridge, collisions: _CollisionLog, cfg: Config,
                  hover_thrust_override: float | None = None,
                  save_dir: Path | None = None) -> None:
    print("=== CONTROL CHECK (isolated experiments, fresh reset each) ===")
    print("  Session-2 findings baked in: velocity setpoints run away (a 4 s command")
    print("  left ~30 m/s of undamped momentum), so rates+thrust experiments come first")
    print("  and the velocity/position probes are short final sections. Live pose")
    print("  telemetry is printed as ground truth. Watch the sim window throughout.\n")
    stack = contextlib.ExitStack()
    counter: _FrameCounter | None = None
    if save_dir is not None:
        counter = _FrameCounter(save_dir=save_dir, save_period_s=0.0)
        stack.enter_context(
            VisionBridge(counter.on_frame, host=cfg.vision.host, port=cfg.vision.port))
        print(f"  saving every unique camera frame to {save_dir} (scene motion during")
        print("  the rate pulses is the absolute rotation-direction reference)\n")
    bridge.arm()
    time.sleep(1.0)
    print(f"  armed={bridge.latest().armed}")
    _wait_race_active(bridge)

    # -- 1. fresh state + track data -----------------------------------------
    print("\n-- [1/7] fresh reset: pad state and track data")
    print("  (3390 transmits track data after a reset — are the gate poses real or nulled?)")
    _reset_and_settle(bridge)
    s = bridge.latest()
    _print_pose(s)
    _print_gates(s)

    # -- 2. thrust sweep from rest --------------------------------------------
    liftoff: float | None = None
    if hover_thrust_override is not None:
        print(f"\n-- [2/7] thrust sweep skipped (--hover-thrust "
              f"{hover_thrust_override:.3f} given)")
    else:
        print("\n-- [2/7] thrust sweep from rest: 0.10 -> 0.60, 2 s each, "
              "stop once airborne")
        print("  (ground contact pins the drone until thrust exceeds weight, so the first")
        print("   step that lifts it brackets the hover thrust; without a position stream")
        print("   airborne is judged from |accel| departing from 1 g)")
        for i in range(11):
            thrust = 0.10 + 0.05 * i
            r = _stream_sample(
                bridge, lambda t=thrust: bridge.send_rates(0.0, 0.0, 0.0, t), 2.0)
            s = bridge.latest()
            z, vz = _pose_z(s)
            amag = _accel_mag(r)
            print(f"  thrust={thrust:.2f}  z={z:7.2f}  vz={vz:6.2f}  |accel|={amag:5.2f}  "
                  f"mean accel={_fmt_vec(r['accel'])}")
            if liftoff is None and _airborne(z, amag):
                liftoff = thrust
            if z < -5.0 or (not math.isfinite(z) and liftoff is not None):
                print("  clearly airborne; stopping sweep")
                break
    hover = hover_thrust_override if hover_thrust_override is not None else liftoff
    if hover is None:
        hover = 0.30
        print("  WARNING: no liftoff detected up to 0.60; using fallback hover=0.30")
    elif hover_thrust_override is None:
        print(f"  liftoff at thrust~={liftoff:.2f}; using hover={hover:.2f} "
              "for later sections")

    # -- 3. attitude-hold dwell ------------------------------------------------
    print(f"\n-- [3/7] attitude-hold dwell: takeoff, then zero rates at "
          f"hover={hover:.2f} for 8 s")
    _reset_and_settle(bridge)
    _takeoff(bridge, hover)
    r = _stream_sample(bridge, lambda: bridge.send_rates(0.0, 0.0, 0.0, hover),
                       8.0, settle_frac=0.0)
    print(f"  mean gyro={_fmt_vec(r['gyro'], 3)} gyro_peak={r['gyro_peak']:.3f} "
          f"mean accel={_fmt_vec(r['accel'])}")
    _print_pose(bridge.latest())

    # -- 4. per-axis rate calibration ------------------------------------------
    print("\n-- [4/7] rate calibration: 0.5 rad/s per axis for 2 s, fresh reset each")
    axes = [
        ("yaw",   (0.0, 0.0, 0.5)),
        ("pitch", (0.0, 0.5, 0.0)),
        ("roll",  (0.5, 0.0, 0.0)),
    ]
    for name, (rr, pr, yr) in axes:
        _reset_and_settle(bridge)
        _takeoff(bridge, hover)
        ms0 = bridge.latest().race_status.sim_boot_time_ms
        r = _stream_sample(
            bridge,
            lambda rr=rr, pr=pr, yr=yr: bridge.send_rates(rr, pr, yr, hover), 2.0)
        ms1 = bridge.latest().race_status.sim_boot_time_ms
        print(f"  {name:5s}: commanded 0.5 rad/s -> mean gyro={_fmt_vec(r['gyro'], 3)}  "
              f"mean accel={_fmt_vec(r['accel'])}  sim_ms={ms0}->{ms1}")

    # -- 5. rad/s extension bit A/B --------------------------------------------
    print("\n-- [5/7] bit-16 A/B: yaw 0.5 rad/s with type_mask 144 (set) vs 128 (clear)")
    _reset_and_settle(bridge)
    _takeoff(bridge, hover)
    r_set = _stream_sample(
        bridge, lambda: bridge.send_rates(0.0, 0.0, 0.5, hover, rads=True), 2.0)
    _reset_and_settle(bridge)
    _takeoff(bridge, hover)
    r_clear = _stream_sample(
        bridge, lambda: bridge.send_rates(0.0, 0.0, 0.5, hover, rads=False), 2.0)
    gz_set = r_set["gyro"][2] if r_set["gyro"] is not None else 0.0
    gz_clear = r_clear["gyro"][2] if r_clear["gyro"] is not None else 0.0
    print(f"  mask=144 (rad/s):  mean gyro={_fmt_vec(r_set['gyro'], 3)}")
    print(f"  mask=128 (legacy): mean gyro={_fmt_vec(r_clear['gyro'], 3)}")
    if abs(gz_set) > 1e-3:
        print(f"  legacy/rads gyro-z ratio: {gz_clear / gz_set:.3f} "
              f"(the legacy scaling factor)")
    else:
        print("  legacy/rads ratio: n/a (no yaw response with bit set)")

    # -- 6. motors --------------------------------------------------------------
    print("\n-- [6/7] motors (send_motors, corrected v4 arg order)")
    _reset_and_settle(bridge)
    collective = min(hover + 0.05, 1.0)
    print(f"  collective at {collective:.2f} from rest for 2 s ...")
    r = _stream_sample(
        bridge, lambda c=collective: bridge.send_motors(c, c, c, c), 2.0)
    s = bridge.latest()
    z, _ = _pose_z(s)
    print(f"  z={z:.2f}  |accel|={_accel_mag(r):5.2f}  mean accel={_fmt_vec(r['accel'])} "
          f"motor_rpms={_fmt_vec(s.motor_rpms)}")
    hi, lo = min(collective + 0.05, 1.0), max(collective - 0.05, 0.0)
    print(f"  differential pair FL/FR={hi:.2f} BL/BR={lo:.2f} for 1 s")
    print("  (first run observed pitch rate ~= -3.2 rad/s with the front pair high --")
    print("   record the sign; it tells us the true actuator ordering)")
    r = _stream_sample(bridge, lambda: bridge.send_motors(hi, hi, lo, lo), 1.0)
    print(f"  mean gyro={_fmt_vec(r['gyro'], 3)}  mean accel={_fmt_vec(r['accel'])}")

    # -- 7. velocity + position setpoints (velocity known broken) ---------------
    print("\n-- [7/7] velocity / position setpoint probes (short, last — they run away)")
    _reset_and_settle(bridge)
    vn, ve = _forward_ned(bridge, 1.0)
    print(f"  velocity 1 m/s nose-forward (vn={vn:.2f}, ve={ve:.2f}) for 2 s ...")
    _stream(bridge, lambda: bridge.send_velocity_ned(vn, ve, 0.0), 2.0)
    _print_pose(bridge.latest())
    _reset_and_settle(bridge)
    print("  position setpoint: 3 m nose-forward at 1.5 m altitude for 4 s ...")
    s = bridge.latest()
    if not _IGNORE_POSE and s.position_ned is not None and s.attitude_rpy is not None:
        yaw = s.attitude_rpy[2]
        tx = s.position_ned[0] + 3.0 * math.cos(yaw)
        ty = s.position_ned[1] + 3.0 * math.sin(yaw)
        _stream(bridge, lambda: bridge.send_position_ned(tx, ty, -1.5, yaw=yaw), 4.0)
        print(f"  target=({tx:.2f}, {ty:.2f}, -1.50)")
        _print_pose(bridge.latest())
    else:
        print("  skipped: no position/attitude telemetry to build a target from")

    # Leave the sim in a clean state.
    _reset_and_settle(bridge)

    stack.close()
    if counter is not None:
        print()
        _print_camera(counter)
    print()
    collisions.report(bridge)
    print("=== CONTROL CHECK done ===")


def advance_check(bridge: MAVLinkBridge, collisions: _CollisionLog) -> None:
    print("=== ADVANCE CHECK ===")
    print("  WARNING: this mode drives with velocity setpoints, which Session 2 showed")
    print("  the 3390 sim does NOT track (runaway acceleration). Do not run it against")
    print("  the real sim until it is reworked around the setpoint type that works.")
    state = bridge.latest()
    n_gates = len(state.track_gates)
    print(f"  track header reports {n_gates} gate(s).")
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
    print("  track data after reset (3390 retransmitted it; 3391 sends NONE):")
    _print_gates(after)
    print("  (whether the drone visibly re-spawned must be judged from the sim window)")
    print("=== RESET CHECK done ===")


def thrust_check(bridge: MAVLinkBridge) -> None:
    """Focused hover-thrust bracket (Session 3 follow-up, 2026-07-27).

    The first real-sim flight_check session diverged violently with the assumed
    hover constant 0.25: the controller commanded a MEAN thrust of 0.84 while
    failing to hold altitude. That contradicts Session 2b's "liftoff at the
    0.30 sweep step" note and matches Session 2's thrust-0.70 -> 0.95 g dwell.
    This mode measures the scale cleanly and cheaply:

      1. reset, wait out the countdown (false-start safe);
      2. sweep thrust 0.10 -> 0.95 (0.05 steps, 2 s each, zero rates). While
         ground-pinned the IMU reads ~1 g regardless; once airborne the
         specific-force magnitude gives the scale directly:
         |accel| = g * thrust / hover  =>  hover = thrust * g / |accel|;
      3. 4 s verification dwell at the estimate (|accel| should read ~9.81);
      4. reset, leaving the sim clean.

    Paste the output into docs/sim_findings.md §3, then update
    [control].hover_thrust (plus [fake_sim].hover_thrust and the code/test
    defaults so the offline suite stays consistent).
    """
    g = 9.81
    print("=== THRUST CHECK (hover bracket from rest) ===")
    bridge.arm()
    _wait_race_active(bridge)
    _reset_and_settle(bridge)

    estimates: list[tuple[float, float]] = []  # (commanded thrust, hover estimate)
    liftoff: float | None = None
    for i in range(18):
        thrust = 0.10 + 0.05 * i
        r = _stream_sample(bridge, lambda t=thrust: bridge.send_rates(0.0, 0.0, 0.0, t), 2.0)
        s = bridge.latest()
        z, vz = _pose_z(s)
        amag = _accel_mag(r)
        line = f"  thrust={thrust:.2f}  z={z:7.2f}  vz={vz:6.2f}  |accel|={amag:5.2f}"
        if _airborne(z, amag, g) and math.isfinite(amag) and amag > 1.0:
            liftoff = liftoff if liftoff is not None else thrust
            estimates.append((thrust, thrust * g / amag))
            line += f"  -> hover ~= {estimates[-1][1]:.3f}"
        print(line)
        if len(estimates) >= 2 or z < -8.0:
            break

    if not estimates:
        print("\n  NO LIFTOFF up to the last step — thrust scaling matches NO prior "
              "session; paste this into sim_findings and re-probe from scratch.")
        _reset_and_settle(bridge)
        return

    hover = estimates[-1][1]
    print(f"\n  liftoff at thrust~={liftoff:.2f}; hover estimate(s): "
          + ", ".join(f"{h:.3f} (from step {t:.2f})" for t, h in estimates))
    print(f"  verification dwell: 4 s at thrust={hover:.3f} "
          "(airborne |accel| should read ~9.81; the pad tilt is held, so expect "
          "a slow -x drift)")
    r = _stream_sample(bridge, lambda: bridge.send_rates(0.0, 0.0, 0.0, hover), 4.0)
    amag = _accel_mag(r)
    _, vz = _pose_z(bridge.latest())
    print(f"  dwell: |accel|={amag:5.2f} (target 9.81)  vz={vz:6.2f}  "
          f"gyro_peak={r['gyro_peak']:.3f}")
    if math.isfinite(amag) and amag > 1.0:
        print(f"  refined hover estimate: {hover * g / amag:.3f}")
    print("\n  -> set [control].hover_thrust to the refined estimate "
          "(and mirror it in [fake_sim].hover_thrust + code defaults)")
    _reset_and_settle(bridge)
    print("=== THRUST CHECK done ===")


def corpus_flight(bridge: MAVLinkBridge, cfg: Config, save_dir: Path,
                  hover: float) -> None:
    """Open-loop flight that captures a varied frame corpus (VQ2 Phase 0).

    Reset -> countdown-safe wait -> takeoff -> short hover -> slow ~360 deg yaw
    scan (gates at every bearing) -> gentle forward pulse + cruise (approach /
    motion-blur views) -> reset. Every unique frame is saved. No feedback is
    used, so the pad-tilt drift is uncorrected — drift and even an end-of-run
    crash are acceptable in Training; the closing reset cleans up. Phase
    markers print sim_boot_time_ms so frames (named with sim_time_ns) can be
    binned by flight phase offline.
    """
    print(f"=== CORPUS FLIGHT (open-loop, hover={hover:.3f}) ===")
    counter = _FrameCounter(save_dir=save_dir, save_period_s=0.0)
    bridge.arm()
    _wait_race_active(bridge)

    def ms() -> int:
        return bridge.latest().race_status.sim_boot_time_ms

    with VisionBridge(counter.on_frame, host=cfg.vision.host, port=cfg.vision.port):
        _reset_and_settle(bridge)
        print(f"  [phase] takeoff            sim_ms={ms()}")
        _takeoff(bridge, hover, seconds=2.0)
        print(f"  [phase] hover              sim_ms={ms()}")
        _stream(bridge, lambda: bridge.send_rates(0.0, 0.0, 0.0, hover), 1.5)
        print(f"  [phase] yaw scan start     sim_ms={ms()}")
        _stream(bridge, lambda: bridge.send_rates(0.0, 0.0, 0.5, hover), 14.0)
        print(f"  [phase] forward pulse      sim_ms={ms()}")
        _stream(bridge, lambda: bridge.send_rates(0.0, 0.4, 0.0, hover), 0.6)
        print(f"  [phase] forward cruise     sim_ms={ms()}")
        _stream(bridge, lambda: bridge.send_rates(0.0, 0.0, 0.0, hover), 3.0)
        print(f"  [phase] counter pulse      sim_ms={ms()}")
        _stream(bridge, lambda: bridge.send_rates(0.0, -0.4, 0.0, hover), 0.6)
        _stream(bridge, lambda: bridge.send_rates(0.0, 0.0, 0.0, hover), 1.5)
        print(f"  [phase] done               sim_ms={ms()}")
        _reset_and_settle(bridge)
    _print_camera(counter)
    print("=== CORPUS FLIGHT done ===")


def main() -> int:
    parser = argparse.ArgumentParser(description="AIGP sim ground-truth probe (VQ1 Phase 0)")
    parser.add_argument("--config", type=Path, default=Path("config/default.toml"))
    parser.add_argument("--udp-url", type=str, default=None,
                        help="override config link.udp_url")
    parser.add_argument("--duration", type=float, default=30.0,
                        help="observe duration in seconds")
    parser.add_argument("--save-frames", type=Path, default=None, metavar="DIR",
                        help="observe: save de-duplicated frames (~2/s) to DIR; "
                             "control-check/corpus-flight: save every unique frame")
    parser.add_argument("--control-check", action="store_true",
                        help="arm and characterise control authority (see module docstring)")
    parser.add_argument("--advance-check", action="store_true",
                        help="drive forward and watch active_gate_index")
    parser.add_argument("--reset-check", action="store_true",
                        help="send MAVLINK_CMD_SIM_RESET and report its observed effect")
    parser.add_argument("--thrust-check", action="store_true",
                        help="focused hover-thrust bracket (sweep 0.10-0.95 + dwell)")
    parser.add_argument("--corpus-flight", action="store_true",
                        help="open-loop takeoff + yaw scan + forward pulse, saving every "
                             "unique frame to --save-frames DIR")
    parser.add_argument("--hover-thrust", type=float, default=None,
                        help="control-check: skip the sweep and use this value; "
                             "corpus-flight: hover constant (default 0.266, the VQ1 "
                             "measured value)")
    parser.add_argument("--ignore-pose", action="store_true",
                        help="pretend ATTITUDE/LOCAL_POSITION_NED are absent, to test "
                             "the VQ2 fallback paths against fake_sim")
    args = parser.parse_args()

    if args.ignore_pose:
        global _IGNORE_POSE
        _IGNORE_POSE = True

    # A cp1252 console (or pipe) dies on any stray non-ASCII in probe output —
    # observed killing a control-check mid-session. Degrade instead of crashing.
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="replace")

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
            control_check(bridge, collisions, cfg,
                          hover_thrust_override=args.hover_thrust,
                          save_dir=args.save_frames)
        elif args.thrust_check:
            thrust_check(bridge)
        elif args.corpus_flight:
            if args.save_frames is None:
                print("--corpus-flight requires --save-frames DIR")
                return 2
            corpus_flight(bridge, cfg, args.save_frames,
                          hover=args.hover_thrust if args.hover_thrust is not None
                          else 0.266)
        elif args.advance_check:
            advance_check(bridge, collisions)
        elif args.reset_check:
            reset_check(bridge)
        else:
            observe(bridge, cfg, args.duration, collisions, args.save_frames)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
