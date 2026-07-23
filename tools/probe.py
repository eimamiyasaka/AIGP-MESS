"""Ground-truth & connectivity probe for the AIGP sim (VQ1 Phase 0).

Re-measures `AIGP_3379` after the update that disabled attitude/position/odometry
telemetry and nulled the gate map. Connects a MAVLinkBridge (and, for the camera
check, a VisionBridge) to the sim — real or fake_sim — and reports the facts the rest
of the VQ1 stack now bets on:

  --observe        (default) surviving telemetry rates, absent streams, gate count /
                   nulled poses, race status, collisions, and the FPV camera.
  --control-check  arm and try each setpoint type (velocity / attitude-rates / motors);
                   report whether the IMU and active_gate_index respond. Self-stabilise
                   and true motion must be eyeballed on the real sim's camera.
  --advance-check  drive gently forward and watch how active_gate_index advances.

This is instrumentation only: no physics, no perception, no flying the full course.
Paste the output into docs/sim_findings.md.

Usage:
    uv run python tools/probe.py                          # observe via config/default.toml
    uv run python tools/probe.py --udp-url udpin:0.0.0.0:14550 --duration 30
    uv run python tools/probe.py --control-check
    uv run python tools/probe.py --advance-check
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from aigp.comms.mavlink_bridge import MAVLinkBridge  # noqa: E402
from aigp.comms.vision_bridge import VisionBridge  # noqa: E402
from aigp.settings import Config, load_config  # noqa: E402
from aigp.state.vehicle_state import VehicleState  # noqa: E402

# Streams the old sim sent that AIGP_3379 disables. The probe asserts their absence.
_DISABLED_STREAMS = ("ATTITUDE", "LOCAL_POSITION_NED", "ODOMETRY")


def _fmt_vec(v: tuple[float, ...] | None, nd: int = 2) -> str:
    if v is None:
        return "None"
    return "(" + ", ".join(f"{x:.{nd}f}" for x in v) + ")"


class _FrameCounter:
    """Thread-safe sink for VisionBridge frames during the camera check."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.count = 0
        self.last_shape: tuple[int, ...] | None = None
        self.first_t: float | None = None
        self.last_t: float | None = None

    def on_frame(self, frame_id: int, image, sim_time_ns: int) -> None:
        with self._lock:
            now = time.monotonic()
            if self.first_t is None:
                self.first_t = now
            self.last_t = now
            self.count += 1
            self.last_shape = tuple(image.shape)

    def fps(self) -> float:
        with self._lock:
            if self.first_t is None or self.last_t is None or self.count < 2:
                return 0.0
            window = self.last_t - self.first_t
            return (self.count - 1) / window if window > 0 else 0.0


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
        print(f"  WARNING: streams expected DISABLED in AIGP_3379 are arriving: {present}")
    else:
        print(f"  confirmed absent (as expected): {', '.join(_DISABLED_STREAMS)}")


def _print_gates(state: VehicleState) -> None:
    gates = state.track_gates
    print(f"  track header: {len(gates)} gate(s)")
    nulled = all(
        g.position_ned == (0.0, 0.0, 0.0) and g.width == 0.0 and g.height == 0.0
        for g in gates
    )
    if gates:
        print(f"  per-gate poses nulled: {nulled} "
              f"(AIGP_3379 nulls positions/orientations/dimensions)")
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


def observe(bridge: MAVLinkBridge, cfg: Config, duration: float) -> None:
    print(f"=== OBSERVE ({duration:.0f}s) ===")
    counter = _FrameCounter()
    with VisionBridge(counter.on_frame, host=cfg.vision.host, port=cfg.vision.port):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            state = bridge.latest()
            print(f"\n[t={time.monotonic():.1f}] armed={state.armed}")
            _print_rates(bridge)
            _print_imu(state)
            _print_gates(state)
            _print_race(state)
            collisions = bridge.metrics()["counts"].get("COLLISION", 0)
            print(f"  collisions seen: {collisions}")
            print(f"  camera: frames={counter.count} fps={counter.fps():.1f} "
                  f"resolution={counter.last_shape}")
            time.sleep(3.0)
    print(f"\n  camera total: {counter.count} frames, {counter.fps():.1f} fps, "
          f"resolution={counter.last_shape}")
    print("=== OBSERVE done ===")


def _stream(bridge: MAVLinkBridge, send, seconds: float, hz: float = 20.0) -> None:
    period = 1.0 / hz
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        send()
        time.sleep(period)


def control_check(bridge: MAVLinkBridge) -> None:
    print("=== CONTROL CHECK ===")
    print("  No position/attitude telemetry in AIGP_3379 — response is judged from the IMU,")
    print("  active_gate_index, and (on the real sim) the camera. Watch the sim window for")
    print("  whether a zero/hover command holds attitude (self-stabilises) or tumbles.\n")
    bridge.arm()
    time.sleep(1.0)
    print(f"  armed={bridge.latest().armed}")

    print("  waiting for race_status.is_active before motion commands ...")
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        if bridge.latest().race_status.is_active:
            break
        time.sleep(0.1)
    if not bridge.latest().race_status.is_active:
        print("  WARNING: race did not become active within 15s; continuing anyway")
    else:
        print("  race is active; waiting 3s before starting control checks")
        time.sleep(3.0)
        print("  starting control checks")

    checks = [
        ("velocity 1 m/s north (send_velocity_ned)",
         lambda: bridge.send_velocity_ned(1.0, 0.0, 0.0)),
        ("attitude rates, gentle pitch + hover thrust (send_rates)",
         lambda: bridge.send_rates(0.0, -0.1, 0.0, 0.5)),
        ("motors at hover collective (send_motors)",
         lambda: bridge.send_motors(0.5, 0.5, 0.5, 0.5)),
    ]
    for label, send in checks:
        before = bridge.latest()
        print(f"\n  -> {label} for 4s ...")
        _stream(bridge, send, 4.0)
        after = bridge.latest()
        print(f"     imu_accel {_fmt_vec(before.imu_accel)} -> {_fmt_vec(after.imu_accel)}")
        print(f"     active_gate_index {before.race_status.active_gate_index} -> "
              f"{after.race_status.active_gate_index}")
        # Settle back to a hover-ish command between checks.
        _stream(bridge, lambda: bridge.send_velocity_ned(0.0, 0.0, 0.0), 1.5)
    print("\n=== CONTROL CHECK done ===")


def advance_check(bridge: MAVLinkBridge) -> None:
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
        bridge.send_velocity_ned(1.0, 0.0, 0.0)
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
    print("=== ADVANCE CHECK done ===")


def main() -> int:
    parser = argparse.ArgumentParser(description="AIGP sim ground-truth probe (VQ1 Phase 0)")
    parser.add_argument("--config", type=Path, default=Path("config/default.toml"))
    parser.add_argument("--udp-url", type=str, default=None,
                        help="override config link.udp_url")
    parser.add_argument("--duration", type=float, default=30.0,
                        help="observe duration in seconds")
    parser.add_argument("--control-check", action="store_true",
                        help="arm and try each setpoint type; report IMU / index response")
    parser.add_argument("--advance-check", action="store_true",
                        help="drive forward and watch active_gate_index")
    args = parser.parse_args()

    cfg = load_config(args.config)
    url = args.udp_url or cfg.link.udp_url
    print(f"connecting: {url}")

    with MAVLinkBridge(
        url,
        system_id=cfg.link.system_id,
        component_id=cfg.link.component_id,
        heartbeat_hz=cfg.link.heartbeat_hz,
    ) as bridge:
        time.sleep(2.0)  # let some telemetry land before reporting
        if args.control_check:
            control_check(bridge)
        elif args.advance_check:
            advance_check(bridge)
        else:
            observe(bridge, cfg, args.duration)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
