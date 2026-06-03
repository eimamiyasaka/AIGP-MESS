"""Ground-truth & connectivity probe for the AIGP sim (VQ1 Phase 0).

Connects a MAVLinkBridge to the sim (real or fake_sim), and measures the facts the
rest of the VQ1 stack is betting on:

  --observe        (default) dump telemetry rates, track gates, race status, collisions
  --control-check  arm + hold a position setpoint and report whether the drone moves
  --advance-check  drive toward gate 0 and watch how active_gate_index advances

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
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from aigp.comms.mavlink_bridge import MAVLinkBridge  # noqa: E402
from aigp.settings import load_config  # noqa: E402
from aigp.state.vehicle_state import VehicleState  # noqa: E402


def _fmt_vec(v: tuple[float, ...] | None, nd: int = 2) -> str:
    if v is None:
        return "None"
    return "(" + ", ".join(f"{x:.{nd}f}" for x in v) + ")"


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


def _print_gates(state: VehicleState) -> None:
    gates = state.track_gates
    print(f"  track_gates: {len(gates)} gate(s)")
    for g in gates:
        print(
            f"    id={g.gate_id:3d}  pos_ned={_fmt_vec(g.position_ned)}  "
            f"quat={_fmt_vec(g.orientation_ned, 3)}  w={g.width:.2f} h={g.height:.2f}"
        )


def _print_race(state: VehicleState) -> None:
    rs = state.race_status
    print(
        f"  race_status: active_gate={rs.active_gate_index} "
        f"last_gate_race_time={rs.last_gate_race_time} "
        f"is_active={rs.is_active} is_finished={rs.is_finished} "
        f"(start_ms={rs.race_start_boot_time_ms} finish_ns={rs.race_finish_time_ns})"
    )


def observe(bridge: MAVLinkBridge, duration: float) -> None:
    print(f"=== OBSERVE ({duration:.0f}s) ===")
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        state = bridge.latest()
        print(f"\n[t={time.monotonic():.1f}] armed={state.armed}")
        _print_rates(bridge)
        _print_gates(state)
        _print_race(state)
        collisions = bridge.metrics()["counts"].get("COLLISION", 0)
        print(f"  collisions seen: {collisions}")
        time.sleep(3.0)
    print("\n=== OBSERVE done ===")


def _wait_for_position(
    bridge: MAVLinkBridge, timeout: float = 10.0
) -> tuple[float, float, float] | None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        s = bridge.latest()
        pos = s.odom_position or s.position_ned
        if pos is not None:
            return pos
        time.sleep(0.05)
    return None


def control_check(bridge: MAVLinkBridge) -> None:
    print("=== CONTROL CHECK ===")
    pos = _wait_for_position(bridge)
    if pos is None:
        print("  no position telemetry within 10s — cannot run control check")
        return
    print(f"  start pos_ned={_fmt_vec(pos)}; arming...")
    bridge.arm()
    time.sleep(1.0)
    print(f"  armed={bridge.latest().armed}")

    # Hold current position for 5s, then command a 3 m north step for 8s.
    x0, y0, z0 = pos
    print("  holding current position for 5s (send_position_ned, arm() only)...")
    _stream_position(bridge, x0, y0, z0, 5.0)
    before = bridge.latest().odom_position or bridge.latest().position_ned
    target = (x0 + 3.0, y0, z0)
    print(f"  commanding step to {_fmt_vec(target)} for 8s...")
    _stream_position(bridge, *target, 8.0)
    after = bridge.latest().odom_position or bridge.latest().position_ned

    print(f"  pos before step: {_fmt_vec(before)}")
    print(f"  pos after  step: {_fmt_vec(after)}")
    if before and after:
        moved = sum((a - b) ** 2 for a, b in zip(after, before, strict=True)) ** 0.5
        print(f"  net movement: {moved:.2f} m")
        print("  -> position setpoints MOVE the drone with arm() alone"
              if moved > 0.5 else
              "  -> drone did NOT move: Phase 1 likely needs SET_MODE/offboard")
    print("=== CONTROL CHECK done ===")


def advance_check(bridge: MAVLinkBridge) -> None:
    print("=== ADVANCE CHECK ===")
    state = bridge.latest()
    if not state.track_gates:
        print("  no track_gates received — cannot run advance check")
        return
    gate0 = state.track_gates[0]
    print(f"  targeting gate {gate0.gate_id} center {_fmt_vec(gate0.position_ned)}")
    bridge.arm()
    time.sleep(1.0)

    gx, gy, gz = gate0.position_ned
    last_idx = state.race_status.active_gate_index
    last_time = state.race_status.last_gate_race_time
    print(f"  start active_gate_index={last_idx} last_gate_race_time={last_time}")

    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        bridge.send_position_ned(gx, gy, gz)
        rs = bridge.latest().race_status
        if rs.active_gate_index != last_idx or rs.last_gate_race_time != last_time:
            print(f"  [t={time.monotonic():.1f}] active_gate_index {last_idx}->"
                  f"{rs.active_gate_index}  last_gate_race_time {last_time}->"
                  f"{rs.last_gate_race_time}  is_finished={rs.is_finished}")
            last_idx = rs.active_gate_index
            last_time = rs.last_gate_race_time
        time.sleep(0.05)
    print("=== ADVANCE CHECK done ===")


def _stream_position(bridge: MAVLinkBridge, x: float, y: float, z: float, seconds: float) -> None:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        bridge.send_position_ned(x, y, z)
        time.sleep(0.05)


def main() -> int:
    parser = argparse.ArgumentParser(description="AIGP sim ground-truth probe (VQ1 Phase 0)")
    parser.add_argument("--config", type=Path, default=Path("config/default.toml"))
    parser.add_argument("--udp-url", type=str, default=None,
                        help="override config link.udp_url")
    parser.add_argument("--duration", type=float, default=30.0,
                        help="observe duration in seconds")
    parser.add_argument("--control-check", action="store_true",
                        help="arm + hold/step a position setpoint and report movement")
    parser.add_argument("--advance-check", action="store_true",
                        help="drive toward gate 0 and watch active_gate_index")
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
        # Let some telemetry land before reporting.
        time.sleep(2.0)
        if args.control_check:
            control_check(bridge)
        elif args.advance_check:
            advance_check(bridge)
        else:
            observe(bridge, args.duration)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
