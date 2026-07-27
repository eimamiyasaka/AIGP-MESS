"""First closed-loop flight check against the real sim (VQ1 Phase 3).

One command that flies the Phase 3 gate manoeuvre with the actual flight stack
(MAVLinkBridge + PoseTelemetryEstimator + CascadeRateController, no pipeline):

  1. waits for telemetry and for the race countdown to elapse (false-start safe —
     nothing is commanded until sim_boot_time_ms >= race_start_boot_time_ms + margin);
  2. takes off from the tilted pad and climbs to ~2 m, levelling immediately;
  3. translates 10 m along the current nose direction, stops, holds 10 s;
  4. prints position/velocity error stats for the hold, the thrust the controller
     settled to while hovering (this brackets the real hover constant — sim_findings
     only knows it is < 0.30), and any active_gate_index change seen en route
     (the §4 advance-condition observation);
  5. resets the sim to a clean state.

Instrumentation for a user-run session against the real sim. Works against fake_sim
too (same command, offline).

Usage:
    uv run python tools/flight_check.py
    uv run python tools/flight_check.py --udp-url udpin:127.0.0.1:14550 --hold 10
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from aigp.comms.mavlink_bridge import MAVLinkBridge  # noqa: E402
from aigp.control import CascadeRateController  # noqa: E402
from aigp.estimation import PoseTelemetryEstimator, StateEstimate  # noqa: E402
from aigp.planning import Setpoint  # noqa: E402
from aigp.settings import load_config  # noqa: E402
from aigp.telemetry import JsonlWriter, make_run_dir  # noqa: E402

_START_MARGIN_MS = 200  # extra hold after race_start_boot_time_ms — false start = DSQ
# Divergence guard: the 2026-07-27 real-sim session ran away for hundreds of
# metres on a wrong hover constant. Past this error the manoeuvre is hopeless —
# stop commanding and reset instead of flying further off the map.
_ABORT_ERR_M = 30.0


class _Diverged(Exception):
    """Raised when a leg's position error exceeds _ABORT_ERR_M — skip to reset."""


class _RatesTap:
    """Forwards send_rates to the bridge while recording commanded thrust."""

    def __init__(self, bridge: MAVLinkBridge) -> None:
        self._bridge = bridge
        self.thrusts: list[float] = []

    def send_rates(self, roll_rate: float, pitch_rate: float, yaw_rate: float,
                   thrust: float, *, rads: bool = True) -> None:
        self.thrusts.append(thrust)
        self._bridge.send_rates(roll_rate, pitch_rate, yaw_rate, thrust, rads=rads)


class _GateWatch:
    """Logs every active_gate_index change with the position it happened at —
    the opportunistic §4 advance-condition observation."""

    def __init__(self) -> None:
        self._last: int | None = None
        self.events: list[str] = []

    def poll(self, bridge: MAVLinkBridge) -> None:
        snap = bridge.latest()
        idx = snap.race_status.active_gate_index
        if self._last is not None and idx != self._last:
            pos = snap.position_ned or (float("nan"),) * 3
            event = (f"active_gate_index {self._last} -> {idx} at "
                     f"pos=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}) "
                     f"sim_ms={snap.race_status.sim_boot_time_ms}")
            self.events.append(event)
            print(f"  [gate] {event}")
        self._last = idx


def _speed(e: StateEstimate) -> float:
    return math.sqrt(sum(v * v for v in e.velocity))


def _wait_telemetry(bridge: MAVLinkBridge, timeout: float = 30.0) -> None:
    print("waiting for pose telemetry (LOCAL_POSITION_NED + ODOMETRY quaternion)...")
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        snap = bridge.latest()
        if snap.position_ned is not None and snap.odom_orientation is not None:
            print(f"  telemetry live: pos={snap.position_ned}")
            return
        time.sleep(0.1)
    raise SystemExit("no pose telemetry — is the sim running?")


def _wait_start(bridge: MAVLinkBridge, timeout: float = 120.0) -> None:
    """Hold — commanding NOTHING — until the countdown elapses plus a margin.
    Moving before race_start_boot_time_ms is a false start and a DSQ."""
    print("waiting for race start (false-start safe)...")
    deadline = time.monotonic() + timeout
    announced = -1
    while time.monotonic() < deadline:
        rs = bridge.latest().race_status
        if rs.race_start_boot_time_ms >= 0:
            remaining = rs.race_start_boot_time_ms + _START_MARGIN_MS - rs.sim_boot_time_ms
            if remaining <= 0:
                print(f"  race started (sim_ms={rs.sim_boot_time_ms}, "
                      f"start_ms={rs.race_start_boot_time_ms}, margin={_START_MARGIN_MS} ms)")
                return
            if remaining // 1000 != announced:
                announced = remaining // 1000
                print(f"  countdown: {remaining / 1000.0:.1f} s")
        time.sleep(0.05)
    raise SystemExit("race never started — enter the VQ session and retry")


def _fly_leg(bridge: MAVLinkBridge, tap: _RatesTap, ctl: CascadeRateController,
             est: PoseTelemetryEstimator, watch: _GateWatch, sp: Setpoint, *,
             seconds: float, rate_hz: float, tol: float | None = None,
             label: str) -> bool:
    """Stream the cascade toward sp for up to `seconds`; with a tol, return True
    once within tol of the target and slow for 0.5 s straight."""
    period = 1.0 / rate_hz
    deadline = time.monotonic() + seconds
    settled_since = None
    next_t = time.monotonic()
    while time.monotonic() < deadline:
        e = est.update(bridge.latest(), [])
        ctl.step(e, sp, tap)  # type: ignore[arg-type]  (tap quacks like the bridge)
        watch.poll(bridge)
        if math.dist(e.position, sp.position) > _ABORT_ERR_M:
            print(f"  {label}: DIVERGED (err {math.dist(e.position, sp.position):.1f} m "
                  f"at pos={tuple(round(p, 1) for p in e.position)}) — aborting")
            raise _Diverged
        if tol is not None:
            err = math.dist(e.position, sp.position)
            if err < tol and _speed(e) < 0.3:
                settled_since = settled_since or time.monotonic()
                if time.monotonic() - settled_since >= 0.5:
                    print(f"  {label}: settled (err {err:.2f} m)")
                    return True
            else:
                settled_since = None
        next_t += period
        time.sleep(max(0.0, next_t - time.monotonic()))
    e = est.update(bridge.latest(), [])
    print(f"  {label}: timed out at pos={tuple(round(p, 2) for p in e.position)} "
          f"(err {math.dist(e.position, sp.position):.2f} m)")
    return False


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Phase 3 flight check: takeoff, 10 m translate, 10 s hold")
    parser.add_argument("--config", type=Path, default=Path("config/default.toml"))
    parser.add_argument("--udp-url", type=str, default=None)
    parser.add_argument("--altitude", type=float, default=2.0, help="climb height [m]")
    parser.add_argument("--distance", type=float, default=10.0, help="translate [m]")
    parser.add_argument("--hold", type=float, default=10.0, help="final hold [s]")
    args = parser.parse_args()

    cfg = load_config(args.config)
    url = args.udp_url or cfg.link.udp_url
    rate_hz = min(cfg.link.command_rate_hz, 95.0)  # spec: strictly below 100 Hz

    # Full telemetry/command logging: the 2026-07-27 divergent session left no
    # data to diagnose from — every flight_check now writes a runs/ bundle.
    run_dir = make_run_dir(Path(cfg.logging.runs_dir), config_source=args.config)
    print(f"logging to {run_dir}")

    collisions: list[tuple[int, int, float]] = []
    with JsonlWriter(run_dir / "telemetry.jsonl") as telem_writer, \
            JsonlWriter(run_dir / "commands.jsonl") as cmd_writer, \
            MAVLinkBridge(
        url,
        system_id=cfg.link.system_id,
        component_id=cfg.link.component_id,
        telemetry_writer=telem_writer,
        commands_writer=cmd_writer,
        on_collision=lambda cid, threat, imp: collisions.append((cid, threat, imp)),
    ) as bridge:
        tap = _RatesTap(bridge)
        ctl = CascadeRateController(cfg.control)
        est = PoseTelemetryEstimator(**cfg.estimation)
        watch = _GateWatch()

        _wait_telemetry(bridge)
        _wait_start(bridge)

        e0 = est.update(bridge.latest(), [])
        yaw0 = e0.attitude_rpy[2]
        n0, e_0, d0 = e0.position
        print(f"start pose: pos=({n0:.2f}, {e_0:.2f}, {d0:.2f}) yaw={yaw0:.3f}")

        # 1–3 abort as a unit on divergence: with a wrong hover constant the
        # 2026-07-27 session flew hundreds of metres off — stop and reset instead.
        pos_errs: list[float] = []
        speeds: list[float] = []
        first = last = None
        try:
            # 1. Take off + climb, levelling the pad tilt immediately.
            hover_pos = (n0, e_0, d0 - args.altitude)
            hover_sp = Setpoint(position=hover_pos, yaw=yaw0)
            print(f"takeoff to {args.altitude:.1f} m ...")
            _fly_leg(bridge, tap, ctl, est, watch, hover_sp,
                     seconds=15.0, rate_hz=rate_hz, tol=0.3, label="takeoff")

            # 2. Translate along the current nose direction.
            target = (hover_pos[0] + args.distance * math.cos(yaw0),
                      hover_pos[1] + args.distance * math.sin(yaw0),
                      hover_pos[2])
            leg_sp = Setpoint(position=target, yaw=yaw0)
            print(f"translating {args.distance:.1f} m along the nose to "
                  f"({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f}) ...")
            _fly_leg(bridge, tap, ctl, est, watch, leg_sp,
                     seconds=30.0, rate_hz=rate_hz, tol=0.5, label="translate")

            # 3. Hold and measure.
            print(f"holding {args.hold:.0f} s ...")
            tap.thrusts.clear()
            period = 1.0 / rate_hz
            deadline = time.monotonic() + args.hold
            while time.monotonic() < deadline:
                e = est.update(bridge.latest(), [])
                ctl.step(e, leg_sp, tap)  # type: ignore[arg-type]
                watch.poll(bridge)
                pos_errs.append(math.dist(e.position, target))
                speeds.append(_speed(e))
                first = first or e.position
                last = e.position
                if pos_errs[-1] > _ABORT_ERR_M:
                    print(f"  hold: DIVERGED (err {pos_errs[-1]:.1f} m) — aborting")
                    raise _Diverged
                time.sleep(period)
        except _Diverged:
            print("  manoeuvre aborted — commanded-thrust stats below are the "
                  "diagnostic (a mean far from [control].hover_thrust means the "
                  "hover constant is wrong; run probe.py --thrust-check)")

        print("\n=== hold stats ===")
        if pos_errs:
            print(f"  position error: mean {sum(pos_errs) / len(pos_errs):.3f} m  "
                  f"max {max(pos_errs):.3f} m")
            print(f"  speed:          mean {sum(speeds) / len(speeds):.3f} m/s  "
                  f"max {max(speeds):.3f} m/s")
            print(f"  drift over hold: {math.dist(first, last):.3f} m")
        if tap.thrusts:
            n = len(tap.thrusts)
            print(f"  hover thrust:   mean {sum(tap.thrusts) / n:.4f}  "
                  f"min {min(tap.thrusts):.4f}  max {max(tap.thrusts):.4f}  "
                  f"(real hover constant should sit near the mean)")
        scrapes = [c for c in collisions if c[1] == 1]
        others = [c for c in collisions if c[1] != 1]
        print(f"  collisions: {len(scrapes)} threat-1 (scrapes), {len(others)} other")
        if watch.events:
            print("  gate index changes observed (§4 advance condition):")
            for ev in watch.events:
                print(f"    {ev}")
        else:
            print("  gate index changes observed: none")

        # 4. Leave the sim clean for the next run.
        print("\nresetting sim ...")
        bridge.reset_sim()
        time.sleep(2.0)
        rs = bridge.latest().race_status
        print(f"  post-reset race_status: sim_ms={rs.sim_boot_time_ms} "
              f"start_ms={rs.race_start_boot_time_ms} gate={rs.active_gate_index}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
