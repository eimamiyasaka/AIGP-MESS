"""VQ1Mission + run_vq1 (VQ1 Phase 5) — the run-lifecycle phase machine and the
one-command entry point.

Unit tests drive the phase machine with synthetic states and a fake clock:
bring-up gating, start discipline (zero commands until race start + margin),
takeoff hand-off, per-gate pass recording, and the terminal ladder
(race_finished / time_cap / link_loss / dsq_suspected / bringup_timeout), plus
tumble -> recover -> resume.

End-to-end tests run the REAL entry point (``aigp.vq1.run_vq1``) against
fake_sim v2: the full course to ``stop_reason == "race_finished"`` with the
false-start guard verified from the run's own telemetry/commands logs, a tiny
time cap, link loss via killing the sim mid-flight, and the DSQ path via a
deliberately induced false start (negative start margin -> fake_sim freezes the
index -> planner retries exhaust -> ``dsq_suspected``).
"""

from __future__ import annotations

import json
import math
import struct
import subprocess
import sys
import threading
import time
import tomllib
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path

import pytest

from aigp.estimation import StateEstimate
from aigp.mission import VQ1Mission
from aigp.settings import MissionConfig
from aigp.state.vehicle_state import RaceStatus, VehicleState
from aigp.vq1 import run_vq1
from test_pipeline_smoke import _dump_toml, _free_port
from test_planner import GATES

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CFG = REPO_ROOT / "config" / "default.toml"
FAKE_SIM = REPO_ROOT / "tools" / "fake_sim.py"


# ---- synthetic-state helpers ----------------------------------------------------


class _StubPlanner:
    """Duck-typed stand-in: the mission only reads route/phase/abort_reason."""

    def __init__(self) -> None:
        self.phase = "approach"
        self.abort_reason: str | None = None
        self.route: list | None = [object()] * 6


class _StubController:
    def __init__(self) -> None:
        self.resets = 0

    def reset(self) -> None:
        self.resets += 1


def _cfg(**overrides) -> MissionConfig:
    return replace(MissionConfig(max_seconds=10.0), **overrides)


def _mission(planner=None, controller=None, **overrides) -> VQ1Mission:
    return VQ1Mission(_cfg(**overrides), planner=planner or _StubPlanner(),
                      controller=controller or _StubController())


def _rs(sim_ms=1000, start_ms=5000, finish_ns=-1, idx=0, last_gate=-1) -> RaceStatus:
    return RaceStatus(sim_boot_time_ms=sim_ms, race_start_boot_time_ms=start_ms,
                      race_finish_time_ns=finish_ns, active_gate_index=idx,
                      last_gate_race_time=last_gate)


def _vs(rs: RaceStatus | None = None, gates=GATES) -> VehicleState:
    return VehicleState(race_status=rs or _rs(), track_gates=gates)


def _est(position=(0.0, 0.0, 0.02), velocity=(0.0, 0.0, 0.0), yaw=-math.pi,
         gyro=(0.0, 0.0, 0.0), stale=False, sources=()) -> StateEstimate:
    return StateEstimate(position=position, velocity=velocity,
                         attitude_rpy=(0.0, 0.0, yaw), angular_velocity=gyro,
                         stale=stale, stale_sources=sources)


@pytest.fixture
def fake_t(monkeypatch):
    """Controllable clock for the mission's time.monotonic calls."""
    t = [1000.0]
    monkeypatch.setattr(time, "monotonic", lambda: t[0])
    return t


def _to_race(m: VQ1Mission, fake_t) -> None:
    """Walk a mission through bringup -> hold -> takeoff -> race."""
    m.tick(_est(), _vs(_rs(sim_ms=1000)))            # bringup complete -> hold
    assert m.phase == "hold"
    fake_t[0] += 0.1
    m.tick(_est(), _vs(_rs(sim_ms=5300)))            # start + margin elapsed
    assert m.phase == "takeoff"
    up = _est(position=(0.0, 0.0, -1.98))
    fake_t[0] += 0.1
    m.tick(up, _vs(_rs(sim_ms=5400)))                # at height, slow -> settling
    fake_t[0] += 0.6
    m.tick(up, _vs(_rs(sim_ms=6000)))                # settle dwell elapsed
    assert m.phase == "race"


# ---- start discipline: ZERO commands before race start + margin -----------------


def test_no_commands_before_start_margin(fake_t):
    m = _mission()
    planner_sp = object()

    # Bring-up: race status + gates + route present -> hold, still nothing sent.
    assert m.tick(_est(), _vs(_rs(sim_ms=1000, start_ms=5000)))
    assert m.phase == "hold"
    assert m.override_setpoint(_est(), planner_sp) is None

    # Countdown running, and even past start but inside the margin: NOTHING.
    for sim_ms in (2000, 4900, 5000, 5100):
        fake_t[0] += 0.1
        assert m.tick(_est(), _vs(_rs(sim_ms=sim_ms, start_ms=5000)))
        assert m.phase == "hold", f"moved at sim_ms={sim_ms}"
        assert m.override_setpoint(_est(), planner_sp) is None

    # start + margin elapsed -> takeoff straight above the pad.
    fake_t[0] += 0.1
    assert m.tick(_est(), _vs(_rs(sim_ms=5200, start_ms=5000)))
    assert m.phase == "takeoff"
    sp = m.override_setpoint(_est(), planner_sp)
    assert sp is not None
    assert sp.position == pytest.approx((0.0, 0.0, 0.02 - 2.0))
    assert sp.yaw == pytest.approx(-math.pi)


def test_bringup_waits_for_gates_and_route(fake_t):
    planner = _StubPlanner()
    planner.route = None
    m = _mission(planner=planner)
    # Start elapsed long ago, but no track data / no route: must NOT take off.
    assert m.tick(_est(), _vs(_rs(sim_ms=9000, start_ms=5000), gates=()))
    assert m.phase == "bringup"
    assert m.override_setpoint(_est(), object()) is None
    # Track data + route arrive -> hold, then takeoff on the (elapsed) start.
    planner.route = [object()] * 6
    fake_t[0] += 0.1
    assert m.tick(_est(), _vs(_rs(sim_ms=9100, start_ms=5000)))
    assert m.phase == "hold"


def test_stale_finished_status_during_bringup_is_not_a_win(fake_t):
    """A pre-reset is_finished (previous race) must NOT be reported as
    race_finished — we never flew. Bring-up waits it out; once the reset lands
    the run proceeds normally."""
    m = _mission()
    finished = _rs(sim_ms=90000, start_ms=5000, finish_ns=12345, idx=6)
    assert m.tick(_est(), _vs(finished))
    assert m.phase == "bringup" and m.stop_reason is None
    assert m.override_setpoint(_est(), object()) is None

    # Reset lands: fresh countdown, no finish time -> normal bring-up -> hold.
    fake_t[0] += 0.1
    assert m.tick(_est(), _vs(_rs(sim_ms=500, start_ms=3300)))
    assert m.phase == "hold"


def test_bringup_timeout_stops_with_reason(fake_t):
    m = _mission(bringup_timeout_s=60.0)
    stale = _est(stale=True, sources=("local_position", "odometry", "imu"))
    assert m.tick(stale, VehicleState())
    fake_t[0] += 30.0
    assert m.tick(stale, VehicleState()), "staleness during bringup must not stop"
    fake_t[0] += 30.1
    assert not m.tick(stale, VehicleState())
    assert m.stop_reason == "bringup_timeout"


# ---- takeoff hand-off, finish, terminal ladder ----------------------------------


def test_takeoff_settles_then_hands_to_planner(fake_t):
    m = _mission()
    _to_race(m, fake_t)
    planner_sp = object()
    assert m.override_setpoint(_est(), planner_sp) is planner_sp


def test_takeoff_timeout_races_anyway(fake_t):
    m = _mission(takeoff_timeout_s=15.0)
    m.tick(_est(), _vs(_rs(sim_ms=1000)))
    fake_t[0] += 0.1
    m.tick(_est(), _vs(_rs(sim_ms=5300)))
    assert m.phase == "takeoff"
    fake_t[0] += 15.1                                # never settled
    assert m.tick(_est(), _vs(_rs(sim_ms=21000)))
    assert m.phase == "race"


def test_finish_hovers_then_stops_race_finished(fake_t):
    m = _mission(finish_hold_s=2.0)
    _to_race(m, fake_t)
    here = _est(position=(-160.0, -4.0, 25.0))
    fake_t[0] += 0.1
    assert m.tick(here, _vs(_rs(sim_ms=90000, finish_ns=12345, idx=6)))
    assert m.phase == "finish"
    sp = m.override_setpoint(here, object())
    assert sp.position == (-160.0, -4.0, 25.0), "finish must hover in place"
    fake_t[0] += 2.1
    assert not m.tick(here, _vs(_rs(sim_ms=92000, finish_ns=12345, idx=6)))
    assert m.stop_reason == "race_finished"
    summary = m.summary_fields()
    assert summary["finished"] is True
    assert summary["gates_passed"] == 6


def test_time_cap_counts_from_race_start(fake_t):
    m = _mission(vq_time_cap_s=470.0)
    _to_race(m, fake_t)
    fake_t[0] += 0.1
    assert m.tick(_est(), _vs(_rs(sim_ms=474000, start_ms=5000))), \
        "under the cap must keep running"
    fake_t[0] += 0.1
    assert not m.tick(_est(), _vs(_rs(sim_ms=475001, start_ms=5000)))
    assert m.stop_reason == "time_cap"


def test_link_loss_after_sustained_staleness(fake_t):
    m = _mission(link_loss_s=2.0)
    _to_race(m, fake_t)
    stale = _est(stale=True, sources=("local_position",))
    fake_t[0] += 0.1
    assert m.tick(stale, _vs(_rs(sim_ms=7000))), "brief staleness must not stop"
    fake_t[0] += 2.1
    assert not m.tick(stale, _vs(_rs(sim_ms=7100)))
    assert m.stop_reason == "link_loss"


def test_staleness_recovery_resets_the_link_loss_clock(fake_t):
    m = _mission(link_loss_s=2.0)
    _to_race(m, fake_t)
    stale = _est(stale=True, sources=("imu",))
    fake_t[0] += 0.1
    assert m.tick(stale, _vs(_rs(sim_ms=7000)))
    fake_t[0] += 1.5
    assert m.tick(_est(), _vs(_rs(sim_ms=8500)))     # recovered
    fake_t[0] += 1.5
    assert m.tick(stale, _vs(_rs(sim_ms=10000))), \
        "a fresh stale spell must restart the window"


def test_planner_abort_stops_dsq_suspected(fake_t):
    planner = _StubPlanner()
    m = _mission(planner=planner)
    _to_race(m, fake_t)
    planner.abort_reason = "gate 2: no index advance after 2 retries"
    fake_t[0] += 0.1
    assert not m.tick(_est(), _vs(_rs(sim_ms=20000)))
    assert m.stop_reason == "dsq_suspected"
    assert "no index advance" in m.summary_fields()["mission"]["stop_detail"]


def test_bad_map_abort_is_terminal_in_bringup(fake_t):
    planner = _StubPlanner()
    planner.route = None
    planner.abort_reason = "bad gate map: expected 6 gates, got 5"
    m = _mission(planner=planner)
    assert not m.tick(_est(), _vs(_rs(sim_ms=1000)))
    assert m.stop_reason == "dsq_suspected"


# ---- per-gate records, tumble recovery, collisions ------------------------------


def test_gate_passes_recorded_with_timestamps(fake_t):
    m = _mission()
    _to_race(m, fake_t)
    fake_t[0] += 0.1
    m.tick(_est(), _vs(_rs(sim_ms=10000, idx=1, last_gate=-1)))
    fake_t[0] += 0.1
    m.tick(_est(), _vs(_rs(sim_ms=10250, idx=1, last_gate=5250)))  # late race time
    fake_t[0] += 0.1
    m.tick(_est(), _vs(_rs(sim_ms=30000, idx=3, last_gate=25000)))  # jump

    summary = m.summary_fields()
    assert summary["gates_passed"] == 3
    passes = summary["gate_passes"]
    assert [p["index"] for p in passes] == [1, 3]
    assert passes[0]["race_time_ms"] == 5000
    assert passes[0]["last_gate_race_time"] == 5250, \
        "a late last_gate_race_time must attach to the latest record"
    assert passes[1]["sim_boot_time_ms"] == 30000


def test_tumble_recovers_to_hover_then_resumes(fake_t):
    ctl = _StubController()
    m = _mission(controller=ctl, tumble_gyro_rad_s=6.0, tumble_window_s=0.3)
    _to_race(m, fake_t)
    resets_at_race = ctl.resets

    tumbling = _est(position=(-30.0, 0.0, -3.0), gyro=(8.0, 3.0, 0.0))
    fake_t[0] += 0.1
    assert m.tick(tumbling, _vs(_rs(sim_ms=20000)))
    assert m.phase == "race", "an instantaneous spike is not a tumble"
    fake_t[0] += 0.4
    assert m.tick(tumbling, _vs(_rs(sim_ms=20400)))
    assert m.phase == "recover"
    assert ctl.resets == resets_at_race + 1
    sp = m.override_setpoint(tumbling, object())
    assert sp.position == (-30.0, 0.0, -3.0), "recovery hovers where the tumble was"

    calm = _est(position=(-30.0, 0.0, -3.0))
    fake_t[0] += 0.1
    assert m.tick(calm, _vs(_rs(sim_ms=20500)))
    assert m.phase == "recover", "must stay calm for the dwell first"
    fake_t[0] += 0.6
    assert m.tick(calm, _vs(_rs(sim_ms=21100)))
    assert m.phase == "race", "after recovery the planner re-approaches"


def test_threat1_counted_threat2_logged_neither_terminal(fake_t):
    m = _mission()
    _to_race(m, fake_t)
    for _ in range(50):
        m.on_collision(1002, 1, 0.01)
    m.on_collision(1002, 2, 34.263)
    fake_t[0] += 0.1
    assert m.tick(_est(), _vs(_rs(sim_ms=8000))), "collisions alone never stop the run"
    mission_summary = m.summary_fields()["mission"]
    assert mission_summary["collisions_threat1"] == 50
    assert mission_summary["collisions_threat2plus"] == [
        {"id": 1002, "threat_level": 2, "impulse": 34.263}]


# ---- end-to-end on fake_sim (the Phase 5 offline gate) --------------------------


@contextmanager
def _vq1_env(tmp_path: Path, mission_over: dict | None = None,
             planning_over: dict | None = None):
    """Spawn fake_sim on a free port and yield (proc, config_path, runs_dir)."""
    port = _free_port()
    runs_dir = tmp_path / "runs"
    raw = tomllib.loads(DEFAULT_CFG.read_text())
    raw["link"]["udp_url"] = f"udpin:127.0.0.1:{port}"
    raw["fake_sim"]["udp_url"] = f"udpout:127.0.0.1:{port}"
    raw["logging"]["runs_dir"] = str(runs_dir)
    raw["mission"].update(mission_over or {})
    raw["planning"].update(planning_over or {})
    cfg_path = tmp_path / "vq1_config.toml"
    cfg_path.write_text(_dump_toml(raw))
    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet", "--config", str(cfg_path)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        cwd=str(REPO_ROOT),
    )
    try:
        yield proc, cfg_path, runs_dir
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=1.0)


def _summary(run_dir: Path) -> dict:
    return json.loads((run_dir / "summary.json").read_text())


def _race_status_records(run_dir: Path) -> list[tuple[int, int, int]]:
    """(t_us, sim_boot_ms, race_start_ms) for every logged race-status message."""
    out = []
    with (run_dir / "telemetry.jsonl").open(encoding="utf-8") as fh:
        for line in fh:
            rec = json.loads(line)
            if rec["type"] != "ENCAPSULATED_DATA":
                continue
            data = bytes(rec["msg"]["data"])
            if not data or data[0] != 1:
                continue
            _, sim_ms, start_ms, _, _, _ = struct.unpack_from("<BQqqIq", data)
            out.append((rec["t_us"], sim_ms, start_ms))
    return out


def test_vq1_full_course_end_to_end(tmp_path):
    """THE Phase 5 offline gate: one command -> all 6 gates -> race_finished,
    with the false-start guard proven from the run's own logs."""
    with _vq1_env(tmp_path, mission_over={"vq_time_cap_s": 300.0}) as (_, cfg_path, _r):
        run_dir = run_vq1(cfg_path)

    summary = _summary(run_dir)
    assert summary["stop_reason"] == "race_finished", summary
    assert summary["finished"] is True
    assert summary["gates_total"] == 6
    assert summary["gates_passed"] == 6

    passes = summary["gate_passes"]
    assert [p["index"] for p in passes] == [1, 2, 3, 4, 5, 6]
    sim_times = [p["sim_boot_time_ms"] for p in passes]
    assert sim_times == sorted(sim_times), f"pass timestamps not monotonic: {sim_times}"
    assert all(p["race_time_ms"] is not None and p["race_time_ms"] > 0 for p in passes)
    assert passes[-1]["last_gate_race_time"] >= 0

    # False-start guard: no command of ANY kind before the race started.
    cmd_lines = [json.loads(line)
                 for line in (run_dir / "commands.jsonl").read_text().splitlines()]
    assert cmd_lines, "no commands were sent at all"
    assert {c["cmd"] for c in cmd_lines} == {"SET_ATTITUDE_TARGET"}, \
        "send_rates is the only flight interface"
    first_cmd_t = cmd_lines[0]["t_us"]
    prestart = [t for (t, sim_ms, start_ms) in _race_status_records(run_dir)
                if start_ms < 0 or sim_ms < start_ms]
    assert prestart, "run never observed the countdown"
    assert first_cmd_t > max(prestart), \
        "a command was sent while the countdown was still running (false start!)"


def test_vq1_time_cap_stops_cleanly(tmp_path):
    """Also covers reset_first: the run resets on its own connection, waits out
    the fresh countdown, and still honours the cap."""
    with _vq1_env(tmp_path, mission_over={"vq_time_cap_s": 3.0}) as (_, cfg_path, _r):
        run_dir = run_vq1(cfg_path, reset_first=True)
    summary = _summary(run_dir)
    assert summary["stop_reason"] == "time_cap", summary
    assert summary["finished"] is False
    # The reset must be the first thing on the wire, before any flight command.
    cmds = [json.loads(line)
            for line in (run_dir / "commands.jsonl").read_text().splitlines()]
    assert cmds and cmds[0]["cmd"] == "SET_ATTITUDE_TARGET", \
        "flight commands are still rates-only after a reset"


def test_vq1_link_loss_on_sim_kill(tmp_path):
    """Kill fake_sim mid-flight: estimator goes stale, the controller failsafes,
    and the mission stops with stop_reason='link_loss' within the window."""
    with _vq1_env(tmp_path) as (proc, cfg_path, _r):
        result: list[Path] = []
        errors: list[BaseException] = []

        def _fly() -> None:
            try:
                result.append(run_vq1(cfg_path))
            except BaseException as e:  # noqa: BLE001 — surfaced as a test failure
                errors.append(e)

        t = threading.Thread(target=_fly, daemon=True)
        t.start()
        time.sleep(14.0)  # bring-up ~5 s + takeoff — well into the flight
        proc.kill()
        proc.wait(timeout=3.0)
        t.join(timeout=20.0)
        assert not t.is_alive(), "pipeline did not stop after the link died"

    assert not errors, f"run_vq1 raised: {errors}"
    summary = _summary(result[0])
    assert summary["stop_reason"] == "link_loss", summary
    assert summary["gates_passed"] < 6 and summary["finished"] is False


def test_vq1_false_start_is_detected_as_dsq(tmp_path):
    """Force a false start (negative start margin -> motion during the countdown).
    fake_sim freezes active_gate_index (its modelled DSQ signature), the planner's
    retries exhaust on gate 0, and the mission must report dsq_suspected."""
    with _vq1_env(
        tmp_path,
        mission_over={"start_margin_ms": -2000},
        planning_over={"max_retries": 0},
    ) as (_, cfg_path, _r):
        run_dir = run_vq1(cfg_path)

    summary = _summary(run_dir)
    assert summary["stop_reason"] == "dsq_suspected", summary
    assert summary["finished"] is False
    assert summary["gates_passed"] == 0
    assert "planner abort" in summary["mission"]["stop_detail"]
