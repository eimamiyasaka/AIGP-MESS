"""VQ2Mission end-to-end hard gate + every forced terminal path (plan2 Phase 6).

All of these go through :func:`aigp.pipeline.run_pipeline` (never a hand-rolled
loop): the full course flies via the real :func:`aigp.vq2.run_vq2` wiring, and
each terminal stop reason is forced with the sim/stack manipulation that would
cause it for real:

* ``race_finished`` — the hard gate: full course, zero input after launch.
* ``bringup_timeout`` — camera pointed at a dead port (and ZERO commands sent,
  the start-discipline audit).
* ``time_cap`` — a tiny race cap on the sim clock.
* ``lost_visual`` — a perception wrapper drops every frame a few seconds into
  the race (permanent vision loss; the planner holds+scans, the mission times
  it out).
* ``miss_retries_exhausted`` (planner abort passthrough) — a controller
  wrapper drags the first crossing outside the sim's 3 m advancement bound
  (the Phase 5 fault, in the ESTIMATE frame) with ``miss_retries = 0``.
* ``link_loss`` — fake_sim killed mid-race (IMU/link death; the estimator
  goes stale and the controller is already zero-rating).
* ``dsq_suspected`` — thrust pulses during the countdown (sent test-side on
  the pipeline's own bridge via ``on_start``) trip fake_sim's false-start
  model; the index freezes and the mission must recognise the signature.

The TruthReceiver appears ONLY to read the course's gate count for the
completion assert — flight code never sees it (fair play).
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
import threading
import time
import tomllib
from contextlib import contextmanager
from pathlib import Path

from aigp.control import CascadeRateController
from aigp.estimation import VisualInertialEstimator
from aigp.mission import MissionGatedPlanner, VQ2Mission
from aigp.perception import GateDetector
from aigp.pipeline import run_pipeline
from aigp.planning import GateRelativePlanner, Setpoint
from aigp.settings import load_config
from aigp.vq2 import run_vq2
from test_pipeline_smoke import _dump_toml, _free_port
from truthlink import TruthReceiver

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CFG = REPO_ROOT / "config" / "default.toml"
FAKE_SIM = REPO_ROOT / "tools" / "fake_sim.py"


@contextmanager
def _sim(tmp_path, *, mission=None, planning=None, dead_camera=False):
    """fake_sim --camera behind a temp config; yields (cfg_path, truth_port, proc).

    The config carries the live conventions from default.toml (fake_sim v3
    mirrors them) plus per-test [mission]/[planning] overrides. Every test
    also gets a bounding race_cap_s so a broken terminal path fails in
    seconds, not the spec's 8 minutes.
    """
    raw = tomllib.loads(DEFAULT_CFG.read_text())
    mav_port, cam_port, truth_port = _free_port(), _free_port(), _free_port()
    raw["link"]["udp_url"] = f"udpin:127.0.0.1:{mav_port}"
    raw["fake_sim"]["udp_url"] = f"udpout:127.0.0.1:{mav_port}"
    raw["fake_sim"]["camera_enabled"] = True
    raw["fake_sim"]["camera_port"] = cam_port
    raw["fake_sim"]["truth_port"] = truth_port
    # A dead camera port = frames flowing nowhere near us (bringup must starve).
    raw["vision"]["port"] = _free_port() if dead_camera else cam_port
    raw["logging"]["runs_dir"] = str(tmp_path / "runs")
    raw["mission"].update(mission or {})
    raw["planning"].update(planning or {})
    cfg_path = tmp_path / "vq2_config.toml"
    cfg_path.write_text(_dump_toml(raw))

    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet", "--config", str(cfg_path)],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=str(REPO_ROOT),
    )
    try:
        yield cfg_path, truth_port, proc
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=1.0)


def _stack(cfg_path):
    """The run_vq2 wiring, exploded so fault tests can wrap pieces of it."""
    cfg = load_config(cfg_path)
    vio = VisualInertialEstimator(dict(cfg.estimation))
    detector = GateDetector(dict(cfg.perception), attitude=vio.attitude_view())
    planner = GateRelativePlanner(dict(cfg.planning))
    controller = CascadeRateController(dict(cfg.control))
    mission = VQ2Mission(dict(cfg.mission_dict), planner=planner,
                         controller=controller)
    return vio, detector, planner, controller, mission


def _summary(run_dir: Path) -> dict:
    return json.loads((run_dir / "summary.json").read_text())


# ---- the hard gate --------------------------------------------------------------


def test_full_course_end_to_end_race_finished(tmp_path):
    with _sim(tmp_path, mission={"race_cap_s": 180.0}) as (cfg_path, truth_port, _):
        with TruthReceiver(truth_port) as truth:
            n_gates = len(truth.wait_gates(timeout=15.0)["gates"])

        run_dir = run_vq2(cfg_path, mode="training")

    s = _summary(run_dir)
    m = s["mission"]
    assert s["stop_reason"] == "race_finished", (
        f"stop={s['stop_reason']} detail={m['stop_detail']} "
        f"planner={m['planner_state']}/{m['planner_abort_reason']} "
        f"misses={m['planner_misses']} passed={s['gates_passed']}")
    assert s["finished"] is True
    assert s["gates_passed"] == n_gates
    assert m["mode"] == "training"
    splits = s["gate_splits"]
    assert [sp["index"] for sp in splits] == list(range(1, n_gates + 1))
    times = [sp["last_gate_race_time_ns"] for sp in splits]
    assert all(t > 0 for t in times), f"unstamped splits: {times}"
    assert times == sorted(times), f"splits not monotonic: {times}"
    # The §8.4 scale verdict must be in the bundle, and on fake_sim (whose
    # gates ARE the assumed 1.5/2.72 m squares) the ratio must sit near 1.0
    # (validated ~±10 % under racing motion, sim_findings2 §9).
    scale = s["scale_check"]
    assert scale, "scale_check missing from summary.json"
    for sq, v in scale.items():
        assert 0.75 < v["ratio"] < 1.25, f"scale[{sq}] = {v}"
    print(f"\nVQ2 e2e: {s['gates_passed']}/{n_gates} gates, "
          f"race {times[-1] / 1e9:.1f} s, misses={m['planner_misses']}, "
          f"splits={[round(t / 1e9, 1) for t in times]}")


# ---- forced terminal paths ------------------------------------------------------


def test_bringup_timeout_and_total_command_silence(tmp_path):
    with _sim(tmp_path, dead_camera=True,
              mission={"bringup_timeout_s": 5.0}) as (cfg_path, _, _p):
        run_dir = run_vq2(cfg_path, mode="training")

    s = _summary(run_dir)
    assert s["stop_reason"] == "bringup_timeout"
    assert s["gates_passed"] == 0
    # Start discipline, auditable: a run that never left bringup commanded
    # NOTHING (suppress_arm + override None + gated planner).
    cmds = (run_dir / "commands.jsonl").read_text().splitlines()
    assert cmds == [], f"commands sent during bringup: {cmds[:3]}"


def test_time_cap_counts_the_sim_clock_and_frames_save(tmp_path):
    frames_dir = tmp_path / "frames"
    with _sim(tmp_path, mission={"race_cap_s": 3.0}) as (cfg_path, _, _p):
        run_dir = run_vq2(cfg_path, mode="training", save_frames=frames_dir)

    s = _summary(run_dir)
    assert s["stop_reason"] == "time_cap"
    saved = list(frames_dir.glob("frame_*.jpg"))
    assert len(saved) > 30, f"only {len(saved)} frames saved"   # ~30 Hz unique


class _DroppingPerception:
    """Permanent vision loss N ms of race time in: process frames normally,
    then detect nothing forever (the frames still arrive — the DETECTOR going
    blind and the stream dying look identical to the estimator)."""

    def __init__(self, inner, drop_after_race_ms: float) -> None:
        self._inner = inner
        self._drop_after_ms = float(drop_after_race_ms)

    def process_frame(self, frame_id, image, sim_time_ns, state):
        rs = state.race_status
        if (rs.race_start_boot_time_ms >= 0
                and rs.sim_boot_time_ms - rs.race_start_boot_time_ms
                >= self._drop_after_ms):
            return []
        return self._inner.process_frame(frame_id, image, sim_time_ns, state)


def test_lost_visual_when_vision_dies_mid_race(tmp_path):
    with _sim(tmp_path, mission={"race_cap_s": 60.0, "recover_budget_s": 5.0}) \
            as (cfg_path, _, _p):
        vio, detector, planner, controller, mission = _stack(cfg_path)
        run_dir = run_pipeline(
            cfg_path,
            perception=_DroppingPerception(detector, drop_after_race_ms=6000),
            estimator=vio,
            planner=MissionGatedPlanner(planner, mission),
            controller=controller,
            mission=mission,
        )

    s = _summary(run_dir)
    assert s["stop_reason"] == "lost_visual", (
        f"stop={s['stop_reason']} detail={s['mission']['stop_detail']} "
        f"planner={s['mission']['planner_state']}")
    assert s["mission"]["planner_state"] == "search"   # held + scanned, never wandered


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v) if n > 1e-9 else (0.0, 0.0, 0.0)


class _MissInjectingController:
    """The Phase 5 fault through the pipeline: on the leg to the SECOND gate
    (the estimator is converged there — measured at gate 0 the pad-anchored
    error shaved the offset back inside the advancement bound and the "miss"
    was counted), drag the commanded crossing 3.8 m off-centre (ESTIMATE
    frame — the yaw datum is an arbitrary rotation of truth's) so the plane
    is crossed outside the sim's 3 m bound, until the planner notices."""

    LATERAL_M = 3.8

    def __init__(self, inner, planner) -> None:
        self._inner = inner
        self._planner = planner

    def step(self, estimate, setpoint, bridge):
        p = self._planner
        if (p.misses == 0 and p.gates_passed == 1
                and setpoint.velocity is not None
                and estimate.gate_position is not None
                and estimate.gate_normal is not None):
            gp, gn = estimate.gate_position, estimate.gate_normal
            perp = _unit((-gn[1], gn[0], 0.0))
            target = tuple(gi + self.LATERAL_M * pi + 1.0 * ni
                           for gi, pi, ni in zip(gp, perp, gn, strict=True))
            direction = _unit(tuple(t - x for t, x in
                                    zip(target, estimate.position, strict=True)))
            setpoint = Setpoint(position=target, yaw=setpoint.yaw, max_speed=3.0,
                                velocity=tuple(3.0 * d for d in direction))
        self._inner.step(estimate, setpoint, bridge)


def test_planner_abort_passes_through_as_the_stop_reason(tmp_path):
    # A generous recover budget: an injected-fault approach can lose the gate
    # from view and search mid-leg; the search must hand back to the fault
    # rather than time out before the crossing ever happens.
    with _sim(tmp_path, mission={"race_cap_s": 120.0, "recover_budget_s": 45.0},
              planning={"miss_retries": 0}) as (cfg_path, _, _p):
        vio, detector, planner, controller, mission = _stack(cfg_path)
        run_dir = run_pipeline(
            cfg_path,
            perception=detector,
            estimator=vio,
            planner=MissionGatedPlanner(planner, mission),
            controller=_MissInjectingController(controller, planner),
            mission=mission,
        )

    s = _summary(run_dir)
    assert s["stop_reason"] == "miss_retries_exhausted", (
        f"stop={s['stop_reason']} detail={s['mission']['stop_detail']} "
        f"misses={s['mission']['planner_misses']}")
    assert s["mission"]["planner_abort_reason"] == "miss_retries_exhausted"


def test_link_loss_when_the_sim_dies_mid_race(tmp_path):
    with _sim(tmp_path, mission={"race_cap_s": 120.0, "link_loss_s": 1.0}) \
            as (cfg_path, _, proc):
        vio, detector, planner, controller, mission = _stack(cfg_path)
        result: dict = {}

        def fly():
            result["run_dir"] = run_pipeline(
                cfg_path, perception=detector, estimator=vio,
                planner=MissionGatedPlanner(planner, mission),
                controller=controller, mission=mission,
            )

        th = threading.Thread(target=fly, daemon=True)
        th.start()
        deadline = time.monotonic() + 45.0
        while time.monotonic() < deadline and mission.phase != "race":
            time.sleep(0.2)
        assert mission.phase == "race", f"never raced (phase={mission.phase})"
        proc.kill()                      # IMU/link death, mid-flight
        th.join(timeout=30.0)
        assert not th.is_alive(), "pipeline did not stop after link death"

    s = _summary(result["run_dir"])
    assert s["stop_reason"] == "link_loss"
    assert "imu" in (s["mission"]["stop_detail"] or "")


def test_false_start_is_recognised_as_dsq_suspected(tmp_path):
    # The hop arms the mission's pre-start motion flag on the ACCEL channel (a
    # pure-translation false start has zero body rates — the realistic
    # pad-slide mode), so the FIRST frozen-index miss stops the run; no second
    # attempt is needed (after a frozen-index crossing the blind-drift regime
    # makes one structurally unlikely — docs/sim_findings2.md §11).
    with _sim(tmp_path, mission={"race_cap_s": 150.0}) as (cfg_path, _, _p):
        vio, detector, planner, controller, mission = _stack(cfg_path)

        def on_start(bridge):
            """Test-side sabotage on the pipeline's own bridge: thrust pulses
            DURING THE COUNTDOWN (never after — the pump checks received race
            status before every send) hop the drone off the pad past
            fake_sim's 5 cm false-start threshold; the index freezes."""

            def pump():
                deadline = time.monotonic() + 20.0
                while time.monotonic() < deadline:
                    rs = bridge.latest().race_status
                    if rs.race_start_boot_time_ms >= 0 and rs.sim_boot_time_ms > 0:
                        break
                    time.sleep(0.02)
                t_end = time.monotonic() + 0.6
                while time.monotonic() < t_end:
                    rs = bridge.latest().race_status
                    if rs.sim_boot_time_ms >= rs.race_start_boot_time_ms:
                        return           # countdown over — stop sabotaging
                    bridge.send_rates(0.0, 0.0, 0.0, 0.4)   # hop off the pad
                    time.sleep(0.03)
                bridge.send_rates(0.0, 0.0, 0.0, 0.0)       # settle back down

            threading.Thread(target=pump, daemon=True).start()

        run_dir = run_pipeline(
            cfg_path, perception=detector, estimator=vio,
            planner=MissionGatedPlanner(planner, mission),
            controller=controller, mission=mission, on_start=on_start,
        )

    s = _summary(run_dir)
    m = s["mission"]
    assert s["stop_reason"] == "dsq_suspected", (
        f"stop={s['stop_reason']} detail={m['stop_detail']} "
        f"misses={m['planner_misses']} passed={s['gates_passed']}")
    assert s["gates_passed"] == 0                      # the frozen index
    assert m["planner_misses"] >= 1
