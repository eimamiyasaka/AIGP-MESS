"""Ribbon-primary transit hard gate (sim_findings2 §13).

The hard course reproduces the measured live gate-3->4 stall offline: a
~7.8 m short leg into a ~110 deg turn, then a ~30 m leg whose gate is outside
the look-through cone for the whole approach and subtends ~16 px from the
turn (test_fake_sim_course.py proves the geometry). No injected faults — the
turn IS the fault. The full flight stack (ribbon tracker + detector + vio +
transit planner + controller) must carry the turn on the ribbon: the pass
evidence is all gates crossed AND the planner observed in TRANSIT on the
blind leg while the estimator held no anchor for part of it.
"""

from __future__ import annotations

import subprocess
import sys
import time

import pytest

from aigp.comms.mavlink_bridge import MAVLinkBridge
from aigp.comms.vision_bridge import VisionBridge
from aigp.control import CascadeRateController
from aigp.estimation import VisualInertialEstimator
from aigp.perception import GateDetector, RibbonPerception, RibbonTracker
from aigp.pipeline import DetectionRelay
from aigp.planning import GateRelativePlanner
from test_vio_full_course import (  # noqa: F401
    FAKE_SIM,
    LIVE_CONTROL,
    LIVE_ESTIMATION,
    REPO_ROOT,
    _free_port,
)
from truthlink import TruthReceiver

LOOP_HZ = 90.0
COURSE_TIMEOUT_S = 180.0
TURN_LEG_INDEX = 4           # pursuing gates[4]: the post-turn blind leg


@pytest.fixture
def hard_camera_sim():
    """fake_sim --camera --course hard on free ports."""
    mav_port = _free_port()
    cam_port = _free_port()
    truth_port = _free_port()
    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet", "--camera", "--course", "hard",
         "--udp-url", f"udpout:127.0.0.1:{mav_port}",
         "--camera-port", str(cam_port),
         "--truth-port", str(truth_port)],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=str(REPO_ROOT),
    )
    try:
        with TruthReceiver(truth_port) as truth, MAVLinkBridge(
            f"udpin:127.0.0.1:{mav_port}", system_id=1, component_id=191,
        ) as bridge:
            yield bridge, truth, cam_port
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=1.0)


@pytest.mark.xfail(
    strict=False,
    reason="Pre-existing launch transient (sim_findings2 §13.5): the pad "
    "slide leaves 1.6-4.2 m of true lateral error at the gate-0 plane — a "
    "coin-flip against the sim's 3 m advancement bound — before the blind "
    "turn is even reached. The bare planner loop here also skips the "
    "mission's hold/launch discipline that live flights use (live attempts "
    "crossed gate 0 reliably through VQ2Mission). Keep this test as the "
    "target gate for the launch-transient investigation; rebuild it on the "
    "mission harness (test_vq2_end_to_end pattern) as part of that work.")
def test_hard_course_blind_turn_rides_the_ribbon(hard_camera_sim):
    bridge, truth, cam_port = hard_camera_sim

    ribbon = RibbonTracker({})
    vio = VisualInertialEstimator(dict(LIVE_ESTIMATION))   # hint unwired (§13.5)
    ribbon.bind_attitude(vio.corrected_attitude_view())
    detector = GateDetector({}, attitude=vio.attitude_view())
    relay = DetectionRelay(RibbonPerception(ribbon, detector))
    planner = GateRelativePlanner({}, ribbon=ribbon.heading_view())
    ctl = CascadeRateController(dict(LIVE_CONTROL))

    def on_frame(frame_id, image, sim_time_ns):
        relay.process(frame_id, image, sim_time_ns, bridge.latest())

    period = 1.0 / LOOP_HZ
    with VisionBridge(on_frame, host="127.0.0.1", port=cam_port):
        gates = truth.wait_gates(timeout=15.0)["gates"]
        n_gates = len(gates)
        assert n_gates == 6, f"hard course expected: {n_gates} gates"

        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            snap = bridge.latest()
            vio.update(snap, relay.drain())
            rs = snap.race_status
            if 0 <= rs.race_start_boot_time_ms <= rs.sim_boot_time_ms:
                break
            time.sleep(period)
        assert bridge.latest().race_status.race_start_boot_time_ms >= 0

        prev_idx = bridge.latest().race_status.active_gate_index
        splits: list[tuple[int, int]] = []
        turn_states: set[str] = set()
        turn_anchorless = False
        t0 = time.monotonic()
        next_dbg = t0
        deadline = t0 + COURSE_TIMEOUT_S

        while time.monotonic() < deadline:
            snap = bridge.latest()
            est = vio.update(snap, relay.drain())
            rs = snap.race_status
            if rs.is_finished:
                break
            idx = rs.active_gate_index
            if idx > prev_idx:
                splits.append((idx, rs.last_gate_race_time))
                prev_idx = idx
            if idx == TURN_LEG_INDEX:
                turn_states.add(planner.state)
                if est.gate_position is None:
                    turn_anchorless = True

            sp = planner.next_setpoint(est, snap)

            if time.monotonic() >= next_dbg:
                next_dbg += 5.0
                s = truth.state()
                fx = None if est.fix_age_s is None else round(est.fix_age_s, 2)
                print(f"[{time.monotonic() - t0:5.1f}s] idx={idx} "
                      f"state={planner.state} fix={fx} "
                      f"sig={est.position_sigma_m:.2f} "
                      f"est={tuple(round(v, 1) for v in est.position)} "
                      f"true={tuple(round(v, 1) for v in s['pos']) if s else None} "
                      f"anchor={est.gate_index}")

            ctl.step(est, sp, bridge)
            time.sleep(period)

    rs = bridge.latest().race_status

    assert planner.abort_reason is None, (
        f"planner aborted: {planner.abort_reason} (misses={planner.misses})"
    )
    assert rs.active_gate_index == n_gates, (
        f"course incomplete: {rs.active_gate_index}/{n_gates} gates "
        f"(state={planner.state}, misses={planner.misses}, splits={splits})"
    )
    assert rs.is_finished, "final crossing did not finish the race"
    assert "transit" in turn_states, (
        f"the blind leg never rode the ribbon (states seen: {turn_states})"
    )
    assert turn_anchorless, (
        "the estimator held an anchor through the whole turn — the blind-leg "
        "acquisition was never actually exercised"
    )
    print(f"\nhard course: {n_gates} gates, misses={planner.misses}, "
          f"time {rs.race_finish_time_ns / 1e9:.1f} s, "
          f"turn states={turn_states}, "
          f"splits={[(i, round(t / 1e9, 1)) for i, t in splits]}")
