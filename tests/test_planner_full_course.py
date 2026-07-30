"""GateRelativePlanner full-course hard gate (VQ2 Phase 5, plan2).

The complete estimator-flown stack: GateDetector -> DetectionRelay ->
VisualInertialEstimator -> GateRelativePlanner -> CascadeRateController fly
the 8-gate fake_sim v3 course end to end. Unlike the Phase 4 course test the
TRUTH CHANNEL NEVER GUIDES — it only injects the two required faults and
verifies them:

* a 1.5 s vision dropout starting at the second gate crossing (on top of the
  natural ~4.5 m through-gate blind zone), and
* an injected MISS: on one leg the commanded velocity is overridden (test-side
  fault, not planner output) to cross the gate plane outside the sim's 3 m
  lateral advancement bound, so `active_gate_index` does not increment and the
  planner must detect it, return, and re-approach slower.

The hard gate (plan2 Phase 5): all gates cleared on the estimator, both
faults recovered — the sim's `is_finished` (authoritative) plus a full
`active_gate_index` count is the completion evidence.
"""

from __future__ import annotations

import math
import time

from aigp.comms.vision_bridge import VisionBridge
from aigp.control import CascadeRateController
from aigp.estimation import VisualInertialEstimator
from aigp.perception import GateDetector, RibbonPerception, RibbonTracker
from aigp.pipeline import DetectionRelay
from aigp.planning import GateRelativePlanner, Setpoint
from test_vio_full_course import (  # noqa: F401 (fixture)
    LIVE_CONTROL,
    LIVE_ESTIMATION,
    _gate_relative_error,
    camera_sim,
)

LOOP_HZ = 90.0
COURSE_TIMEOUT_S = 210.0
BLACKOUT_AT_INDEX = 2        # idx reaching this -> 1.5 s vision dropout
BLACKOUT_S = 1.5
MISS_AT_INDEX = 4            # leg approaching gates[4] gets the lateral fault
# Aim this far off-centre in the ESTIMATE frame: past the 3 m advancement
# bound plus the Phase 4 worst-case gate-relative error (0.66 m), but no
# further — a wilder excursion turns the gate edge-on for seconds and the
# recovery becomes a blind-flight problem rather than a miss problem.
MISS_LATERAL_M = 3.8


def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v) if n > 1e-9 else (0.0, 0.0, 0.0)


def test_full_course_planner_flies_with_miss_and_dropout(camera_sim):  # noqa: F811
    bridge, truth, cam_port = camera_sim

    # The flight configuration (vq2.py wiring): ribbon tracker shared by the
    # planner (transit guidance) and the estimator (anchor-selection hint).
    ribbon = RibbonTracker({})
    vio = VisualInertialEstimator(dict(LIVE_ESTIMATION))   # hint unwired (§13.5)
    ribbon.bind_attitude(vio.corrected_attitude_view())
    detector = GateDetector({}, attitude=vio.attitude_view())
    relay = DetectionRelay(RibbonPerception(ribbon, detector))
    planner = GateRelativePlanner({}, ribbon=ribbon.heading_view())
    ctl = CascadeRateController(dict(LIVE_CONTROL))

    blackout_until = [0.0]
    blackout_fired = False

    def on_frame(frame_id, image, sim_time_ns):
        if time.monotonic() < blackout_until[0]:
            return
        relay.process(frame_id, image, sim_time_ns, bridge.latest())

    period = 1.0 / LOOP_HZ
    with VisionBridge(on_frame, host="127.0.0.1", port=cam_port):
        gates = truth.wait_gates(timeout=15.0)["gates"]
        n_gates = len(gates)

        # Countdown hold: the estimator runs (gate 0 anchors from the pad) but
        # the planner is never ticked — motion before race start is a DSQ.
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            snap = bridge.latest()
            vio.update(snap, relay.drain())
            rs = snap.race_status
            if 0 <= rs.race_start_boot_time_ms <= rs.sim_boot_time_ms:
                break
            time.sleep(period)
        rs = bridge.latest().race_status
        assert rs.race_start_boot_time_ms >= 0, "race never started"

        prev_idx = rs.active_gate_index
        splits: list[tuple[int, int]] = []       # (index reached, race ns)
        miss_active = False
        miss_lateral: float | None = None        # lateral offset of the fault crossing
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
                if idx == BLACKOUT_AT_INDEX:
                    blackout_until[0] = time.monotonic() + BLACKOUT_S
                    blackout_fired = True
                if idx == MISS_AT_INDEX:
                    miss_active = True

            sp = planner.next_setpoint(est, snap)

            # ---- injected miss (test-side fault): drag the crossing
            # off-centre past the 3 m advancement bound, then hand control
            # back and let the planner discover the miss. The fault target is
            # built from the ESTIMATE's anchored gate — the commanded velocity
            # is executed in the estimate frame, whose yaw datum is an
            # arbitrary rotation of truth's, so a truth-frame vector would fly
            # in the wrong direction entirely. Truth only VERIFIES the fault
            # (measures the lateral offset at the true plane crossing).
            s = truth.state()
            if miss_active and s is not None:
                c = gates[MISS_AT_INDEX]["centre"]
                n = gates[MISS_AT_INDEX]["normal"]
                signed = sum((p - ci) * ni
                             for p, ci, ni in zip(s["pos"], c, n, strict=True))
                if signed >= 0.2:
                    rel = [p - ci for p, ci in zip(s["pos"], c, strict=True)]
                    lat = [r - signed * ni for r, ni in zip(rel, n, strict=True)]
                    miss_lateral = math.sqrt(sum(v * v for v in lat))
                    miss_active = False
                elif (sp.velocity is not None and est.gate_position is not None
                      and est.gate_normal is not None):
                    gp, gn = est.gate_position, est.gate_normal
                    perp = _unit((-gn[1], gn[0], 0.0))
                    target = tuple(gi + MISS_LATERAL_M * pi + 1.0 * ni
                                   for gi, pi, ni in zip(gp, perp, gn,
                                                         strict=True))
                    direction = _unit(tuple(t - p for t, p in
                                            zip(target, est.position,
                                                strict=True)))
                    sp = Setpoint(position=target, yaw=sp.yaw, max_speed=3.0,
                                  velocity=tuple(3.0 * d for d in direction))

            if time.monotonic() >= next_dbg:      # progress trace (shown on failure)
                next_dbg += 5.0
                fx = None if est.fix_age_s is None else round(est.fix_age_s, 2)
                pe = tuple(round(v, 1) for v in est.position)
                pt = tuple(round(v, 1) for v in s["pos"]) if s else None
                rel = _gate_relative_error(est, s, gates) if s else None
                print(f"[{time.monotonic() - t0:5.1f}s] idx={idx} "
                      f"state={planner.state} fix={fx} "
                      f"sig={est.position_sigma_m:.2f} est={pe} true={pt} "
                      f"anchor={est.gate_index} "
                      f"rel={'None' if rel is None else f'{rel:.2f}'} "
                      f"miss={planner.misses}")

            ctl.step(est, sp, bridge)
            time.sleep(period)

    rs = bridge.latest().race_status

    # ---- the hard gate ---------------------------------------------------------
    assert miss_lateral is not None, "the miss fault never reached the plane"
    assert miss_lateral > 3.0, (
        f"fault crossing was inside the advancement bound ({miss_lateral:.2f} m) "
        f"— the sim may have counted it and the miss was never real"
    )
    assert blackout_fired, "the vision dropout was never injected"
    assert planner.misses >= 1, (
        "planner never detected the injected miss "
        f"(state={planner.state}, splits={splits})"
    )
    assert planner.abort_reason is None, (
        f"planner aborted: {planner.abort_reason} (misses={planner.misses})"
    )
    assert rs.active_gate_index == n_gates, (
        f"course incomplete: {rs.active_gate_index}/{n_gates} gates "
        f"(planner state={planner.state}, misses={planner.misses}, "
        f"splits={splits})"
    )
    assert rs.is_finished, "final crossing did not finish the race"
    print(f"\nplanner course: {n_gates} gates, misses={planner.misses}, "
          f"fault lateral {miss_lateral:.2f} m, "
          f"time {rs.race_finish_time_ns / 1e9:.1f} s, "
          f"splits={[(i, round(t / 1e9, 1)) for i, t in splits]}")
