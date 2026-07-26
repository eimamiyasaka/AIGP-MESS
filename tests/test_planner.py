"""WaypointPlanner (VQ1 Phase 4) — route geometry, index-authoritative sequencing,
miss/retry/abort, plus the closed-loop gate on fake_sim.

Unit tests drive the planner with synthetic VehicleState/StateEstimate built from
the RECORDED real gate table (docs/sim_findings.md §1) — geometry is hand-checked
against those poses. The closed-loop test flies the Phase 4 gate: planner +
CascadeRateController clear all 6 gates on fake_sim v2 and recover a deliberately
injected miss (the planner's view of active_gate_index is suppressed for one gate
until it has flown the return-and-retry sequence).
"""

from __future__ import annotations

import math
import time
from dataclasses import replace
from pathlib import Path

import pytest

from aigp.control import CascadeRateController
from aigp.estimation import PoseTelemetryEstimator, StateEstimate
from aigp.planning import Setpoint, WaypointPlanner, _build_route, _validate_gates
from aigp.settings import PlanningConfig, load_config
from aigp.state.vehicle_state import GateInfo, RaceStatus, VehicleState
from test_controller import _run_cascade, _speed
from test_fake_sim_dynamics import _wait_start, bridge_and_sim  # noqa: F401 (fixture)

DEFAULT_CFG = Path(__file__).resolve().parent.parent / "config" / "default.toml"

# The recorded real 6-gate map (docs/sim_findings.md §1, Session 2b) — the unit
# tests' ground truth. The planner itself must always read the map from track
# data; only the tests may hardcode it.
GATES = tuple(
    GateInfo(gate_id=i, position_ned=pos, orientation_ned=(0.707, 0.0, 0.0, 0.707),
             width=2.72, height=2.72)
    for i, pos in enumerate([
        (-23.30, -0.40, -0.03),
        (-46.89, -2.50, 5.07),
        (-74.59, 1.20, 13.67),
        (-111.49, -5.10, 24.57),
        (-135.49, -0.80, 25.36),
        (-159.19, -4.40, 25.97),
    ])
)


def _pcfg(**overrides) -> PlanningConfig:
    return PlanningConfig(hover_x=0.0, hover_y=0.0, hover_z=-2.0, hover_yaw=0.0,
                          **overrides)


def _est(position=(0.0, 0.0, -2.0), yaw=-math.pi) -> StateEstimate:
    return StateEstimate(position=position, velocity=(0.0, 0.0, 0.0),
                         attitude_rpy=(0.0, 0.0, yaw))


def _vs(index: int = 0, gates: tuple[GateInfo, ...] = GATES) -> VehicleState:
    return VehicleState(race_status=RaceStatus(active_gate_index=index,
                                               race_start_boot_time_ms=0),
                        track_gates=gates)


# ---- route construction (hand-checked against the recorded map) -----------------


def test_route_geometry_from_recorded_map():
    legs = _build_route(GATES, (0.0, 0.0, 0.02), _pcfg())
    assert len(legs) == 6
    # Every gate faces along x and the course runs toward -x, so every near-side
    # normal must be +x (oriented toward the previous route point).
    for leg in legs:
        assert leg.normal == pytest.approx((1.0, 0.0, 0.0), abs=1e-3)
    # Gate 0, hand-computed: centre (-23.30, -0.40, -0.03) aimed 0.5 m up,
    # approach 4 m on the +x (pad) side, exit 3 m past.
    assert legs[0].centre == pytest.approx((-23.30, -0.40, -0.53), abs=1e-3)
    assert legs[0].approach == pytest.approx((-19.30, -0.40, -0.53), abs=1e-2)
    assert legs[0].exit == pytest.approx((-26.30, -0.40, -0.53), abs=1e-2)
    # Gate 5, hand-computed.
    assert legs[5].approach == pytest.approx((-155.19, -4.40, 25.47), abs=1e-2)
    assert legs[5].exit == pytest.approx((-162.19, -4.40, 25.47), abs=1e-2)
    # The aim height stays inside the 1.5 m inner square (half-height 0.75 m).
    for leg, gate in zip(legs, GATES, strict=True):
        assert abs(leg.centre[2] - gate.position_ned[2]) < 0.75


def test_route_read_from_track_data_not_hardcoded():
    """A shifted map must shift the route — the planner flies what the sim sent."""
    shifted = tuple(replace(g, position_ned=(g.position_ned[0], g.position_ned[1] + 2.0,
                                             g.position_ned[2]))
                    for g in GATES)
    legs = _build_route(shifted, (0.0, 0.0, 0.02), _pcfg())
    assert legs[0].approach[1] == pytest.approx(-0.40 + 2.0, abs=1e-2)


# ---- map validation -------------------------------------------------------------


def test_wrong_gate_count_aborts_before_moving():
    planner = WaypointPlanner(_pcfg())
    sp = planner.next_setpoint(_est(), _vs(gates=GATES[:5]))
    assert planner.phase == "abort"
    assert "expected 6" in planner.abort_reason
    assert sp.position == (0.0, 0.0, -2.0), "must hold, not fly, on a bad map"
    # An abort is terminal for the planner — a later good map must not revive it.
    sp2 = planner.next_setpoint(_est(position=(5.0, 5.0, -2.0)), _vs())
    assert planner.phase == "abort" and sp2.position == (0.0, 0.0, -2.0)


def test_implausible_pose_aborts():
    bad = (replace(GATES[0], position_ned=(float("nan"), 0.0, 0.0)),) + GATES[1:]
    planner = WaypointPlanner(_pcfg())
    planner.next_setpoint(_est(), _vs(gates=bad))
    assert planner.phase == "abort" and "non-finite" in planner.abort_reason
    assert _validate_gates(GATES, 6) is None


def test_no_gates_yet_holds_position():
    planner = WaypointPlanner(_pcfg())
    sp = planner.next_setpoint(_est(position=(1.0, 2.0, -2.0)), _vs(gates=()))
    assert planner.phase == "init"
    assert sp.position == (1.0, 2.0, -2.0)


# ---- sequencing: the index is authoritative -------------------------------------


def test_leg_advances_on_index_increment_not_proximity():
    planner = WaypointPlanner(_pcfg())
    sp = planner.next_setpoint(_est(), _vs(index=0))
    assert planner.phase == "approach" and sp.position == pytest.approx(
        (-19.30, -0.40, -0.53), abs=1e-2)
    assert sp.max_speed == pytest.approx(3.0)

    # Arriving at the approach point starts the crossing leg (slow, through to
    # the exit point, yaw facing the gate: -x -> pi).
    sp = planner.next_setpoint(_est(position=(-19.30, -0.40, -0.53)), _vs(index=0))
    assert planner.phase == "cross"
    assert sp.position == pytest.approx((-26.30, -0.40, -0.53), abs=1e-2)
    assert sp.max_speed == pytest.approx(1.5)
    assert abs(abs(sp.yaw) - math.pi) < 1e-2

    # Sitting near the gate CENTRE does not advance anything — only the index does.
    sp = planner.next_setpoint(_est(position=(-23.30, -0.40, -0.53)), _vs(index=0))
    assert planner.current_gate == 0 and planner.phase == "cross"

    # Index increment -> next gate's approach, regardless of position.
    sp = planner.next_setpoint(_est(position=(-24.0, -0.40, -0.53)), _vs(index=1))
    assert planner.current_gate == 1 and planner.phase == "approach"
    assert sp.position == pytest.approx((-42.89, -2.50, 4.57), abs=1e-2)


def test_base_index_offset_survives_nonzero_start():
    """active_gate_index never rewinds across resets (measured) — passes must be
    counted relative to the index seen at route build."""
    planner = WaypointPlanner(_pcfg())
    planner.next_setpoint(_est(), _vs(index=4))
    assert planner.current_gate == 0
    planner.next_setpoint(_est(), _vs(index=4))
    assert planner.current_gate == 0
    planner.next_setpoint(_est(), _vs(index=5))
    assert planner.current_gate == 1


def test_index_jump_skips_ahead():
    planner = WaypointPlanner(_pcfg())
    planner.next_setpoint(_est(), _vs(index=0))
    planner.next_setpoint(_est(), _vs(index=3))
    assert planner.current_gate == 3 and planner.phase == "approach"


def test_route_complete_hovers_at_final_exit():
    planner = WaypointPlanner(_pcfg())
    planner.next_setpoint(_est(), _vs(index=0))
    sp = planner.next_setpoint(_est(position=(-160.0, -4.4, 25.5)), _vs(index=6))
    assert planner.complete
    assert sp.position == pytest.approx((-162.19, -4.40, 25.47), abs=1e-2)
    # Stays hovering there.
    sp2 = planner.next_setpoint(_est(position=(-162.0, -4.4, 25.5)), _vs(index=6))
    assert sp2 == sp


# ---- miss -> return -> retry -> abort -------------------------------------------


def test_miss_returns_to_approach_and_reruns_slower():
    planner = WaypointPlanner(_pcfg())
    planner.next_setpoint(_est(), _vs(index=0))
    planner.next_setpoint(_est(position=(-19.30, -0.40, -0.53)), _vs(index=0))
    assert planner.phase == "cross"

    # Reach the exit point with the index still 0: that is a MISS.
    sp = planner.next_setpoint(_est(position=(-26.30, -0.40, -0.53)), _vs(index=0))
    assert planner.phase == "return" and planner.retry_count == 1
    assert sp.position == pytest.approx((-19.30, -0.40, -0.53), abs=1e-2)
    assert sp.max_speed == pytest.approx(0.8), "the return leg flies at retry speed"

    # Back at the approach point -> re-run the crossing, slower.
    sp = planner.next_setpoint(_est(position=(-19.30, -0.40, -0.53)), _vs(index=0))
    assert planner.phase == "cross"
    assert sp.max_speed == pytest.approx(0.8), "the re-run crossing flies slower"

    # This time the index advances mid-crossing -> recovered, on to gate 1.
    planner.next_setpoint(_est(position=(-25.0, -0.40, -0.53)), _vs(index=1))
    assert planner.current_gate == 1 and planner.retry_count == 0


def test_bounded_retries_then_abort():
    planner = WaypointPlanner(_pcfg(max_retries=2))
    planner.next_setpoint(_est(), _vs(index=0))
    for attempt in range(3):
        planner.next_setpoint(_est(position=(-19.30, -0.40, -0.53)), _vs(index=0))
        assert planner.phase == "cross", f"attempt {attempt}"
        planner.next_setpoint(_est(position=(-26.30, -0.40, -0.53)), _vs(index=0))
    assert planner.phase == "abort"
    assert "gate 0" in planner.abort_reason and "retries" in planner.abort_reason
    assert not planner.complete


# ---- closed loop on fake_sim (the Phase 4 offline gate) -------------------------


def test_full_course_with_injected_miss(bridge_and_sim):  # noqa: F811
    """Planner + controller clear all 6 gates on fake_sim v2 AND recover an
    injected miss: while passing gate 2 the planner's view of active_gate_index
    is frozen at 2, forcing miss -> return -> slower re-run; the suppression
    lifts only once the retry crossing is underway."""
    bridge, collisions = bridge_and_sim
    _wait_start(bridge)

    cfg = load_config(DEFAULT_CFG)
    ctl = CascadeRateController(cfg.control)
    est = PoseTelemetryEstimator()
    planner = WaypointPlanner(cfg.planning)

    # Takeoff to 2 m first — bring-up is the Phase 5 mission's job, done by hand
    # here exactly like the Phase 3 gate test.
    hover_sp = Setpoint(position=(0.0, 0.0, -2.0), yaw=-math.pi)
    ok = _run_cascade(
        bridge, ctl, est, hover_sp, 15.0,
        settle=lambda e: math.dist(e.position, hover_sp.position) < 0.3
        and _speed(e) < 0.3,
    )
    assert ok, "takeoff never settled"
    scrapes_after_takeoff = len(collisions)

    suppressing = False
    suppression_done = False
    saw_return = False
    observed: list[int] = []
    period = 1.0 / 90.0
    deadline = time.monotonic() + 180.0
    while time.monotonic() < deadline:
        snap = bridge.latest()
        true_idx = snap.race_status.active_gate_index
        if not observed or true_idx != observed[-1]:
            observed.append(true_idx)

        # Inject the miss: hide the gate-2 pass until the retry crossing runs.
        if true_idx >= 3 and not suppression_done:
            suppressing = True
        if suppressing and planner.retry_count >= 1 and planner.phase == "cross":
            suppressing = False
            suppression_done = True
        planner_snap = snap
        if suppressing:
            planner_snap = replace(
                snap, race_status=replace(snap.race_status, active_gate_index=2))

        e = est.update(snap, [])
        sp = planner.next_setpoint(e, planner_snap)
        ctl.step(e, sp, bridge)
        if planner.phase == "return":
            saw_return = True
        assert planner.phase != "abort", f"planner aborted: {planner.abort_reason}"
        if snap.race_status.is_finished:
            break
        time.sleep(period)

    snap = bridge.latest()
    assert snap.race_status.is_finished, (
        f"course not finished in time: idx={snap.race_status.active_gate_index} "
        f"planner={planner.phase}/{planner.current_gate} pos={snap.position_ned}"
    )
    assert observed == sorted(observed), f"gate index went backwards: {observed}"
    assert snap.race_status.active_gate_index == 6
    assert suppression_done and saw_return, "the injected miss was never exercised"

    # One more planner tick with the true (unsuppressed) index: route complete.
    planner.next_setpoint(est.update(snap, []), snap)
    assert planner.complete

    assert len(collisions) == scrapes_after_takeoff, (
        f"ground contact after takeoff: {len(collisions) - scrapes_after_takeoff} scrapes"
    )
