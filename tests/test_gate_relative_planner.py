"""GateRelativePlanner guidance-law unit tests (VQ2 Phase 5) — pure, no sim.

Covers the aim-point geometry on both sides of the switch boundary (including
the measured approach-point deadlock guard), vision-health speed modulation
and the blind-zone constant-speed lock, the yaw policy, the anchor-gap
coast->search ladder, active_gate_index sequencing, and the miss ->
bounded-retry -> reasoned-abort machine. The closed-loop behaviour lives in
tests/test_planner_full_course.py.
"""

from __future__ import annotations

import math

import pytest

from aigp.estimation import StateEstimate
from aigp.planning import GateRelativePlanner, Setpoint
from aigp.planning.gate_relative import (
    ABORT,
    COAST,
    MISS_RETURN,
    PURSUE,
    SEARCH,
    TAKEOFF,
)
from aigp.state.vehicle_state import RaceStatus, VehicleState

GATE = (20.0, 0.0, -2.0)
NORMAL = (1.0, 0.0, 0.0)


def _est(pos, *, gate=GATE, normal=NORMAL, fix_age=0.1, sigma=0.3,
         vel=(0.0, 0.0, 0.0), yaw=0.0, stale=False) -> StateEstimate:
    return StateEstimate(
        position=pos, velocity=vel, attitude_rpy=(0.0, 0.0, yaw), stale=stale,
        fix_age_s=fix_age, position_sigma_m=sigma,
        gate_index=0 if gate is not None else None,
        gate_position=gate, gate_normal=normal,
    )


def _vs(idx: int = 0) -> VehicleState:
    return VehicleState(race_status=RaceStatus(
        sim_boot_time_ms=10_000, race_start_boot_time_ms=1_000,
        active_gate_index=idx))


def _planner(t, **cfg) -> GateRelativePlanner:
    return GateRelativePlanner(cfg or None, clock=lambda: t[0])


def _flying(t, est0, **cfg) -> GateRelativePlanner:
    """Planner driven through takeoff so the next tick is PURSUE-side logic."""
    p = _planner(t, **cfg)
    sp = p.next_setpoint(est0, _vs())
    assert p.state == TAKEOFF and sp.velocity is None
    done = _est(sp.position, gate=est0.gate_position, normal=est0.gate_normal,
                fix_age=est0.fix_age_s, sigma=est0.position_sigma_m)
    p.next_setpoint(done, _vs())
    return p


def _speed(sp: Setpoint) -> float:
    assert sp.velocity is not None
    return math.sqrt(sum(v * v for v in sp.velocity))


# ---- takeoff --------------------------------------------------------------------


def test_takeoff_is_position_mode_below_gate_height():
    t = [0.0]
    p = _planner(t)
    sp = p.next_setpoint(_est((1.0, 2.0, -0.5)), _vs())
    assert p.state == TAKEOFF
    assert sp.velocity is None, "takeoff is exactly what position mode is for"
    assert sp.position == pytest.approx((1.0, 2.0, -2.0))  # 1.5 m climb
    assert sp.max_speed == pytest.approx(1.5)


def test_takeoff_hands_over_to_pursuit_when_settled():
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -0.5)))
    assert p.state == PURSUE


def test_takeoff_times_out_into_pursuit():
    """An estimator-flown hover wanders with the datum's random walk — the
    takeoff must not fight it forever."""
    t = [100.0]
    p = _planner(t)
    p.next_setpoint(_est((0.0, 0.0, -0.5)), _vs())
    t[0] += 9.0
    p.next_setpoint(_est((1.5, 1.0, -1.2)), _vs())   # nowhere near settled
    assert p.state == PURSUE


def test_search_rebase_hold_point_on_estimate_jump():
    """A post-blackout correction can teleport the estimate many metres in a
    tick; chasing the pre-jump hold point at full tilt is a runaway."""
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0), gate=None, normal=None))
    assert p.state == SEARCH
    sp = p.next_setpoint(_est((40.0, -10.0, -2.0), gate=None, normal=None), _vs())
    assert sp.position == pytest.approx((40.0, -10.0, -2.0))


# ---- pursuit geometry -----------------------------------------------------------


def test_far_approach_aims_at_approach_point_below_the_gate_line():
    """The approach aim sits approach_below_m UNDER the centre (the 20°
    camera up-tilt bottom-clips a level approach from ~7-8 m — the measured
    cause of both live crashes, sim_findings2 §12), and the vertical error
    converges first (capped vz, horizontal takes the rest of the budget)."""
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((0.0, 0.0, -2.0)), _vs())
    assert sp.position == pytest.approx((16.0, 0.0, -1.2))  # centre-4n, 0.8 low
    assert sp.velocity is not None
    assert sp.velocity[2] == pytest.approx(1.2)             # descend at the cap
    assert sp.velocity[1] == pytest.approx(0.0)
    assert _speed(sp) == pytest.approx(3.0)


def test_approach_at_target_altitude_flies_level_at_full_speed():
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((2.0, 0.0, -1.2)), _vs())     # already 0.8 low
    assert sp.velocity is not None
    assert sp.velocity[2] == pytest.approx(0.0)
    assert sp.velocity[0] == pytest.approx(3.0)


def test_low_gate_approach_clamps_to_the_floor_margin():
    """The real gate 0 centre is ~0.65 m above pad level: centre + 0.8 m
    below would be underground. Clamp to floor_margin_m above local origin."""
    t = [0.0]
    low_gate = (10.7, 0.0, -0.65)
    p = _flying(t, _est((0.0, 0.0, -1.5), gate=low_gate))
    sp = p.next_setpoint(_est((0.0, 0.0, -1.5), gate=low_gate), _vs())
    assert sp.position[2] == pytest.approx(-0.35)           # not -0.65+0.8=+0.15


def test_off_axis_approach_aligns_with_gate_axis_first():
    """From 10 m beside the course line the velocity must point at the
    APPROACH point (pulling onto the axis), not at the gate centre — direct
    pursuit measurably cuts the corner into the 3 m advancement bound."""
    t = [0.0]
    p = _flying(t, _est((0.0, 10.0, -2.0)))
    sp = p.next_setpoint(_est((0.0, 10.0, -2.0)), _vs())
    assert sp.position == pytest.approx((16.0, 0.0, -1.2))
    assert sp.velocity is not None and sp.velocity[1] < -1.0
    # Camera on the gate: yaw faces the centre, not the flight direction.
    assert sp.yaw == pytest.approx(math.atan2(-10.0, 20.0))


def test_inside_switch_aims_at_through_point():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((16.5, 0.0, -2.0)), _vs(idx=1))  # d = -3.5
    assert sp.position == pytest.approx((25.0, 0.0, -2.0))  # centre + 5*normal
    assert _speed(sp) == pytest.approx(3.0)


def test_approach_point_is_not_a_deadlock():
    """Sitting exactly ON the approach point (d = -4.0, inside the -4.5
    switch) must command full crossing speed through the gate — the measured
    deadlock parked the drone here when the switch sat at the aim point."""
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((16.0, 0.0, -2.0)), _vs(idx=1))
    assert sp.position == pytest.approx((25.0, 0.0, -2.0))
    assert sp.velocity is not None and sp.velocity[0] == pytest.approx(3.0)


# ---- speed modulation -----------------------------------------------------------


def test_stale_fix_slows_the_approach():
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0)))
    fresh = p.next_setpoint(_est((0.0, 0.0, -2.0), fix_age=0.1), _vs())
    old = p.next_setpoint(_est((0.0, 0.0, -2.0), fix_age=3.0), _vs())
    assert _speed(old) == pytest.approx(1.0)   # cruise * (1.0 / 3.0)
    assert _speed(old) < _speed(fresh)


def test_never_fixed_crawls_at_floor_speed():
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((0.0, 0.0, -2.0), fix_age=None), _vs())
    assert _speed(sp) == pytest.approx(0.8)


def test_high_sigma_slows_the_approach():
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((0.0, 0.0, -2.0), sigma=6.0), _vs())
    assert _speed(sp) == pytest.approx(max(0.8, 3.0 * 1.5 / 6.0))


def test_blind_zone_never_throttles_on_vision_health():
    """Inside the switch the fix is necessarily aging (the gate border-clips
    from ~4.5 m) — braking there lengthens the blind window and corrupts the
    Mahony attitude at near-hover |f|. Speed must stay locked (fix age below
    the give-up timeout; past it, pursuit is abandoned outright)."""
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((17.0, 0.0, -2.0), fix_age=2.5, sigma=6.0), _vs(idx=1))
    assert _speed(sp) == pytest.approx(3.0)


def test_long_stale_fix_abandons_pursuit_for_search():
    """Throttling bounds the speed of a blind pursuit but not its duration —
    past fix_timeout_s the anchor is a fiction and the planner must hold and
    scan, and search must not bounce back until the fix is FRESH again."""
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((0.0, 0.0, -2.0), fix_age=5.0), _vs())
    assert p.state == SEARCH and sp.velocity is None
    p.next_setpoint(_est((0.0, 0.0, -2.0), fix_age=5.1), _vs())
    assert p.state == SEARCH, "anchor presence alone must not exit search"
    sp = p.next_setpoint(_est((0.0, 0.0, -2.0), fix_age=0.1), _vs())
    assert p.state == PURSUE and sp.velocity is not None


def test_stale_fix_inside_switch_completes_the_crossing():
    """Regression for the slow scale-run crash (sim_findings2 §13): inside the
    switch the fix gap IS the through-gate blind zone, and at low speed it
    outlives fix_timeout_s. Abandoning there parks a search-hold against the
    gate frame (measured clip -> tumble -> 6 kg*m/s strike). The crossing must
    continue; only an OUTSIDE-switch stale fix abandons."""
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((17.0, 0.0, -2.0), fix_age=5.0), _vs(idx=1))  # d = -3
    assert p.state == PURSUE and sp.velocity is not None
    assert _speed(sp) == pytest.approx(3.0), "blind-zone speed stays locked"


# ---- yaw policy -----------------------------------------------------------------


def test_yaw_snaps_to_gate_normal_near_the_plane():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)),
                )
    sp = p.next_setpoint(
        _est((18.0, 0.0, -2.0), normal=(0.0, 1.0, 0.0)), _vs())
    assert sp.yaw == pytest.approx(math.pi / 2)


# ---- anchor-gap ladder: coast -> hold -> scan -----------------------------------


def test_anchor_gap_coasts_last_velocity_then_searches():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((16.0, 0.0, -2.0)), _vs())
    last_vel = sp.velocity

    # Anchor drops (through-gate handover window): coast the last command.
    sp = p.next_setpoint(_est((17.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == COAST
    assert sp.velocity == pytest.approx(last_vel)

    # Still nothing after the timeout: hold position...
    t[0] += 2.5
    sp = p.next_setpoint(_est((20.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == SEARCH
    assert sp.velocity is None
    hold = sp.position
    yaw0 = sp.yaw

    # ...and yaw-scan once the search delay elapses.
    t[0] += 3.0
    sp = p.next_setpoint(_est((20.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert sp.position == pytest.approx(hold)
    assert sp.yaw == pytest.approx(yaw0 + 0.5 * 1.0)  # scan_rate * (elapsed - delay)


def test_reacquisition_leaves_search():
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0), gate=None, normal=None))
    assert p.state == SEARCH   # never anchored: no coast, straight to hold
    sp = p.next_setpoint(_est((0.0, 0.0, -2.0)), _vs())
    assert p.state == PURSUE
    assert sp.velocity is not None


# ---- sequencing -----------------------------------------------------------------


def test_index_increment_confirms_pass_and_clears_miss_timer():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    p.next_setpoint(_est((20.5, 0.0, -2.0)), _vs())      # d >= 0: timer starts
    t[0] += 0.4                                          # within grace
    p.next_setpoint(_est((21.5, 0.0, -2.0)), _vs(idx=1))
    assert p.gates_passed == 1
    assert p.state == PURSUE and p.misses == 0
    t[0] += 2.0                                          # grace would have expired
    p.next_setpoint(_est((22.0, 0.0, -2.0), gate=(45.0, 0.0, -2.0)), _vs(idx=1))
    assert p.misses == 0, "confirmed pass must clear the miss timer"


def test_route_start_index_is_the_baseline():
    t = [0.0]
    p = _planner(t)
    p.next_setpoint(_est((0.0, 0.0, -2.0)), _vs(idx=3))
    assert p.gates_passed == 0


# ---- miss handling --------------------------------------------------------------


def _drive_to_miss(t, p, pos=(21.0, 0.0, -2.0)):
    p.next_setpoint(_est(pos), _vs())          # d >= 0: timer starts
    t[0] += 1.5                                # grace (1.2 s) expires
    return p.next_setpoint(_est(pos), _vs())


def test_miss_detected_returns_to_approach_side_slower():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = _drive_to_miss(t, p)
    assert p.state == MISS_RETURN and p.misses == 1
    # Position mode, reduced speed, aiming beyond the approach point, camera
    # turned back onto the gate.
    assert sp.velocity is None
    assert sp.max_speed == pytest.approx(1.5)
    assert sp.position == pytest.approx((14.0, 0.0, -2.0))  # centre - (4+2)*n
    assert abs(_wrap := math.atan2(0.0 - 0.0, 20.0 - 21.0)) == pytest.approx(math.pi)
    assert sp.yaw == pytest.approx(_wrap)

    # Back past the switch distance: pursuit resumes at the retry speed.
    sp = p.next_setpoint(_est((14.5, 0.0, -2.0)), _vs())
    assert p.state == PURSUE
    assert _speed(sp) == pytest.approx(3.0 * 0.6)


def test_via_offset_applied_far_and_tapered_at_switch():
    """§13.18 course-memory avoidance: the approach aim shifts cross-track
    (+ = left of track = (-n_y, n_x)) by the full via magnitude far out and
    tapers to zero by the switch distance — crossing geometry untouched."""
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0)), course_hints_via={"0": 2.0})
    sp = p.next_setpoint(_est((5.0, 0.0, -2.0)), _vs())   # d = -15: full offset
    assert sp.position[1] == pytest.approx(2.0), "full via offset expected far out"
    sp = p.next_setpoint(_est((14.5, 0.0, -2.0)), _vs())  # d = -5.5: w = 0.25
    assert sp.position[1] == pytest.approx(0.5), "via must taper near the switch"
    sp = p.next_setpoint(_est((16.0, 0.0, -2.0)), _vs())  # inside switch: through aim
    assert sp.position[1] == pytest.approx(0.0), "no offset inside the switch"


def test_per_leg_geometry_shrinks_switch_on_short_legs():
    """§13.20: a fixed 6.5 m switch on an 8.2 m leg enters crossing mode
    1.7 m after the previous gate, mid-turn (runs 51-60 g2 misses). With the
    leg known from course memory, switch = leg_frac x leg (floored) and the
    approach offset tracks just inside it; hint-less gates keep config
    geometry."""
    t = [0.0]
    p = _flying(t, _est((0.0, 0.0, -2.0)),
                approach_offset_m=6.0, switch_distance_m=6.5,
                course_hints_legs={"0": [8.0, 1.8, 0.0]})   # |leg| = 8.2
    approach, switch = p._geom(0)
    assert switch == pytest.approx(0.45 * 8.2, abs=0.02)
    assert approach == pytest.approx(switch - 0.5, abs=0.02)
    assert p._geom(1) == (6.0, 6.5), "hint-less gate must keep config geometry"
    # At d = -5: outside the shrunken switch -> approach aim (config switch
    # would already be in crossing mode aiming at centre + 5n).
    sp = p.next_setpoint(_est((15.0, 0.0, -2.0)), _vs())
    # Sliding carrot: axis point align_carrot_m ahead (d=-5 -> aim_d=-2),
    # NOT the through point the config switch would already command.
    assert sp.position[0] == pytest.approx(18.0, abs=0.05)


def test_wrong_gate_anchor_swap_refunds_the_retry():
    """§13.17: the estimator swapping the anchor to a DIFFERENT gate after a
    miss (blacklist/displacement — the position jumps > wrong_gate_jump_m)
    means the miss was the anchor's fault, not the flying's: the retry is
    refunded and pursuit resumes at FULL speed toward the new gate (attempt
    32's endgame toured wrong gates at 0.8 m/s for 105 s without this)."""
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    _drive_to_miss(t, p)
    assert p.state == MISS_RETURN and p.misses == 1

    new_gate = (35.0, 12.0, -2.0)
    sp = p.next_setpoint(_est((21.0, 0.0, -2.0), gate=new_gate), _vs())
    assert p.state == PURSUE
    assert _speed(sp) == pytest.approx(3.0), "refunded retry must fly full speed"
    assert p.misses == 1, "misses stays counted (diagnostics / DSQ logic)"


def test_miss_retries_are_bounded_then_reasoned_abort():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)), miss_retries=2)
    for _ in range(2):
        _drive_to_miss(t, p)
        assert p.state == MISS_RETURN
        p.next_setpoint(_est((14.0, 0.0, -2.0)), _vs())   # return completes
        assert p.state == PURSUE
    sp = _drive_to_miss(t, p)
    assert p.state == ABORT
    assert p.abort_reason == "miss_retries_exhausted"
    assert p.misses == 3
    assert sp.velocity is None and sp.max_speed == pytest.approx(0.8)

    # Abort is terminal: the hold setpoint repeats.
    sp2 = p.next_setpoint(_est((21.0, 0.0, -2.0)), _vs())
    assert sp2.position == pytest.approx(sp.position)


def test_pass_confirmation_resets_the_retry_budget():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    _drive_to_miss(t, p)
    assert p.state == MISS_RETURN
    # The sim confirms the pass after all (e.g. the estimate was wrong about
    # the lateral offset): straight back to pursuit, budget cleared.
    p.next_setpoint(_est((21.0, 0.0, -2.0), gate=(45.0, 0.0, -2.0)), _vs(idx=1))
    assert p.state == PURSUE
    sp = p.next_setpoint(_est((22.0, 0.0, -2.0), gate=(45.0, 0.0, -2.0)), _vs(idx=1))
    assert _speed(sp) == pytest.approx(3.0), "retry slowdown must clear on a pass"


# ---- staleness ------------------------------------------------------------------


def test_stale_estimate_repeats_last_setpoint_without_state_change():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((16.0, 0.0, -2.0)), _vs())
    state = p.state
    sp2 = p.next_setpoint(_est((0.0, 0.0, 0.0), stale=True, gate=None,
                               normal=None), _vs())
    assert sp2 == sp
    assert p.state == state


def test_empty_config_section_works():
    p = GateRelativePlanner({})
    assert p.cruise_speed == 3.0
    p2 = GateRelativePlanner(None)
    assert p2.switch_distance_m == 4.5


# ---- §13.23 alignment-gated blind commit ----------------------------------------


def test_off_axis_inside_switch_keeps_approach_aim_at_align_speed():
    """Attempts 61–66's killer: distance-only switching flipped to the
    through aim from metres off-axis and crossed outside the aperture. Off
    the axis, the aim must stay on the approach point, at alignment speed."""
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((16.5, 3.0, -2.0)), _vs())  # d=-3.5, lat=3.0
    assert p.state == PURSUE
    assert sp.position[0] == pytest.approx(18.5), "must NOT flip to through"
    assert sp.position[1] == pytest.approx(0.0), "carrot sits ON the axis"
    assert _speed(sp) == pytest.approx(0.7 * 3.0), "alignment speed"


def test_lateral_velocity_blocks_commit_until_settled():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    # On axis but sliding sideways fast: crossing would drift off-centre.
    sp = p.next_setpoint(_est((16.5, 0.2, -2.0), vel=(1.0, 2.0, 0.0)), _vs())
    assert sp.position[0] == pytest.approx(18.5), "vlat over bound: no commit"
    # Settled: commit fires and the aim is the through point.
    sp = p.next_setpoint(_est((16.5, 0.2, -2.0), vel=(2.0, 0.2, 0.0)), _vs())
    assert sp.position == pytest.approx((25.0, 0.0, -2.0))


def test_commit_latches_for_the_whole_crossing():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((16.5, 0.2, -2.0)), _vs(idx=1))
    assert sp.position == pytest.approx((25.0, 0.0, -2.0))
    # A later off-axis estimate must not un-commit mid-blind-zone.
    sp = p.next_setpoint(_est((18.0, 1.5, -2.0)), _vs(idx=1))
    assert sp.position == pytest.approx((25.0, 0.0, -2.0))
    assert _speed(sp) == pytest.approx(3.0), "crossing speed, never braked"


def test_alignment_patience_commits_rather_than_parking():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((16.5, 3.0, -2.0)), _vs())
    assert sp.position[0] == pytest.approx(18.5)
    t[0] += 4.1  # past align_patience_s
    sp = p.next_setpoint(_est((16.5, 3.0, -2.0)), _vs())
    assert sp.position == pytest.approx((25.0, 0.0, -2.0)), (
        "patience must force the commit — parking loses the race clock")


def test_align_zone_slows_approach_before_the_switch():
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    # d=-6.5: outside the switch (4.5) but inside switch+align_zone (7.5).
    sp = p.next_setpoint(_est((13.5, 0.0, -2.0)), _vs())
    assert _speed(sp) == pytest.approx(0.7 * 3.0)
    # Far out (d=-12): full cruise.
    p2 = _flying(t, _est((5.0, 0.0, -2.0), gate=(20.0, 0.0, -2.0)))
    sp2 = p2.next_setpoint(_est((8.0, 0.0, -2.0)), _vs())
    assert _speed(sp2) == pytest.approx(3.0)


def test_short_next_leg_caps_crossing_speed():
    """Attempt 67 (frames): crossing at 4 m/s into a short leg forces a
    brake whose pitch-back points the camera at the ceiling. With course
    memory, the crossing into a short next leg commits at alignment speed."""
    t = [0.0]
    cfg = {"cruise_speed": 4.0, "crossing_speed": 4.0,
           "course_hints_legs": {"1": [8.0, 2.0, 0.0]}}  # 8.2 m leg into g1
    p = _flying(t, _est((12.0, 0.0, -2.0)), **cfg)
    sp = p.next_setpoint(_est((16.5, 0.1, -2.0)), _vs(idx=1))  # aligned, committed
    assert sp.position[0] == pytest.approx(25.0)
    assert _speed(sp) == pytest.approx(0.7 * 4.0), "short next leg: align speed"
    # Without a short next leg the crossing runs at full crossing speed.
    p2 = _flying(t, _est((12.0, 0.0, -2.0)),
                 **{"cruise_speed": 4.0, "crossing_speed": 4.0,
                    "course_hints_legs": {"1": [12.0, 8.0, 0.0]}})
    sp2 = p2.next_setpoint(_est((16.5, 0.1, -2.0)), _vs(idx=1))
    assert _speed(sp2) == pytest.approx(4.0)


def test_gate0_always_crosses_at_alignment_speed():
    """§13.23: the launch estimate is the measured worst (pad slide) —
    gate 0 commits at alignment speed regardless of leg lengths."""
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((16.5, 0.1, -2.0)), _vs())  # gates_passed == 0
    assert sp.position == pytest.approx((25.0, 0.0, -2.0))
    assert _speed(sp) == pytest.approx(0.7 * 3.0)


def test_per_leg_speed_cap_applies_to_leg_and_previous_crossing():
    """§13.23: a course-memory speed cap on leg k slows both the pursuit of
    gate k and the crossing of gate k-1 (arriving fast then braking is the
    ceiling-stare)."""
    t = [0.0]
    cfg = {"cruise_speed": 4.0, "crossing_speed": 4.0,
           "course_hints_legs": {"1": [15.0, 5.0, 0.0]},
           "course_hints_speed": {"1": 3.0}}
    # Crossing gate 0 (est.gate_index 0): next leg capped 3.0 — but gate 0
    # itself already crosses at align speed (2.8), which is lower.
    p = _flying(t, _est((12.0, 0.0, -2.0)), **cfg)
    sp = p.next_setpoint(_est((16.5, 0.1, -2.0)), _vs(idx=1))
    assert _speed(sp) == pytest.approx(3.0), "next-leg cap governs the crossing"
