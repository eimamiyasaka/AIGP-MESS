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
    TRANSIT,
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
    sp = p.next_setpoint(_est((16.5, 0.0, -2.0)), _vs())    # d = -3.5
    assert sp.position == pytest.approx((25.0, 0.0, -2.0))  # centre + 5*normal
    assert _speed(sp) == pytest.approx(3.0)


def test_approach_point_is_not_a_deadlock():
    """Sitting exactly ON the approach point (d = -4.0, inside the -4.5
    switch) must command full crossing speed through the gate — the measured
    deadlock parked the drone here when the switch sat at the aim point."""
    t = [0.0]
    p = _flying(t, _est((12.0, 0.0, -2.0)))
    sp = p.next_setpoint(_est((16.0, 0.0, -2.0)), _vs())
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
    sp = p.next_setpoint(_est((17.0, 0.0, -2.0), fix_age=2.5, sigma=6.0), _vs())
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
    sp = p.next_setpoint(_est((17.0, 0.0, -2.0), fix_age=5.0), _vs())  # d = -3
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


# ---- ribbon-primary transit (sim_findings2 §13) ----------------------------------


class _RbView:
    """Stub RibbonSource: t_mono is fabricated in the injected clock's
    timebase; mutate .age/.valid to stale/kill the ribbon mid-test."""

    def __init__(self, t, tangent=0.0, lookahead=None, age=0.0, valid=True):
        self.t = t
        self.tangent = tangent
        self.lookahead = tangent if lookahead is None else lookahead
        self.age = age
        self.valid = valid

    def latest(self):
        from types import SimpleNamespace
        return SimpleNamespace(tangent_azimuth=self.tangent,
                               lookahead_azimuth=self.lookahead,
                               valid=self.valid, t_mono=self.t[0] - self.age)


def _rb_planner(t, rb, **cfg) -> GateRelativePlanner:
    return GateRelativePlanner(cfg or None, clock=lambda: t[0], ribbon=rb)


def _transiting(t, rb, est0=None) -> GateRelativePlanner:
    """Drive takeoff -> TRANSIT (no engageable anchor, fresh ribbon)."""
    p = _rb_planner(t, rb)
    est0 = est0 or _est((0.0, 0.0, -0.5), gate=None, normal=None)
    sp = p.next_setpoint(est0, _vs())
    assert p.state == TAKEOFF
    done = _est(sp.position, gate=est0.gate_position, normal=est0.gate_normal,
                fix_age=est0.fix_age_s)
    p.next_setpoint(done, _vs())
    assert p.state == TRANSIT
    return p


def test_transit_follows_the_ribbon_lookahead():
    t = [0.0]
    rb = _RbView(t, tangent=0.3, lookahead=0.5)
    p = _transiting(t, rb)
    sp = p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == TRANSIT
    assert sp.yaw == pytest.approx(0.3), "yaw rides the tangent (camera down-course)"
    assert sp.velocity is not None
    vaz = math.atan2(sp.velocity[1], sp.velocity[0])
    assert vaz == pytest.approx(0.5, abs=1e-6), "velocity pure-pursues the look-ahead"
    assert _speed(sp) == pytest.approx(2.5), "fresh fix -> full transit speed"


def test_transit_altitude_holds_above_pad():
    t = [0.0]
    rb = _RbView(t, tangent=0.0)
    p = _transiting(t, rb)
    # Flying high: vz must push DOWN toward origin_z - transit_alt = -2.0.
    sp = p.next_setpoint(_est((5.0, 0.0, -4.0), gate=None, normal=None), _vs())
    assert sp.velocity[2] > 0.5, f"must descend toward transit altitude: {sp.velocity}"
    sp = p.next_setpoint(_est((5.0, 0.0, -0.6), gate=None, normal=None), _vs())
    assert sp.velocity[2] < -0.5, f"must climb toward transit altitude: {sp.velocity}"


def test_transit_speed_derates_with_fix_age():
    t = [0.0]
    rb = _RbView(t, tangent=0.0)
    p = _transiting(t, rb)
    fresh = _speed(p.next_setpoint(
        _est((0.0, 0.0, -2.0), gate=None, normal=None, fix_age=0.1), _vs()))
    aged = _speed(p.next_setpoint(
        _est((0.0, 0.0, -2.0), gate=None, normal=None, fix_age=6.0), _vs()))
    never = _speed(p.next_setpoint(
        _est((0.0, 0.0, -2.0), gate=None, normal=None, fix_age=None), _vs()))
    assert fresh == pytest.approx(2.5)
    assert 0.8 < aged < fresh, f"derate must bite between floor and full: {aged}"
    assert never == pytest.approx(0.8), "never-fixed transit crawls at the floor"


def test_engagement_is_one_way():
    """Transit engages pursue inside the envelope; once engaged, pursue KEEPS
    the anchor at any range — a fresh anchor is a direct gate measurement and
    always beats the ribbon (a range disengage measurably compounded a
    transit corner-cut by abandoning a good anchor mid-approach)."""
    t = [0.0]
    rb = _RbView(t, tangent=0.0)
    p = _transiting(t, rb)
    # Beyond engage range: transit keeps riding the ribbon.
    p.next_setpoint(_est((1.0, 0.0, -2.0)), _vs())             # gate 19 m away
    assert p.state == TRANSIT
    # Anchor at 13 m with a fresh fix: engage.
    sp = p.next_setpoint(_est((7.0, 0.0, -2.0)), _vs())
    assert p.state == PURSUE and sp.velocity is not None
    # Estimate drifts the range back out to 19 m: pursue keeps the anchor.
    p.next_setpoint(_est((1.0, 0.0, -2.0)), _vs())
    assert p.state == PURSUE
    # Pathological post-blackout geometry inside the switch: still pursue.
    p.next_setpoint(_est((16.0, 18.5, -2.0)), _vs())           # d=-4, range ~18.9
    assert p.state == PURSUE, "the crossing must complete"


def test_anchor_gap_coasts_then_rides_a_sustained_ribbon():
    """The through-gate handover keeps the proven open-loop coast FIRST — a
    single fresh ribbon reading at the crossing can be a degenerate fit of
    the bend (measured riding one away from the course, §13.5). Only a
    SUSTAINED ribbon promotes coast to transit."""
    t = [0.0]
    rb = _RbView(t, tangent=0.2)
    p = _transiting(t, rb)
    p.next_setpoint(_est((7.0, 0.0, -2.0)), _vs())             # pursue (13 m)
    assert p.state == PURSUE
    p.next_setpoint(_est((17.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == COAST, "the crossing coast comes first, ribbon or not"
    t[0] += 0.2
    p.next_setpoint(_est((17.5, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == COAST, "one fresh reading must not promote"
    t[0] += 0.5                                                # sustained
    sp = p.next_setpoint(_est((18.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == TRANSIT
    assert sp.yaw == pytest.approx(0.2)
    # A blind stack never promotes out of coast.
    p2 = _transiting(t, rb)
    p2.next_setpoint(_est((7.0, 0.0, -2.0)), _vs())
    p2.next_setpoint(_est((17.0, 0.0, -2.0), gate=None, normal=None,
                          sigma=12.0), _vs())
    assert p2.state == COAST
    t[0] += 1.0
    p2.next_setpoint(_est((18.0, 0.0, -2.0), gate=None, normal=None,
                          sigma=12.0), _vs())
    assert p2.state == COAST, "sigma park applies to the coast promotion too"


def test_ribbon_stale_transit_degrades_to_search_when_stationary():
    t = [0.0]
    rb = _RbView(t, tangent=1.0)
    p = _transiting(t, rb)
    rb.age = 2.0                                               # ribbon went stale
    sp = p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == SEARCH and sp.velocity is None
    # The scan seeds from the last ribbon tangent, not the current heading.
    assert sp.yaw == pytest.approx(1.0)


def test_search_exits_to_transit_on_sustained_ribbon():
    t = [0.0]
    rb = _RbView(t, tangent=0.4)
    p = _transiting(t, rb)
    rb.age = 2.0
    p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == SEARCH
    rb.age = 0.0                                               # ribbon back
    p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == SEARCH, "instant exit forbidden (dwell + sustain)"
    t[0] += 1.2                                                # > both dwells
    p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == TRANSIT


def test_blind_stack_parks_in_search_despite_a_valid_ribbon():
    """A 'valid' ribbon proves nothing about estimator sanity (it renders at
    constant pixel width from any distance): with sigma pegged, the
    search->transit exit must NOT fire, or the pair flaps forever and even
    defeats the mission's continuous-search recover budget (measured in the
    first hard-course run)."""
    t = [0.0]
    rb = _RbView(t, tangent=0.0)
    p = _transiting(t, rb)
    rb.age = 2.0
    p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None, sigma=15.0),
                    _vs())
    assert p.state == SEARCH
    rb.age = 0.0
    t[0] += 2.0                                                # past both dwells
    p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None, sigma=15.0),
                    _vs())
    assert p.state == SEARCH, "a blind stack must park in search"
    t[0] += 2.0
    p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None, sigma=2.0),
                    _vs())
    t[0] += 2.0
    p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None, sigma=2.0),
                    _vs())
    assert p.state == TRANSIT, "a sane estimator + sustained ribbon may exit"


def test_wide_sigma_fresh_fix_exits_search_to_pursue_not_transit():
    """Regression for a same-tick search<->transit recursion: right after a
    blackout the first fresh fix arrives while sigma is still wide; choosing
    transit then bounces off its blind-stack park back into search forever.
    Pursue is the terminal fallback."""
    t = [0.0]
    rb = _RbView(t, tangent=0.0)
    p = _transiting(t, rb)
    p.next_setpoint(_est((0.0, 0.0, -2.0), fix_age=9.0, sigma=12.0), _vs())
    assert p.state == SEARCH
    sp = p.next_setpoint(_est((0.0, 0.0, -2.0), fix_age=0.1, sigma=12.0), _vs())
    assert p.state == PURSUE and sp.velocity is not None


def test_transit_itself_parks_on_a_blind_stack():
    """A held (stale) anchor keeps the anchorless timer silent — transit must
    exit on sigma directly, or it rides a 'valid' ribbon blind (measured 15 s
    of pegged-sigma transit on the hard course while true velocity ran away)."""
    t = [0.0]
    rb = _RbView(t, tangent=0.0)
    p = _transiting(t, rb)
    p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None, sigma=2.0),
                    _vs())
    assert p.state == TRANSIT
    p.next_setpoint(_est((0.0, 0.0, -2.0), fix_age=9.0, sigma=12.0), _vs())
    assert p.state == SEARCH, "pegged sigma must park transit even with an anchor"


def test_transit_gate_timeout_hands_to_search():
    t = [0.0]
    rb = _RbView(t, tangent=0.0)
    p = _transiting(t, rb)
    p.next_setpoint(_est((0.0, 0.0, -2.0), gate=None, normal=None), _vs())
    t[0] += 21.0                                               # > 20 s anchorless
    p.next_setpoint(_est((5.0, 0.0, -2.0), gate=None, normal=None), _vs())
    assert p.state == SEARCH, "endless blind transit must hand to the mission's budget"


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
