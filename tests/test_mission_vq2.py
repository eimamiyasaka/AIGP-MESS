"""VQ2Mission phase-machine unit tests (plan2 Phase 6) — pure, no sim.

Fake clock, stub planner, hand-built estimates/race statuses (the
test_gate_relative_planner pattern). Covers every transition and every
terminal stop reason; the closed-loop behaviour (through run_pipeline against
fake_sim) lives in tests/test_vq2_end_to_end.py.
"""

from __future__ import annotations

import pytest

from aigp.estimation import StateEstimate
from aigp.mission import MissionGatedPlanner, VQ2Mission
from aigp.mission.vq2 import (
    BRINGUP,
    FINISH,
    HOLD,
    LAUNCH,
    RACE,
    RECOVER,
    STOPPED,
)
from aigp.planning import Setpoint
from aigp.state.vehicle_state import RaceStatus, VehicleState

GATE = (20.0, 0.0, -2.0)


class StubPlanner:
    def __init__(self) -> None:
        self.state = "takeoff"
        self.abort_reason: str | None = None
        self.misses = 0
        self.ticks = 0

    def next_setpoint(self, estimate, vehicle_state) -> Setpoint:
        self.ticks += 1
        return Setpoint(position=(0.0, 0.0, -2.0), yaw=0.0)


class StubController:
    def __init__(self) -> None:
        self.resets = 0

    def reset(self) -> None:
        self.resets += 1


def _est(*, stale=False, anchor=True, pos=(0.0, 0.0, 0.0),
         gyro=(0.0, 0.0, 0.0), det_age=None) -> StateEstimate:
    return StateEstimate(
        position=pos, velocity=(0.0, 0.0, 0.0), attitude_rpy=(0.0, 0.0, 0.0),
        angular_velocity=gyro,
        stale=stale, stale_sources=("imu",) if stale else (),
        fix_age_s=0.1 if anchor else None,
        detection_age_s=det_age,
        gate_index=0 if anchor else None,
        gate_position=GATE if anchor else None,
        gate_normal=(1.0, 0.0, 0.0) if anchor else None,
    )


def _vs(sim_ms=500, start_ms=1000, finish_ns=-1, idx=0, last_ns=-1,
        accel=None) -> VehicleState:
    return VehicleState(
        imu_accel=accel,
        race_status=RaceStatus(
            sim_boot_time_ms=sim_ms, race_start_boot_time_ms=start_ms,
            race_finish_time_ns=finish_ns, active_gate_index=idx,
            last_gate_race_time=last_ns))


def _mission(**cfg):
    t = [0.0]
    planner = StubPlanner()
    ctl = StubController()
    m = VQ2Mission(cfg or None, planner=planner, controller=ctl,
                   clock=lambda: t[0])
    return m, t, planner, ctl


def _to_race(m, t, planner, *, idx=0):
    """Drive bringup -> hold -> launch -> race with a healthy stack."""
    assert m.tick(_est(), _vs(sim_ms=500, idx=idx))
    assert m.phase == HOLD
    assert m.tick(_est(), _vs(sim_ms=1300, idx=idx))   # >= start + 200 ms margin
    assert m.phase == LAUNCH
    planner.state = "pursue"
    assert m.tick(_est(), _vs(sim_ms=1400, idx=idx))
    assert m.phase == RACE


# ---- bringup --------------------------------------------------------------------


def test_bringup_requires_anchor_before_committing():
    m, t, planner, _ = _mission()
    assert m.tick(_est(anchor=False), _vs())
    assert m.phase == BRINGUP
    assert m.tick(_est(), _vs())
    assert m.phase == HOLD


def test_bringup_requires_race_status():
    m, t, planner, _ = _mission()
    assert m.tick(_est(), _vs(sim_ms=0, start_ms=-1))   # no real status yet
    assert m.phase == BRINGUP


def test_bringup_treats_stale_finish_as_not_ready():
    """A finish seen before we ever flew is a stale status from a previous
    race — taking off into it would command motion in a dead session."""
    m, t, planner, _ = _mission()
    assert m.tick(_est(), _vs(finish_ns=5_000_000_000))
    assert m.phase == BRINGUP


def test_bringup_timeout():
    m, t, planner, _ = _mission(bringup_timeout_s=5.0)
    assert m.tick(_est(anchor=False), _vs())
    t[0] = 5.1
    assert not m.tick(_est(anchor=False), _vs())
    assert m.phase == STOPPED
    assert m.stop_reason == "bringup_timeout"


def test_bringup_anchor_requirement_is_config_switchable():
    m, t, planner, _ = _mission(require_fix_in_bringup=False)
    assert m.tick(_est(anchor=False), _vs())
    assert m.phase == HOLD


def test_bringup_stale_estimate_is_not_link_loss():
    """Before the link ever came up, staleness is bringup's problem (its
    timeout), never a link_loss stop."""
    m, t, planner, _ = _mission(link_loss_s=0.5, bringup_timeout_s=60.0)
    assert m.tick(_est(stale=True), _vs())
    t[0] = 2.0
    assert m.tick(_est(stale=True), _vs())
    assert m.phase == BRINGUP
    assert m.stop_reason is None


# ---- hold (start discipline) ----------------------------------------------------


def test_hold_commands_nothing_until_start_margin():
    m, t, planner, ctl = _mission()
    m.tick(_est(), _vs(sim_ms=500))
    assert m.phase == HOLD
    # Received sim clock short of start + margin: keep holding, command None.
    assert m.tick(_est(), _vs(sim_ms=1199))
    assert m.phase == HOLD
    assert m.override_setpoint(_est(), Setpoint(position=GATE, yaw=0.0)) is None
    # At the margin (received status only): launch, controller reset once.
    assert m.tick(_est(), _vs(sim_ms=1200))
    assert m.phase == LAUNCH
    assert ctl.resets == 1


def test_hold_waits_out_a_stale_finish():
    m, t, planner, _ = _mission()
    m.tick(_est(), _vs(sim_ms=500))
    assert m.phase == HOLD
    assert m.tick(_est(), _vs(sim_ms=5000, finish_ns=1))
    assert m.phase == HOLD   # a race cannot end before it starts — wait


def test_override_commands_nothing_in_bringup_hold_stopped():
    m, t, planner, _ = _mission()
    sp = Setpoint(position=GATE, yaw=0.0)
    assert m.override_setpoint(_est(), sp) is None            # bringup
    m.tick(_est(), _vs())
    assert m.phase == HOLD
    assert m.override_setpoint(_est(), sp) is None            # hold
    m2, t2, p2, _ = _mission(bringup_timeout_s=1.0)
    m2.tick(_est(anchor=False), _vs())
    t2[0] = 2.0
    assert not m2.tick(_est(anchor=False), _vs())
    assert m2.phase == STOPPED
    assert m2.override_setpoint(_est(), sp) is None           # stopped


# ---- launch ---------------------------------------------------------------------


def test_launch_hands_to_race_when_planner_leaves_takeoff():
    m, t, planner, _ = _mission()
    m.tick(_est(), _vs(sim_ms=500))
    m.tick(_est(), _vs(sim_ms=1300))
    assert m.phase == LAUNCH
    assert m.flying                       # the planner is being ticked now
    sp = Setpoint(position=GATE, yaw=0.0)
    assert m.override_setpoint(_est(), sp) is sp   # planner setpoint flies
    planner.state = "pursue"
    m.tick(_est(), _vs(sim_ms=1400))
    assert m.phase == RACE


def test_launch_timeout_forces_race():
    m, t, planner, _ = _mission(launch_timeout_s=3.0)
    m.tick(_est(), _vs(sim_ms=500))
    m.tick(_est(), _vs(sim_ms=1300))
    assert m.phase == LAUNCH
    t[0] = 3.1
    m.tick(_est(), _vs(sim_ms=1400))
    assert m.phase == RACE


# ---- race / recover -------------------------------------------------------------


def test_race_recover_race_on_planner_search():
    m, t, planner, _ = _mission()
    _to_race(m, t, planner)
    planner.state = "search"
    m.tick(_est(), _vs(sim_ms=2000))
    assert m.phase == RECOVER
    # The mission never fights the planner's hold+scan: setpoint passes through.
    sp = Setpoint(position=(0.0, 0.0, -2.0), yaw=0.0)
    assert m.override_setpoint(_est(), sp) is sp
    planner.state = "pursue"
    m.tick(_est(), _vs(sim_ms=2100))
    assert m.phase == RACE


def test_lost_visual_after_recover_budget():
    m, t, planner, _ = _mission(recover_budget_s=6.0)
    _to_race(m, t, planner)
    planner.state = "search"
    m.tick(_est(), _vs(sim_ms=2000))
    t[0] = 5.9
    assert m.tick(_est(), _vs(sim_ms=7900))
    t[0] = 6.1
    assert not m.tick(_est(), _vs(sim_ms=8100))
    assert m.stop_reason == "lost_visual"


def test_one_miss_then_vision_loss_stays_lost_visual():
    """The DSQ discriminator: a single missed gate 0 followed by permanent
    vision loss is NOT the frozen-index signature — repeated misses are."""
    m, t, planner, _ = _mission(recover_budget_s=6.0)
    _to_race(m, t, planner)
    planner.misses = 1
    planner.state = "search"
    m.tick(_est(), _vs(sim_ms=2000))
    t[0] = 6.1
    assert not m.tick(_est(), _vs(sim_ms=8100))
    assert m.stop_reason == "lost_visual"


def test_second_miss_stops_dsq_suspected_mid_pursuit():
    """The ladder needs no search timeout: the moment the second centred
    re-approach also fails to increment, the run is a suspected DSQ."""
    m, t, planner, _ = _mission()
    _to_race(m, t, planner)
    planner.misses = 1
    assert m.tick(_est(), _vs(sim_ms=2000))     # one miss: keep racing
    planner.misses = 2
    assert not m.tick(_est(), _vs(sim_ms=3000))
    assert m.stop_reason == "dsq_suspected"


def test_prestart_motion_arms_the_one_miss_dsq():
    """Body rates during the received countdown (the mission commanded
    nothing) + a frozen index at the FIRST miss = dsq_suspected — a second
    attempt after a frozen-index crossing is structurally unlikely."""
    m, t, planner, _ = _mission()
    m.tick(_est(), _vs(sim_ms=500))             # bringup -> hold, countdown on
    spinning = _est(gyro=(0.0, 0.0, 0.5))
    for _ in range(3):
        m.tick(spinning, _vs(sim_ms=600))       # still pre-start
    assert m.phase == HOLD
    m.tick(_est(), _vs(sim_ms=1300))            # start -> launch
    planner.state = "pursue"
    m.tick(_est(), _vs(sim_ms=1400))
    planner.misses = 1
    assert not m.tick(_est(), _vs(sim_ms=9000))
    assert m.stop_reason == "dsq_suspected"
    assert m.summary_fields()["mission"]["prestart_motion"] is True


def test_prestart_hop_arms_the_flag_on_the_accel_channel():
    """A pure-translation false start (the pad hop/slide) has ZERO body rates
    — only the raw accel norm leaving the 9.81 rest signature shows it."""
    m, t, planner, _ = _mission()
    m.tick(_est(), _vs(sim_ms=500))
    for _ in range(3):
        m.tick(_est(), _vs(sim_ms=600, accel=(0.0, 0.0, -14.7)))  # thrust hop
    assert m.summary_fields()["mission"]["prestart_motion"] is True
    m2, t2, p2, _ = _mission()
    m2.tick(_est(), _vs(sim_ms=500))
    for _ in range(5):
        m2.tick(_est(), _vs(sim_ms=600, accel=(-3.0, 0.0, -9.34)))  # pad rest
    assert m2.summary_fields()["mission"]["prestart_motion"] is False


def test_motion_after_start_never_arms_the_flag():
    m, t, planner, _ = _mission()
    _to_race(m, t, planner)
    spinning = _est(gyro=(0.0, 0.0, 2.0))       # racing rates are normal
    for _ in range(10):
        m.tick(spinning, _vs(sim_ms=5000))
    planner.misses = 1
    assert m.tick(_est(), _vs(sim_ms=9000))     # one quiet-countdown miss: race on
    assert m.stop_reason is None
    assert m.summary_fields()["mission"]["prestart_motion"] is False


def test_prestart_gyro_blips_below_three_ticks_do_not_latch():
    m, t, planner, _ = _mission()
    m.tick(_est(), _vs(sim_ms=500))
    spinning = _est(gyro=(0.0, 0.0, 0.5))
    for _ in range(2):
        m.tick(spinning, _vs(sim_ms=600))       # two ticks, then quiet
    m.tick(_est(), _vs(sim_ms=700))
    for _ in range(2):
        m.tick(spinning, _vs(sim_ms=800))
    assert m.summary_fields()["mission"]["prestart_motion"] is False


def test_recover_budget_resets_on_reacquisition():
    m, t, planner, _ = _mission(recover_budget_s=6.0)
    _to_race(m, t, planner)
    planner.state = "search"
    m.tick(_est(), _vs(sim_ms=2000))
    t[0] = 5.0
    planner.state = "pursue"                  # re-acquired in time
    m.tick(_est(), _vs(sim_ms=7000))
    assert m.phase == RACE
    planner.state = "search"                  # a NEW search starts fresh
    t[0] = 8.0
    m.tick(_est(), _vs(sim_ms=10_000))
    t[0] = 13.0
    assert m.tick(_est(), _vs(sim_ms=15_000))
    assert m.phase == RECOVER


# ---- race reset (§13.16) --------------------------------------------------------


def test_race_reset_index_rewind_stops_mid_race():
    """The sim's crash detector re-racks the race (index rewinds): everything
    the estimator says afterwards is fiction — stop, don't flail (attempt 21
    flew 20 s of violent estimator fiction before lost_visual fired)."""
    m, t, planner, _ = _mission()
    _to_race(m, t, planner)
    m.tick(_est(), _vs(sim_ms=2000, idx=1, last_ns=6_000_000_000))
    assert m.gates_passed == 1
    assert not m.tick(_est(), _vs(sim_ms=5000, idx=0))
    assert m.stop_reason == "race_reset"
    assert m.phase == STOPPED


def test_race_reset_sim_clock_reboot_stops_before_first_gate():
    """A reset before gate 0 rewinds the index 0 -> 0 — only the rebooting
    sim clock betrays it. The clock detector is mandatory, not belt-and-
    braces."""
    m, t, planner, _ = _mission()
    _to_race(m, t, planner)
    m.tick(_est(), _vs(sim_ms=9000, idx=0))
    assert not m.tick(_est(), _vs(sim_ms=500, idx=0))
    assert m.stop_reason == "race_reset"


def test_race_reset_during_bringup_relatches_base_index():
    """The Training on_start reset can race our first (stale, pre-reset)
    status: a bringup-phase rewind re-latches the pass-counting datum instead
    of stopping — otherwise a stale-high base index silently swallows every
    real split."""
    m, t, planner, _ = _mission()
    assert m.tick(_est(anchor=False), _vs(sim_ms=9000, idx=5))  # stale status
    assert m.phase == BRINGUP
    assert m.tick(_est(), _vs(sim_ms=500, idx=0))               # reset lands
    assert m.phase == HOLD
    assert m.gates_passed == 0
    m.tick(_est(), _vs(sim_ms=1300, idx=0))
    planner.state = "pursue"
    m.tick(_est(), _vs(sim_ms=1400, idx=0))
    assert m.phase == RACE
    m.tick(_est(), _vs(sim_ms=2000, idx=1, last_ns=6_000_000_000))
    assert m.gates_passed == 1, "stale-high base index swallowed the split"
    assert m.summary_fields()["gate_splits"][0]["index"] == 1


def test_race_reset_does_not_preempt_finish():
    """A deceleration clip AFTER the final crossing can re-rack the race
    during the finish hold; the race_finished stop must survive it."""
    m, t, planner, _ = _mission(finish_hold_s=1.0)
    _to_race(m, t, planner)
    m.tick(_est(), _vs(sim_ms=2000, idx=1, finish_ns=8_000_000_000))
    assert m.phase == FINISH
    assert m.tick(_est(), _vs(sim_ms=300, idx=0))   # reset during the hold
    t[0] = 1.2
    assert not m.tick(_est(), _vs(sim_ms=400, idx=0))
    assert m.stop_reason == "race_finished"


def test_split_backpatch_never_overwrites_with_negative():
    """Post-reset statuses carry last_gate_race_time = -1; the lag back-patch
    must never clobber a recorded split with it (plan3 §8's '-1/-0.0 split
    times' symptom). A legitimate non-negative lag update still lands."""
    m, t, planner, _ = _mission()
    _to_race(m, t, planner)
    m.tick(_est(), _vs(sim_ms=2000, idx=1, last_ns=6_000_000_000))
    m.tick(_est(), _vs(sim_ms=2200, idx=1, last_ns=6_100_000_000))  # lag update
    m.tick(_est(), _vs(sim_ms=2400, idx=1, last_ns=-1))             # bogus
    split = m.summary_fields()["gate_splits"][0]
    assert split["last_gate_race_time_ns"] == 6_100_000_000


# ---- blind-search early exit (§13.16) -------------------------------------------


def test_blind_search_exits_early_lost_visual():
    """A search in which the detector saw NOTHING (detection age predates
    search entry, or no detection ever) stops at blind_search_budget_s, not
    recover_budget_s — blind scans never recovered in any measured run."""
    m, t, planner, _ = _mission(blind_search_budget_s=3.0, recover_budget_s=20.0)
    _to_race(m, t, planner)
    planner.state = "search"
    m.tick(_est(det_age=None), _vs(sim_ms=2000))
    t[0] = 2.9
    assert m.tick(_est(det_age=None), _vs(sim_ms=4900))
    t[0] = 3.1
    assert not m.tick(_est(det_age=10.0), _vs(sim_ms=5100))
    assert m.stop_reason == "lost_visual"
    assert "blind search" in m.summary_fields()["mission"]["stop_detail"]


def test_search_with_detections_keeps_the_full_budget():
    """One raw detection seen DURING the search (age < search duration)
    disarms the blind exit — that search might recover (attempt 14 did)."""
    m, t, planner, _ = _mission(blind_search_budget_s=3.0, recover_budget_s=10.0)
    _to_race(m, t, planner)
    planner.state = "search"
    m.tick(_est(det_age=0.5), _vs(sim_ms=2000))
    t[0] = 5.0
    assert m.tick(_est(det_age=4.0), _vs(sim_ms=7000))  # det seen 1 s in
    t[0] = 10.1
    assert not m.tick(_est(det_age=9.1), _vs(sim_ms=12_100))
    assert m.stop_reason == "lost_visual"
    assert "planner searched" in m.summary_fields()["mission"]["stop_detail"]


# ---- terminal ladder ------------------------------------------------------------


def test_link_loss_after_sustained_staleness():
    m, t, planner, _ = _mission(link_loss_s=2.0)
    _to_race(m, t, planner)
    t[0] = 10.0
    assert m.tick(_est(stale=True), _vs(sim_ms=2000))
    t[0] = 12.1
    assert not m.tick(_est(stale=True), _vs(sim_ms=2000))
    assert m.stop_reason == "link_loss"


def test_link_loss_timer_resets_when_estimate_recovers():
    m, t, planner, _ = _mission(link_loss_s=2.0)
    _to_race(m, t, planner)
    t[0] = 10.0
    m.tick(_est(stale=True), _vs(sim_ms=2000))
    t[0] = 11.0
    m.tick(_est(), _vs(sim_ms=3000))          # recovered
    t[0] = 12.5
    assert m.tick(_est(stale=True), _vs(sim_ms=4000))
    assert m.stop_reason is None


def test_time_cap_counts_sim_clock_from_race_start():
    m, t, planner, _ = _mission(race_cap_s=5.0)
    _to_race(m, t, planner)
    assert m.tick(_est(), _vs(sim_ms=5999))
    assert not m.tick(_est(), _vs(sim_ms=6000))   # 5000 ms after start=1000
    assert m.stop_reason == "time_cap"


def test_dsq_suspected_on_frozen_index_with_misses():
    """There is no DSQ field: an active race whose index never advances while
    the planner keeps detecting misses is the measured false-start signature."""
    m, t, planner, _ = _mission()
    _to_race(m, t, planner, idx=3)            # base index 3 (never rewinds)
    planner.misses = 2
    assert not m.tick(_est(), _vs(sim_ms=9000, idx=3))
    assert m.stop_reason == "dsq_suspected"


def test_dsq_not_suspected_after_a_confirmed_pass():
    m, t, planner, _ = _mission()
    _to_race(m, t, planner, idx=3)
    m.tick(_est(), _vs(sim_ms=5000, idx=4, last_ns=7_000_000_000))
    planner.misses = 2
    assert m.tick(_est(), _vs(sim_ms=9000, idx=4))
    assert m.stop_reason is None              # genuine misses, not a DSQ


def test_planner_abort_passes_through_verbatim():
    m, t, planner, _ = _mission()
    _to_race(m, t, planner)
    m.tick(_est(), _vs(sim_ms=5000, idx=1, last_ns=3_000_000_000))
    planner.abort_reason = "miss_retries_exhausted"
    assert not m.tick(_est(), _vs(sim_ms=9000, idx=1))
    assert m.stop_reason == "miss_retries_exhausted"


def test_dsq_preempts_the_abort_passthrough():
    m, t, planner, _ = _mission()
    _to_race(m, t, planner)
    planner.misses = 4
    planner.abort_reason = "miss_retries_exhausted"
    assert not m.tick(_est(), _vs(sim_ms=9000))
    assert m.stop_reason == "dsq_suspected"


# ---- finish ---------------------------------------------------------------------


def test_finish_hovers_then_stops_race_finished():
    m, t, planner, _ = _mission(finish_hold_s=2.0)
    _to_race(m, t, planner)
    t[0] = 10.0
    est = _est(pos=(30.0, 5.0, -2.0))
    assert m.tick(est, _vs(sim_ms=9000, finish_ns=70_000_000_000))
    assert m.phase == FINISH
    sp = m.override_setpoint(est, Setpoint(position=GATE, yaw=0.0))
    assert sp is not None and sp.position == est.position   # hover in place
    t[0] = 12.1
    assert not m.tick(est, _vs(sim_ms=9100, finish_ns=70_000_000_000))
    assert m.stop_reason == "race_finished"


def test_finish_preempts_the_terminal_ladder():
    m, t, planner, _ = _mission(finish_hold_s=0.0)
    _to_race(m, t, planner)
    planner.abort_reason = "miss_retries_exhausted"
    assert not m.tick(_est(), _vs(sim_ms=9000, finish_ns=1))
    assert m.stop_reason == "race_finished"


# ---- splits / summary -----------------------------------------------------------


def test_splits_record_nanoseconds_and_absorb_the_status_lag():
    m, t, planner, _ = _mission()
    _to_race(m, t, planner)
    # Index bump arrives one status period before its race time stamp.
    m.tick(_est(), _vs(sim_ms=5000, idx=1, last_ns=-1))
    m.tick(_est(), _vs(sim_ms=5250, idx=1, last_ns=8_500_000_000))
    m.tick(_est(), _vs(sim_ms=9000, idx=2, last_ns=12_000_000_000))
    splits = m.summary_fields()["gate_splits"]
    assert [s["index"] for s in splits] == [1, 2]
    assert splits[0]["last_gate_race_time_ns"] == 8_500_000_000
    assert splits[1]["last_gate_race_time_ns"] == 12_000_000_000
    assert m.gates_passed == 2


def test_summary_includes_the_scale_check_when_the_estimator_offers_it():
    """The §8.4 scale verdict must land in summary.json — the first live run
    didn't record it and the gate-2 strike was undiagnosable (§12)."""
    class ScaleEstimator:
        def scale_stats(self):
            return {"inner": (1.0731, 42.5), "outer": (0.9812, 7.0)}

    planner = StubPlanner()
    m = VQ2Mission(None, planner=planner, estimator=ScaleEstimator())
    s = m.summary_fields()
    assert s["scale_check"] == {
        "inner": {"ratio": 1.0731, "weight": 42.5},
        "outer": {"ratio": 0.9812, "weight": 7.0},
    }
    assert VQ2Mission(None, planner=planner).summary_fields()["scale_check"] is None


def test_trace_emits_at_the_configured_interval(caplog):
    import logging as _logging

    m, t, planner, _ = _mission(trace_interval_s=1.0)
    with caplog.at_level(_logging.INFO, logger="aigp.mission.vq2"):
        m.tick(_est(), _vs(sim_ms=500))
        t[0] = 0.5
        m.tick(_est(), _vs(sim_ms=700))          # inside the interval: no line
        t[0] = 1.1
        m.tick(_est(anchor=False), _vs(sim_ms=900))
    traces = [r.message for r in caplog.records if r.message.startswith("trace ")]
    assert len(traces) == 2                      # first tick + after 1 s
    assert "anchor=0@(20.0,0.0,-2.0)" in traces[0]
    assert "anchor=-" in traces[1]
    m2, t2, p2, _ = _mission(trace_interval_s=0.0)
    with caplog.at_level(_logging.INFO, logger="aigp.mission.vq2"):
        caplog.clear()
        m2.tick(_est(), _vs(sim_ms=500))
    assert not any(r.message.startswith("trace ") for r in caplog.records)


def test_collision_tallies_and_summary_fields():
    m, t, planner, _ = _mission()
    for _ in range(5):
        m.on_collision(1, 1, 0.4)             # ground-scrape spam: count only
    m.on_collision(7, 2, 34.0)
    s = m.summary_fields()
    assert s["mission"]["collisions_threat1"] == 5
    assert s["mission"]["collisions_threat2plus"] == [
        {"id": 7, "threat_level": 2, "impulse": 34.0}]
    assert s["mission"]["mode"] == "training"
    assert s["finished"] is False


# ---- mode discipline ------------------------------------------------------------


def test_mode_is_validated_and_kwarg_overrides_config():
    planner = StubPlanner()
    m = VQ2Mission({"mode": "training"}, planner=planner, mode="competitive")
    assert m.mode == "competitive"
    with pytest.raises(ValueError, match="unknown mission mode"):
        VQ2Mission({"mode": "race-me"}, planner=planner)


def test_competitive_locks_out_the_reset():
    from pathlib import Path

    from aigp.vq2 import run_vq2
    cfg = Path(__file__).resolve().parent.parent / "config" / "default.toml"
    with pytest.raises(ValueError, match="Training-only"):
        run_vq2(cfg, mode="competitive", reset_first=True)


# ---- MissionGatedPlanner --------------------------------------------------------


def test_gated_planner_holds_the_real_planner_back_until_launch():
    m, t, planner, _ = _mission()
    gated = MissionGatedPlanner(planner, m)
    est = _est(pos=(1.0, 2.0, -0.2))
    sp = gated.next_setpoint(est, _vs())
    assert planner.ticks == 0                 # takeoff timer must NOT start
    assert sp.position == est.position        # inert hold (override -> None)
    m.tick(_est(), _vs(sim_ms=500))
    m.tick(_est(), _vs(sim_ms=1300))          # hold -> launch
    assert m.flying
    gated.next_setpoint(est, _vs())
    assert planner.ticks == 1
