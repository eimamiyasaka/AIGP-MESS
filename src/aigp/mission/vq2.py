"""VQ2 race lifecycle (plan2 Phase 6) — the phase machine around Phases 2–5.

Reuses the VQ1 phase machine's proven SHAPE (git history pre-3052080) with the
vision-only stack's realities (docs/sim_findings2.md §10):

  bringup   wait for live telemetry, a real race status, and PROOF the whole
            camera → GateDetector → DetectionRelay → VisualInertialEstimator
            chain works: the estimator holding a gate anchor. On the measured
            course gate 0 anchors from the pad; ``require_fix_in_bringup``
            exists in case the real pad turns out not to see a gate.
  hold      START DISCIPLINE (proven in VQ1 — do not redesign): command
            NOTHING until ``sim_boot_time_ms >= race_start_boot_time_ms +
            start_margin_ms``, evaluated on RECEIVED status only, never
            extrapolated — sim_boot lags reality (~4 Hz status), so a release
            can only ever be late. Moving early is a false-start DSQ.
  launch    the planner's own validated takeoff IS the launch (1.5 m, loose,
            time-capped — deliberately below gate height, §10); the mission's
            job is gating WHEN the planner starts being ticked. run_pipeline
            ticks the planner every loop unconditionally and its takeoff
            timer starts on first tick, so ticking it through bringup/hold
            would burn its timeout on the pad — :class:`MissionGatedPlanner`
            holds it back until ``mission.flying``. Race when the planner
            leaves its takeoff state (safety-capped).
  race      planner + controller fly; every ``active_gate_index`` increment is
            recorded as a split from ``last_gate_race_time`` (NANOSECONDS
            since race start; it can lag the index bump by a status period,
            so the last split keeps updating until it lands).
  recover   the planner's hold+scan IS the stabilise/re-acquire behaviour —
            blind translation is unrecoverable in a no-damping sim, so the
            mission never fights it. It times it instead: continuous search
            beyond ``recover_budget_s`` stops with ``lost_visual`` (the
            estimator's self-healing has budgets — association cap 6 m,
            re-anchor 10 m — beyond which no amount of waiting helps), and a
            search whose DETECTOR saw nothing since entry stops earlier at
            ``blind_search_budget_s`` (§13.16: 0/5 detector-blind scans ever
            recovered; the spared tail is where drift-strikes happened).
  finish    ``is_finished`` (outside bringup/hold — a finish seen before we
            ever flew is a stale status from a previous session) → hover
            briefly → stop ``race_finished``.

Terminal stop reasons, each distinct: ``race_finished``, ``time_cap`` (sim
clock from race start), ``link_loss`` (estimate stale — IMU/link death — the
controller already zero-rates on it, the mission just stops), ``lost_visual``,
``dsq_suspected``, ``bringup_timeout``, ``race_reset`` (the sim re-racked the
race mid-flight — its own crash detector tripped, §13.7; everything the
estimator says after a crash is fiction by design, so stopping IS the
recovery), plus the planner's ``abort_reason`` (``miss_retries_exhausted``)
passed through verbatim.

There is NO explicit DSQ field in the race status. A false start looks like an
active race whose gate index never advances (measured on fake_sim v3, which
freezes the index) — but so does a genuinely missed gate 0, and after ANY
frozen-index crossing a second attempt is structurally unlikely (measured on
the e2e course: the through-gate blackout plus the ~4.5 m camera blind zone
plus datum drift past the estimator's 6 m association cap ends in the
unrecoverable blind-drift regime, sim_findings2 §10). The discriminator is
the IMU during the countdown: a false start IS pre-start motion, and the
mission commands nothing before release, so sustained body rates OR an accel
norm off the rest signature observed before ``race_start_boot_time_ms``
(``dsq_prestart_gyro_rad_s`` / ``dsq_prestart_accel_ms2``) arm a pre-start
motion flag. ``dsq_suspected`` then fires on an active race + zero
index increments + EITHER one planner miss with the flag armed OR
``dsq_miss_threshold`` misses without it (repeated misses on centred
re-approaches carry the same suspicion on their own). A quiet-countdown run
that misses gate 0 once and then loses vision stays ``lost_visual``. The
check deliberately precedes the abort passthrough.

Mode discipline: ``mode = "training" | "competitive"``. The mission itself
never resets the sim; the lockout for developmental tools lives in
:func:`aigp.vq2.run_vq2`, and the mode is validated here and recorded in the
run summary (run bundles are audit evidence).
"""

from __future__ import annotations

import logging
import math
import time
from collections.abc import Callable

from aigp.estimation import StateEstimate
from aigp.planning import Planner, Setpoint
from aigp.state.vehicle_state import VehicleState

from . import MissionStatus

log = logging.getLogger(__name__)

TRAINING = "training"
COMPETITIVE = "competitive"

# Phases (exposed via .phase for tests/telemetry).
BRINGUP = "bringup"
HOLD = "hold"
LAUNCH = "launch"
RACE = "race"
RECOVER = "recover"
FINISH = "finish"
STOPPED = "stopped"

_MAX_THREAT2_EVENTS = 20
_G = 9.81   # rest |accel| — 9.81 on the tilted pad too (measured rest norm)


class VQ2Mission:
    """Phase machine driving the VQ2 lifecycle around the Phase 2–5 subsystems.

    Constructor takes the ``[mission]`` config dict (every knob has a code
    default so an empty dict works), the :class:`GateRelativePlanner` whose
    ``state`` / ``abort_reason`` / ``misses`` it consumes, and optionally the
    controller (its ``reset()`` is called at launch to drop integrator state
    accumulated while idle). ``mode=`` overrides the config's mode (the CLI
    flag wins). ``clock`` is injectable for unit tests.
    """

    suppress_arm = True  # the sim auto-arms; send nothing we don't have to

    def __init__(self, config: dict | None = None, *, planner: Planner,
                 controller=None, estimator=None, mode: str | None = None,
                 clock: Callable[[], float] = time.monotonic) -> None:
        cfg = dict(config or {})
        self._planner = planner        # needs .state / .abort_reason / .misses
        self._controller = controller  # optional .reset()
        self._estimator = estimator    # optional .scale_stats() -> summary
        self._clock = clock

        self.mode = str(mode if mode is not None else cfg.get("mode", TRAINING))
        if self.mode not in (TRAINING, COMPETITIVE):
            raise ValueError(f"unknown mission mode: {self.mode!r} "
                             f"(expected {TRAINING!r} or {COMPETITIVE!r})")
        self.race_cap_s = float(cfg.get("race_cap_s", 450.0))
        self.start_margin_ms = int(cfg.get("start_margin_ms", 200))
        self.bringup_timeout_s = float(cfg.get("bringup_timeout_s", 60.0))
        self.require_fix_in_bringup = bool(cfg.get("require_fix_in_bringup", True))
        self.launch_timeout_s = float(cfg.get("launch_timeout_s", 15.0))
        self.recover_budget_s = float(cfg.get("recover_budget_s", 20.0))
        # Blind-search early exit (§13.16): a search in which the DETECTOR
        # saw nothing at all never recovered in any measured run (0/5 on
        # 2026-07-31 night; the remaining budget is where drift-strikes
        # happen). A search that has seen even one raw detection keeps the
        # full recover_budget_s (attempt-14-style recoveries).
        self.blind_search_budget_s = float(cfg.get("blind_search_budget_s", 8.0))
        self.link_loss_s = float(cfg.get("link_loss_s", 2.0))
        self.finish_hold_s = float(cfg.get("finish_hold_s", 2.0))
        self.dsq_miss_threshold = int(cfg.get("dsq_miss_threshold", 2))
        self.dsq_prestart_gyro_rad_s = float(
            cfg.get("dsq_prestart_gyro_rad_s", 0.15))
        self.dsq_prestart_accel_ms2 = float(
            cfg.get("dsq_prestart_accel_ms2", 1.5))
        # Estimator/planner health trace into run.log (0 disables). Added
        # after the first live run (sim_findings2 §12): the bundle recorded
        # every MAVLink byte but nothing about what the ESTIMATOR believed,
        # which left the gate-2 bar strike undiagnosable.
        self.trace_interval_s = float(cfg.get("trace_interval_s", 0.5))

        self.phase = BRINGUP
        self._stop_reason: str | None = None
        self._stop_detail: str | None = None
        self._t0: float | None = None
        self._phase_since: float | None = None
        self._base_index: int | None = None      # first REAL status's index
        self._last_index: int | None = None
        self._last_sim_ms: int = -1              # race-reset detector (§13.16)
        self._splits: list[dict] = []
        self._finished_seen = False
        self._stale_since: float | None = None
        self._search_since: float | None = None
        self._finish_sp: Setpoint | None = None
        self._prestart_motion = False       # IMU saw motion before race start
        self._prestart_gyro_ticks = 0
        self._next_trace: float | None = None
        # Collision tallies (appended from the bridge rx thread; reads are racy
        # but only ever monotonic counters — fine for a summary).
        self._threat1_count = 0
        self._threat2_events: list[dict] = []
        self._last_status = MissionStatus(
            is_active=False, active_gate_index=0, target_gate=None, elapsed_s=0.0
        )

    # ---- pipeline hooks ---------------------------------------------------------

    @property
    def stop_reason(self) -> str | None:
        return self._stop_reason

    @property
    def flying(self) -> bool:
        """True once the planner may be ticked (MissionGatedPlanner's gate)."""
        return self.phase in (LAUNCH, RACE, RECOVER)

    @property
    def gates_passed(self) -> int:
        """Index increments since the first real race status this run saw."""
        if self._base_index is None or self._last_index is None:
            return 0
        return self._last_index - self._base_index

    def on_collision(self, collision_id: int, threat_level: int,
                     impulse: float) -> None:
        """Bridge rx-thread callback. Threat-1 = ground-scrape spam, never
        terminal (count only); anything above is logged for the summary and
        flight continues."""
        if threat_level <= 1:
            self._threat1_count += 1
        elif len(self._threat2_events) < _MAX_THREAT2_EVENTS:
            self._threat2_events.append({
                "id": collision_id, "threat_level": threat_level,
                "impulse": round(impulse, 3),
            })

    def override_setpoint(self, estimate: StateEstimate,
                          planner_setpoint: Setpoint) -> Setpoint | None:
        """What the controller may fly this loop. None = send NOTHING (the
        false-start guard: zero commands of any kind before race start)."""
        if self.phase in (BRINGUP, HOLD, STOPPED):
            return None
        if self.phase == FINISH:
            return self._finish_sp
        return planner_setpoint  # launch / race / recover — the planner's call

    def summary_fields(self) -> dict:
        # The §8.4 scale verdict: per-square PnP/IMU range-rate ratio — a
        # value away from 1.0 says the assumed gate size is wrong by that
        # factor. THE question after any real run (the first one didn't
        # record it and the gate strike was undiagnosable).
        scale_stats = getattr(self._estimator, "scale_stats", None)
        scale = {sq: {"ratio": round(r, 4), "weight": round(w, 1)}
                 for sq, (r, w) in scale_stats().items()} if scale_stats else None
        return {
            "gates_passed": self.gates_passed,
            "gate_splits": list(self._splits),
            "scale_check": scale,
            "finished": self._finished_seen,
            "mission": {
                "mode": self.mode,
                "phase": self.phase,
                "stop_reason": self._stop_reason,
                "stop_detail": self._stop_detail,
                "planner_state": getattr(self._planner, "state", None),
                "planner_abort_reason": getattr(self._planner, "abort_reason", None),
                "planner_misses": getattr(self._planner, "misses", 0),
                "prestart_motion": self._prestart_motion,
                "collisions_threat1": self._threat1_count,
                "collisions_threat2plus": list(self._threat2_events),
            },
        }

    def status(self) -> MissionStatus:
        return self._last_status

    # ---- the phase machine ------------------------------------------------------

    def tick(self, estimate: StateEstimate, vehicle_state: VehicleState) -> bool:
        now = self._clock()
        if self._t0 is None:
            self._t0 = now
            self._phase_since = now
        rs = vehicle_state.race_status
        if self._base_index is None and (rs.sim_boot_time_ms > 0
                                         or rs.race_start_boot_time_ms >= 0):
            # First REAL race status (the default snapshot is all-zero).
            # Passes are counted relative to the first index this run
            # observed; a mid-run rewind is the sim's race reset and is
            # handled explicitly below (§13.7/§13.16 — the "never rewinds"
            # doctrine this comment used to state is measured-false).
            self._base_index = self._last_index = rs.active_gate_index
        self._record_splits(rs, now)
        # Sim race reset (§13.7 crash detector, §13.16): the sim re-racks the
        # race once the drone stops flying — active_gate_index rewinds AND
        # sim_boot_time_ms reboots. BOTH detectors are needed: a reset before
        # the first gate rewinds 0 -> 0 and only the clock betrays it. Mid-
        # flight it is terminal (attempt 21 flew 20 s of estimator fiction
        # before lost_visual fired). In bringup/hold a rewind is the Training
        # on_start reset racing our first (stale) status — re-latch the
        # pass-counting datum instead of stopping. FINISH is exempt: a
        # deceleration clip after the last crossing must not overwrite
        # race_finished.
        rewound = (self._last_index is not None
                   and rs.active_gate_index < self._last_index)
        rebooted = (self._last_sim_ms > 0 and rs.sim_boot_time_ms > 0
                    and rs.sim_boot_time_ms < self._last_sim_ms - 1000)
        if rewound or rebooted:
            if self.phase in (LAUNCH, RACE, RECOVER):
                return self._stop("race_reset", detail=(
                    f"index {self._last_index}->{rs.active_gate_index}, "
                    f"sim_ms {self._last_sim_ms}->{rs.sim_boot_time_ms} "
                    f"({self.gates_passed} passed)"))
            if self.phase in (BRINGUP, HOLD):
                self._base_index = self._last_index = rs.active_gate_index
                self._splits.clear()
        if rs.sim_boot_time_ms > 0:
            self._last_sim_ms = rs.sim_boot_time_ms
        self._finished_seen = self._finished_seen or rs.is_finished
        self._sense_prestart_motion(estimate, vehicle_state, rs)

        self._last_status = MissionStatus(
            is_active=rs.is_active,
            active_gate_index=rs.active_gate_index,
            target_gate=None,   # 3391 never transmits track data
            elapsed_s=now - self._t0,
        )

        if self.phase == STOPPED:
            return False

        # Finish always wins over the other terminal conditions — but only
        # once we have actually FLOWN. An is_finished seen while still on the
        # pad is a stale status from a previous race; bringup/hold treat it as
        # "not ready yet" and let bringup_timeout catch a session that really
        # is over.
        if rs.is_finished and self.phase not in (BRINGUP, HOLD):
            if self.phase != FINISH:
                self._enter_finish(estimate, now)
        if self.phase == FINISH:
            if now - self._phase_since >= self.finish_hold_s:
                return self._stop("race_finished")
            return True

        # Terminal ladder (each a distinct stop_reason). dsq_suspected before
        # the abort passthrough: with a frozen index every crossing is a
        # "miss", so retries exhausting is the DSQ's downstream symptom. With
        # pre-start motion on record ONE miss is enough (a second attempt
        # after a frozen-index crossing is structurally unlikely — module
        # docstring); without it, repeated misses carry the suspicion.
        misses = getattr(self._planner, "misses", 0)
        if (rs.is_active and self.gates_passed == 0
                and (misses >= self.dsq_miss_threshold
                     or (self._prestart_motion and misses >= 1))):
            return self._stop("dsq_suspected", detail=(
                f"active race, index frozen at {rs.active_gate_index} "
                f"after {misses} planner miss(es); pre-start motion "
                f"{'observed' if self._prestart_motion else 'not observed'}"))
        abort = getattr(self._planner, "abort_reason", None)
        if abort is not None:
            return self._stop(str(abort), detail="planner abort")
        if (self.phase != BRINGUP
                and rs.race_start_boot_time_ms >= 0
                and rs.sim_boot_time_ms - rs.race_start_boot_time_ms
                >= self.race_cap_s * 1000.0):
            # BRINGUP is exempt for the same reason a stale is_finished is
            # "not ready": the first status after our reset command can
            # still describe the PREVIOUS session's race (measured: attempt
            # 67 bringup saw attempt 66's crashed race, 19 min old, and
            # time_capped at t=0 before the reset's fresh status arrived).
            return self._stop("time_cap")
        if estimate.stale:
            if self._stale_since is None:   # not `or`: a 0.0 clock is falsy
                self._stale_since = now
            if (self.phase != BRINGUP
                    and now - self._stale_since >= self.link_loss_s):
                return self._stop(
                    "link_loss", detail=f"stale sources: {estimate.stale_sources}")
        else:
            self._stale_since = None

        if self.phase == BRINGUP:
            self._tick_bringup(estimate, rs, now)
        elif self.phase == HOLD:
            self._tick_hold(rs, now)
        elif self.phase == LAUNCH:
            self._tick_launch(estimate, now)
        elif self.phase in (RACE, RECOVER):
            self._tick_race_recover(estimate, now)
        self._trace(estimate, rs, now)
        return self.phase != STOPPED

    def _trace(self, estimate: StateEstimate, rs, now: float) -> None:
        """Periodic one-line estimator/planner health trace into run.log —
        what the first live run was missing (sim_findings2 §12)."""
        if self.trace_interval_s <= 0:
            return
        if self._next_trace is not None and now < self._next_trace:
            return
        self._next_trace = now + self.trace_interval_s
        v = estimate.velocity
        g = estimate.gate_position
        log.info(
            "trace phase=%s planner=%s idx=%d fix=%s sig=%.2f anchor=%s "
            "est=(%.1f,%.1f,%.1f) |v|=%.2f",
            self.phase, getattr(self._planner, "state", "?"),
            rs.active_gate_index,
            "-" if estimate.fix_age_s is None else f"{estimate.fix_age_s:.2f}",
            estimate.position_sigma_m,
            "-" if g is None else
            f"{estimate.gate_index}@({g[0]:.1f},{g[1]:.1f},{g[2]:.1f})",
            *estimate.position,
            math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]),
        )

    def _sense_prestart_motion(self, estimate: StateEstimate,
                               vehicle_state: VehicleState, rs) -> None:
        """The DSQ discriminator: the mission commands nothing before release,
        so motion while the RECEIVED status still shows the countdown means
        the drone physically moved before race start. Rotation shows on the
        body rates; a pure-translation false start (the pad-slide/hop mode)
        has ZERO rates and shows only on the raw accel norm leaving the rest
        signature (|a| = g on the tilted pad too). Latching (never cleared):
        the evidence matters at the first frozen-index miss, long after the
        motion stopped."""
        if self._prestart_motion or self.phase not in (BRINGUP, HOLD):
            return
        if rs.sim_boot_time_ms <= 0:
            return                      # no real status yet — nothing to date it
        if 0 <= rs.race_start_boot_time_ms <= rs.sim_boot_time_ms:
            return                      # race already started (received status)
        w = estimate.angular_velocity
        moving = math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]) \
            > self.dsq_prestart_gyro_rad_s
        a = vehicle_state.imu_accel
        if a is not None:
            a_norm = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
            moving = moving or abs(a_norm - _G) > self.dsq_prestart_accel_ms2
        if moving:
            self._prestart_gyro_ticks += 1
            if self._prestart_gyro_ticks >= 3:      # noise-robust: ~33 ms at 90 Hz
                self._prestart_motion = True
                log.warning("pre-start motion observed (gyro/accel during the "
                            "countdown) — a false-start DSQ is likely")
        else:
            self._prestart_gyro_ticks = 0

    # ---- per-phase steps --------------------------------------------------------

    def _tick_bringup(self, estimate: StateEstimate, rs, now: float) -> None:
        chain_ok = (not self.require_fix_in_bringup
                    or estimate.gate_position is not None)
        ready = (not estimate.stale
                 and rs.race_start_boot_time_ms >= 0
                 and not rs.is_finished     # stale finish from a previous race
                 and chain_ok)
        if ready:
            log.info("bringup complete (telemetry + race status + %s); "
                     "holding for race start",
                     "gate anchor" if self.require_fix_in_bringup
                     else "no anchor required")
            self._enter(HOLD, now)
        elif now - self._t0 >= self.bringup_timeout_s:
            self._stop("bringup_timeout", detail=(
                f"stale_sources={estimate.stale_sources} "
                f"race_start_ms={rs.race_start_boot_time_ms} "
                f"finished={rs.is_finished} "
                f"anchor={'yes' if estimate.gate_position is not None else 'no'}"))

    def _tick_hold(self, rs, now: float) -> None:
        if rs.is_finished:
            return  # stale finish (a race cannot end before it starts) — wait
        if rs.sim_boot_time_ms < rs.race_start_boot_time_ms + self.start_margin_ms:
            return  # countdown running — keep commanding nothing
        if self._controller is not None and hasattr(self._controller, "reset"):
            self._controller.reset()
        log.info("race started (sim_ms=%d start_ms=%d margin=%d ms) — launching",
                 rs.sim_boot_time_ms, rs.race_start_boot_time_ms,
                 self.start_margin_ms)
        self._enter(LAUNCH, now)

    def _tick_launch(self, estimate: StateEstimate, now: float) -> None:
        state = getattr(self._planner, "state", RACE)
        if state != "takeoff":
            log.info("launch complete (planner state %r) — racing", state)
            self._enter(RACE, now)
            self._tick_race_recover(estimate, now)
        elif now - self._phase_since >= self.launch_timeout_s:
            # The planner's takeoff is itself time-capped, so this is a
            # belt-and-braces transition, not a flight-path change.
            log.warning("launch timeout — treating as racing")
            self._enter(RACE, now)

    def _tick_race_recover(self, estimate: StateEstimate, now: float) -> None:
        searching = getattr(self._planner, "state", None) == "search"
        if searching:
            if self._search_since is None:  # not `or`: a 0.0 clock is falsy
                self._search_since = now
            if self.phase != RECOVER:
                log.warning("planner searching — recover phase")
                self._enter(RECOVER, now)
            dur = now - self._search_since
            # Blind-search early exit (§13.16): detection_age_s greater than
            # the search duration means the last RAW detection predates
            # search entry — the scan sees literally nothing, and no such
            # search has ever recovered. One detection seen t seconds into
            # the search keeps age = dur - t < dur forever, disarming this
            # exit for the rest of the search (deliberate: it might recover).
            age = getattr(estimate, "detection_age_s", None)
            if dur >= self.blind_search_budget_s and (age is None or age > dur):
                self._stop("lost_visual", detail=(
                    f"blind search: no raw detections in {dur:.1f} s "
                    f"({getattr(self._planner, 'misses', 0)} misses, "
                    f"{self.gates_passed} passed)"))
                return
            if dur >= self.recover_budget_s:
                self._stop("lost_visual", detail=(
                    f"planner searched {dur:.1f} s "
                    f"without re-acquiring "
                    f"({getattr(self._planner, 'misses', 0)} misses, "
                    f"{self.gates_passed} passed)"))
        else:
            self._search_since = None
            if self.phase == RECOVER:
                log.info("planner re-acquired — racing")
                self._enter(RACE, now)

    # ---- internals --------------------------------------------------------------

    def _enter(self, phase: str, now: float) -> None:
        self.phase = phase
        self._phase_since = now

    def _enter_finish(self, estimate: StateEstimate, now: float) -> None:
        self._finish_sp = Setpoint(position=estimate.position,
                                   yaw=estimate.attitude_rpy[2])
        log.info("race finished — hovering %.1f s before stopping",
                 self.finish_hold_s)
        self._enter(FINISH, now)

    def _stop(self, reason: str, detail: str | None = None) -> bool:
        self.phase = STOPPED
        self._stop_reason = reason
        self._stop_detail = detail
        log.info("mission stop: %s%s", reason, f" ({detail})" if detail else "")
        return False

    def _record_splits(self, rs, now: float) -> None:
        if self._last_index is not None and rs.active_gate_index > self._last_index:
            self._splits.append({
                "index": rs.active_gate_index,
                # NANOSECONDS since race start (measured, sim_findings2 §6).
                "last_gate_race_time_ns": rs.last_gate_race_time,
                "sim_boot_time_ms": rs.sim_boot_time_ms,
                "t_wall_s": round(now - (self._t0 or now), 3),
            })
            self._last_index = rs.active_gate_index
            log.info("gate split: index -> %d (race time %s ns)",
                     rs.active_gate_index, rs.last_gate_race_time)
        elif self._splits and rs.last_gate_race_time >= 0:
            # last_gate_race_time can lag the index bump by a status period.
            # A legitimate lag update is always a non-negative ns stamp; the
            # post-race-reset -1 must never overwrite a recorded split
            # (plan3 §8: "post-reset, summary.json split times are -1").
            last = self._splits[-1]
            if rs.last_gate_race_time != last["last_gate_race_time_ns"]:
                last["last_gate_race_time_ns"] = rs.last_gate_race_time


class MissionGatedPlanner:
    """Planner wrapper that holds the real planner back until the mission flies.

    run_pipeline ticks its planner every loop unconditionally, but
    GateRelativePlanner's state machine must not run before launch: its
    takeoff captures its origin and starts its (8 s) timeout on the FIRST
    tick, so ticking it through bringup/hold would hand a pad-bound drone
    straight to pursuit. Until ``mission.flying`` this returns a hold at the
    current estimate — which the mission's override discards anyway (None =
    command nothing).
    """

    def __init__(self, inner: Planner, mission: VQ2Mission) -> None:
        self._inner = inner
        self._mission = mission

    def next_setpoint(self, estimate: StateEstimate,
                      vehicle_state: VehicleState) -> Setpoint:
        if self._mission.flying:
            return self._inner.next_setpoint(estimate, vehicle_state)
        return Setpoint(position=estimate.position,
                        yaw=estimate.attitude_rpy[2])
