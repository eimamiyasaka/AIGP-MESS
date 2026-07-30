"""Gate-relative velocity guidance (VQ2 Phase 5).

The planner chases the estimator's anchored gate (`StateEstimate.gate_position`
/ `gate_normal`, local frame) with a **velocity** setpoint — position error
against the drifting local datum is meaningless (plan2 §2), so only
gate-relative geometry and short-horizon velocity are commanded. Position mode
is used solely where holding a spot IS the intent: takeoff, search hover, and
the abort hold.

Guidance shape (validated truth-guided in tests/test_vio_full_course.py, and
shaped by the measured facts in docs/sim_findings2.md §9):

* Signed plane distance d = (p - gate) . normal (normal points down-track, the
  estimator's convention; d < 0 = before the gate). While d < -switch_distance
  the aim is the APPROACH point ``centre - approach_offset * normal`` — this
  aligns the flight path with the gate axis first, because direct pursuit of a
  beyond-gate point measurably cuts corners into the sim's ~3 m lateral
  advancement bound. From d >= -switch_distance the aim is the THROUGH point
  ``centre + through_offset * normal``. switch_distance sits BEYOND the
  approach point's own distance on purpose: switching exactly at the approach
  point parks the drone on the boundary (measured deadlock).
* The camera's 20° up-tilt border-clips the gate inside ~4.5 m — every
  crossing ends open-loop. Inside the switch the speed locks constant at the
  (possibly retry-reduced) crossing speed and vision-health throttling is
  suspended: braking there both lengthens the blind window and tilts the
  drone at near-hover |f|, corrupting attitude exactly when vision is gone.
* Outside the blind zone, speed scales down with vision health (fix_age_s /
  position_sigma_m — NEVER `stale`, which means IMU/link death and already
  zero-rates the controller). Never fly blind at full speed.
* Yaw faces the gate centre until nearly at the plane, then the gate normal —
  the camera is the sensor, so pointing it down-track is what feeds the
  estimator's look-through clusters for the next gate.

Sequencing is `active_gate_index` increments, counted relative to the value at
route start — the only authoritative pass confirmation. The estimator already
hands its anchor over on the same signal; anchor-gap windows (through-gate
blackout, post-turn re-acquisition) are coasted at the last commanded
velocity for a bounded time, then become a position-hold search with a slow
yaw scan. A plane crossed (by the estimate) without an index increment within
a grace window is a MISS: brake back to the approach point at reduced speed,
re-approach slower; bounded retries, then a reasoned abort (`abort_reason`),
which Phase 6's mission consumes.

Ribbon-primary transit (sim_findings2 §13): with a ``ribbon=`` heading source
(the RibbonTracker's view), the planner follows the course ribbon BETWEEN
gates — the TRANSIT state — and gate pursuit owns the terminal approach
(anchor fresh AND within ``engage_range_m``; engagement is one-way — a fresh
anchor always beats the ribbon). Transit flies pure pursuit of the look-ahead
bearing (converges cross-track; a raw tangent never would), holds
``transit_alt_m`` above the pad, yaws along the tangent so the camera looks
down-course (feeding the estimator's clusters and its anchor-selection hint),
and derates speed on fix health — the ribbon closes heading, not velocity,
and velocity is unobservable blind. Coast survives as the through-gate
open-loop crossing (the ribbon under the drone is below the FOV exactly
there); search seeds its scan from the last ribbon tangent instead of a blind
360° and can exit to transit on a sustained ribbon alone. ``ribbon=None``
preserves the legacy Phase 5 behaviour exactly.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from typing import Any, Protocol

from aigp.estimation import StateEstimate
from aigp.planning import Setpoint
from aigp.state.vehicle_state import VehicleState

Vec3 = tuple[float, float, float]

# States (exposed via .state for tests/telemetry). The mission string-compares
# "takeoff" and "search" only; every other name reads as normal racing.
TAKEOFF = "takeoff"
TRANSIT = "transit"
PURSUE = "pursue"
COAST = "coast"
SEARCH = "search"
MISS_RETURN = "miss_return"
ABORT = "abort"


class RibbonSource(Protocol):
    """Anything publishing ribbon headings (duck-typed to the RibbonTracker's
    `heading_view()`; structural so planning does not import perception).
    `latest()` returns an object with `tangent_azimuth`, `lookahead_azimuth`
    [rad, world NED], `valid` and `t_mono` attributes, or None."""

    def latest(self) -> Any | None: ...


def _wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _norm(v: Vec3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


class GateRelativePlanner:
    """StateEstimate -> velocity Setpoint pursuit of the anchored gate.

    Constructor takes the ``[planning]`` config dict; every knob has a code
    default so an empty section works. ``clock`` is injectable for unit tests.
    """

    def __init__(self, config: dict | None = None, *,
                 clock: Callable[[], float] = time.monotonic,
                 ribbon: RibbonSource | None = None) -> None:
        cfg = dict(config or {})
        self._clock = clock
        self._ribbon = ribbon
        # Aim-point geometry (validated shape: 4 m approach, 5 m through,
        # switch at 4.5 m — before the approach point's own distance).
        self.approach_offset_m = float(cfg.get("approach_offset_m", 4.0))
        self.through_offset_m = float(cfg.get("through_offset_m", 5.0))
        self.switch_distance_m = float(cfg.get("switch_distance_m", 4.5))
        # Speeds. Phase 5 is the conservative rung; Phase 8 raises them.
        self.cruise_speed = float(cfg.get("cruise_speed", 3.0))       # approach [m/s]
        self.crossing_speed = float(cfg.get("crossing_speed", 3.0))   # blind zone [m/s]
        self.min_speed = float(cfg.get("min_speed", 0.8))             # health floor [m/s]
        # Vision-health throttling (outside the blind zone only).
        self.fix_age_slow_s = float(cfg.get("fix_age_slow_s", 1.0))
        self.sigma_slow_m = float(cfg.get("sigma_slow_m", 1.5))
        # Give up on the anchor entirely when the fix is this stale: throttling
        # bounds the speed of a blind pursuit but not its duration, and an
        # anchor with no recent correction is a fiction the estimator drifts
        # away from — hold and scan instead. Must sit well above the through-
        # gate blind window (~1–1.5 s) plus an injected dropout.
        self.fix_timeout_s = float(cfg.get("fix_timeout_s", 4.0))
        # Search only hands back to pursuit on a FRESH fix (not on the mere
        # presence of the anchor that just timed out, or the pair oscillates).
        self.fix_reacquire_s = float(cfg.get("fix_reacquire_s", 1.0))
        # Anchor-gap policy: coast the last command, then hold + scan.
        self.coast_timeout_s = float(cfg.get("coast_timeout_s", 2.0))
        self.scan_delay_s = float(cfg.get("scan_delay_s", 2.0))
        self.scan_rate = float(cfg.get("scan_rate", 0.5))             # [rad/s]
        # Miss handling.
        self.miss_grace_s = float(cfg.get("miss_grace_s", 1.2))
        # A vision-interrupted recovery can re-detect the SAME physical miss
        # after its search hold (the timer re-arms in pursue), so the budget
        # counts detections, not distinct misses — 3 covers one interruption.
        self.miss_retries = int(cfg.get("miss_retries", 3))
        self.retry_speed_factor = float(cfg.get("retry_speed_factor", 0.6))
        self.retry_return_speed = float(cfg.get("retry_return_speed", 1.5))
        # The return leg aims BEYOND the approach point and only hands back to
        # pursuit once past the switch distance — otherwise the re-approach
        # starts inside the blind-zone regime, aims straight at the through
        # point, and repeats the corner-cut that caused the miss.
        self.return_extra_m = float(cfg.get("return_extra_m", 2.0))
        # Takeoff (position mode; Phase 6's launch replaces this). The settle
        # is deliberately loose and time-capped: an estimator-flown hover
        # wanders with the local datum's random walk, and fighting it delays
        # the handover to gate-relative pursuit — the regime where the
        # estimate is actually tight. Get up, get out.
        # 1.5 m, not gate height: with the 20° camera up-tilt a drone-height
        # gate already sits near the image bottom, so climbing HIGH on an
        # estimator error border-clips it (too high is as blind as too low) —
        # err slightly low, the approach corrects z gate-relative.
        self.takeoff_height_m = float(cfg.get("takeoff_height_m", 1.5))
        self.takeoff_speed = float(cfg.get("takeoff_speed", 1.5))
        self.takeoff_tol_m = float(cfg.get("takeoff_tol_m", 0.5))
        self.takeoff_timeout_s = float(cfg.get("takeoff_timeout_s", 8.0))
        # Search re-captures its hold point if the estimate jumps this far: a
        # post-blackout correction can move the datum many metres in one tick,
        # and chasing the pre-jump hold point at full tilt is a runaway.
        self.hold_rebase_m = float(cfg.get("hold_rebase_m", 5.0))
        # Yaw policy: face the centre until this close (horizontal), then the
        # gate normal.
        self.yaw_face_gate_m = float(cfg.get("yaw_face_gate_m", 2.5))
        # Approach-from-below (first live runs, sim_findings2 §12): with the
        # camera's 20° up-tilt, a drone level with or above the gate centre
        # bottom-clips the aperture from ~7-8 m out — the measured fix
        # droughts behind both live crashes. The APPROACH aim therefore sits
        # below the gate centre (the up-tilt then works FOR us; blind zone
        # shrinks to ~3 m), clamped to floor_margin_m above local-origin
        # (pad) level for low gates — the real gate 0 centre is ~0.65 m up.
        # The THROUGH aim stays at centre: the climb happens from the switch,
        # finishing ~2 m before the plane at the default gains.
        self.approach_below_m = float(cfg.get("approach_below_m", 0.8))
        self.floor_margin_m = float(cfg.get("floor_margin_m", 0.35))
        # Vertical-priority velocity shaping: without it the straight-line
        # velocity split converges z only at the aim, so the drone spends the
        # whole leg high and blind. vz = vertical_gain * dz (capped), the
        # horizontal components carry the remaining speed budget.
        self.vertical_gain = float(cfg.get("vertical_gain", 1.5))       # [1/s]
        self.vertical_speed_max = float(cfg.get("vertical_speed_max", 1.2))
        # Ribbon-primary transit (no-ops with ribbon=None). Pursue owns the
        # terminal approach: transit engages it inside engage_range_m on a
        # fresh fix, and once engaged pursue keeps the anchor (no range
        # disengage — see the note in _pursue). Transit speed derates on fix
        # age with its own, more tolerant knee — blind transit is the design
        # case, the ribbon keeps heading closed-loop while velocity stays
        # open-loop.
        self.engage_range_m = float(cfg.get("engage_range_m", 18.0))
        self.transit_speed = float(cfg.get("transit_speed", 2.5))
        self.transit_alt_m = float(cfg.get("transit_alt_m", 1.5))
        self.transit_fix_age_slow_s = float(cfg.get("transit_fix_age_slow_s", 2.0))
        # A transit that never sees a gate is bounded: hand to search (which
        # the mission's recover budget times) rather than ride the ribbon
        # forever on a drifting velocity estimate.
        self.transit_gate_timeout_s = float(cfg.get("transit_gate_timeout_s", 20.0))
        self.ribbon_fresh_s = float(cfg.get("ribbon_fresh_s", 0.7))
        # Search exits to transit only on SUSTAINED ribbon validity after a
        # minimum hold — an instant exit re-launches translation before the
        # hold damps velocity, and can oscillate with transit's stale entry.
        self.ribbon_reacquire_s = float(cfg.get("ribbon_reacquire_s", 0.5))
        self.search_min_hold_s = float(cfg.get("search_min_hold_s", 1.0))
        self.ribbon_seed_max_age_s = float(cfg.get("ribbon_seed_max_age_s", 5.0))
        # A "valid" ribbon is NOT evidence the estimator is sane — the ribbon
        # closes heading only, and a search->transit exit on ribbon alone
        # oscillates the pair forever on a blind stack (measured in the first
        # hard-course run: sigma pegged at 15, true velocity unbounded, and
        # the flapping even defeats the mission's continuous-search recover
        # budget). The exit additionally requires sigma below this bound, so
        # a blind planner parks in search and the mission stops the flight.
        self.transit_sigma_max = float(cfg.get("transit_sigma_max", 8.0))

        self.state = TAKEOFF
        self.abort_reason: str | None = None
        self.misses = 0                  # total misses detected (diagnostics)
        self._retries = 0                # consecutive retries on the current gate
        self._origin: Vec3 | None = None
        self._origin_yaw = 0.0
        self._race_index0: int | None = None
        self._race_index: int | None = None
        self._had_anchor = False
        self._crossed_at: float | None = None    # est plane-crossing time (miss timer)
        self._state_since: float = 0.0
        self._hold_pos: Vec3 | None = None       # search/abort hold point
        self._hold_yaw = 0.0
        self._last_vel: Vec3 = (0.0, 0.0, 0.0)   # last commanded velocity (coast)
        self._last_yaw = 0.0
        self._last_setpoint: Setpoint | None = None
        self._last_ribbon: Any | None = None     # last VALID estimate (scan seed)
        self._ribbon_seen_since: float | None = None  # search reacquire dwell
        self._anchorless_since: float | None = None   # transit gate timeout

    # ---- Planner protocol -------------------------------------------------------

    def next_setpoint(self, estimate: StateEstimate,
                      vehicle_state: VehicleState) -> Setpoint:
        now = self._clock()

        if estimate.stale:
            # IMU/link death: the controller zero-rates on stale regardless of
            # the setpoint; repeat the last command so nothing here changes
            # state off a dead estimate.
            return self._last_setpoint or Setpoint(
                position=estimate.position, yaw=estimate.attitude_rpy[2])

        # Sequencing: active_gate_index increments are the only authoritative
        # pass confirmation. An increment clears the miss timer and retry
        # count for the (new) gate.
        idx = vehicle_state.race_status.active_gate_index
        if self._race_index0 is None:
            self._race_index0 = idx
            self._race_index = idx
        elif idx > self._race_index:
            self._race_index = idx
            self._crossed_at = None
            self._retries = 0
            if self.state == MISS_RETURN:
                self._enter(PURSUE, now)

        # Cache the last VALID ribbon estimate for search-scan seeding (it may
        # be consumed several seconds after the ribbon left view).
        rb = self._ribbon.latest() if self._ribbon is not None else None
        if rb is not None and getattr(rb, "valid", False):
            self._last_ribbon = rb

        if self.state == TAKEOFF:
            sp = self._takeoff(estimate, now)
        elif self.state == TRANSIT:
            sp = self._transit(estimate, now)
        elif self.state == PURSUE:
            sp = self._pursue(estimate, now)
        elif self.state == COAST:
            sp = self._coast(estimate, now)
        elif self.state == SEARCH:
            sp = self._search(estimate, now)
        elif self.state == MISS_RETURN:
            sp = self._miss_return(estimate, now)
        else:  # ABORT
            sp = self._hold_setpoint()

        if sp.velocity is not None:
            self._last_vel = sp.velocity
        self._last_yaw = sp.yaw
        self._last_setpoint = sp
        return sp

    @property
    def gates_passed(self) -> int:
        """Confirmed passes since route start (index increments)."""
        if self._race_index is None or self._race_index0 is None:
            return 0
        return self._race_index - self._race_index0

    # ---- states -----------------------------------------------------------------

    def _enter(self, state: str, now: float) -> None:
        self.state = state
        self._state_since = now

    def _takeoff(self, est: StateEstimate, now: float) -> Setpoint:
        if self._origin is None:
            self._origin = est.position
            self._origin_yaw = est.attitude_rpy[2]
            self._state_since = now
        target = (self._origin[0], self._origin[1],
                  self._origin[2] - self.takeoff_height_m)
        settled = (math.dist(est.position, target) < self.takeoff_tol_m
                   and _norm(est.velocity) < 0.6)
        if settled or now - self._state_since > self.takeoff_timeout_s:
            # Transit is only ever entered on a FRESH ribbon (the invariant
            # that keeps the state graph cycle-free within a tick).
            if (self._ribbon is not None and not self._engageable(est)
                    and self._ribbon_fresh(now) is not None):
                self._enter(TRANSIT, now)
                return self._transit(est, now)
            self._enter(PURSUE, now)
            return self._pursue(est, now)
        return Setpoint(position=target, yaw=self._origin_yaw,
                        max_speed=self.takeoff_speed)

    def _transit(self, est: StateEstimate, now: float) -> Setpoint:
        """Ribbon-primary inter-gate guidance: pure pursuit of the look-ahead
        bearing at transit altitude, yaw down-course. Pursue takes over inside
        the engage envelope; a stale ribbon degrades to coast/search."""
        if self._engageable(est):
            self._anchorless_since = None
            self._enter(PURSUE, now)
            return self._pursue(est, now)
        # Blind-stack park applies to transit itself, not only the search
        # exit: a held (stale) anchor keeps the anchorless timer silent, and
        # the first hard-course run rode a "valid" ribbon for 15 s at pegged
        # sigma while the true velocity ran away. Health, not anchor
        # presence, is what bounds blind transit.
        if est.position_sigma_m > self.transit_sigma_max:
            self._anchorless_since = None
            self._enter_search(est, now)
            return self._search(est, now)
        if est.gate_position is None:
            if self._anchorless_since is None:
                self._anchorless_since = now
            elif now - self._anchorless_since > self.transit_gate_timeout_s:
                self._anchorless_since = None
                self._enter_search(est, now)
                return self._search(est, now)
        else:
            self._anchorless_since = None
        rb = self._ribbon_fresh(now)
        if rb is None:
            # Ribbon gone: the through-gate crossing keeps its open-loop coast
            # if we are moving with a recent anchor; otherwise stop and scan.
            if self._had_anchor and _norm(self._last_vel) >= self.min_speed:
                self._enter(COAST, now)
                return self._coast(est, now)
            self._enter_search(est, now)
            return self._search(est, now)

        p = est.position
        aim_z = ((self._origin[2] if self._origin is not None else 0.0)
                 - self.transit_alt_m)
        aim = (p[0] + 5.0 * math.cos(rb.lookahead_azimuth),
               p[1] + 5.0 * math.sin(rb.lookahead_azimuth),
               aim_z)
        speed = self._health_speed(est, self.transit_speed,
                                   fix_age_slow_s=self.transit_fix_age_slow_s)
        vel = self._vel_towards_zfirst(p, aim, speed)
        return Setpoint(position=aim, yaw=rb.tangent_azimuth,
                        max_speed=speed, velocity=vel)

    def _pursue(self, est: StateEstimate, now: float) -> Setpoint:
        if est.gate_position is None or est.gate_normal is None:
            # Anchor gap: through-gate handover or lost acquisition. COAST
            # first, always — the proven open-loop crossing. Handing straight
            # to transit on a single fresh ribbon reading measurably rode a
            # degenerate post-crossing tangent away from the course (§13.5);
            # coast promotes to transit only after SUSTAINED ribbon validity.
            if self._had_anchor:
                self._enter(COAST, now)
                self._ribbon_seen_since = None
                return self._coast(est, now)
            self._enter_search(est, now)
            return self._search(est, now)
        self._had_anchor = True

        g, n, p = est.gate_position, est.gate_normal, est.position
        d = sum((pi - gi) * ni for pi, gi, ni in zip(p, g, n, strict=True))
        # NOTE deliberately no range-based hand-BACK to transit: a fresh
        # anchor is a direct measurement of the gate and always beats the
        # ribbon. A disengage-by-range rule measurably compounded a transit
        # corner-cut (est drift grew the range mid-approach, pursue abandoned
        # the good anchor, the cut worsened). Engagement gating lives only on
        # the transit->pursue side (`engage_range_m`).

        # Blind pursuit is abandoned only OUTSIDE the switch distance. Inside
        # it the fix gap IS the through-gate blind zone (the camera up-tilt
        # loses the gate ~4.5 m out — at low speed the gap outlives any
        # timeout), and a search-hold mid-crossing parks the drone against the
        # frame: measured gate clip -> tumble -> 6 kg*m/s strike on the slow
        # scale run. The miss logic below covers the overshoot case.
        if (est.fix_age_s is not None and est.fix_age_s > self.fix_timeout_s
                and d < -self.switch_distance_m):
            self._enter_search(est, now)
            return self._search(est, now)

        # Miss detection: the estimate says the plane is behind us but the
        # index has not incremented within the grace window. The race status
        # is only ~4 Hz — the grace also absorbs estimator error at the plane.
        if d >= 0.0:
            if self._crossed_at is None:
                self._crossed_at = now
            elif now - self._crossed_at > self.miss_grace_s:
                self.misses += 1
                self._retries += 1
                self._crossed_at = None
                if self._retries > self.miss_retries:
                    self._enter_abort(est, "miss_retries_exhausted")
                    return self._hold_setpoint()
                self._enter(MISS_RETURN, now)
                return self._miss_return(est, now)
        else:
            self._crossed_at = None

        scale = self.retry_speed_factor ** self._retries
        if d < -self.switch_distance_m:
            aim = tuple(gi - self.approach_offset_m * ni
                        for gi, ni in zip(g, n, strict=True))
            # Approach BELOW the gate line (constructor comment): larger NED z
            # is lower; never below floor_margin_m above pad level.
            aim = (aim[0], aim[1],
                   min(aim[2] + self.approach_below_m, -self.floor_margin_m))
            speed = self._health_speed(est, max(self.min_speed,
                                               self.cruise_speed * scale))
        else:
            # Blind zone: constant speed, no health throttling (docstring).
            aim = tuple(gi + self.through_offset_m * ni
                        for gi, ni in zip(g, n, strict=True))
            speed = max(self.min_speed, self.crossing_speed * scale)

        vel = self._vel_towards_zfirst(p, aim, speed)
        return Setpoint(position=aim, yaw=self._pursue_yaw(p, g, n),
                        max_speed=speed, velocity=vel)

    def _coast(self, est: StateEstimate, now: float) -> Setpoint:
        if est.gate_position is not None:
            if (self._ribbon is not None and not self._engageable(est)
                    and self._ribbon_fresh(now) is not None):
                self._enter(TRANSIT, now)
                return self._transit(est, now)
            self._enter(PURSUE, now)
            return self._pursue(est, now)
        if (self._ribbon is not None and self._ribbon_fresh(now) is not None
                and est.position_sigma_m <= self.transit_sigma_max):
            # The ribbon reappeared (post-crossing it re-enters the FOV a few
            # metres out). Require SUSTAINED validity before riding it — a
            # single reading at the crossing can be a degenerate fit of the
            # bend/adjacent leg (measured: 4 s of transit away from the
            # course, §13.5). Until then keep the proven open-loop coast.
            if self._ribbon_seen_since is None:
                self._ribbon_seen_since = now
            elif now - self._ribbon_seen_since >= self.ribbon_reacquire_s:
                self._enter(TRANSIT, now)
                return self._transit(est, now)
        else:
            self._ribbon_seen_since = None
        if now - self._state_since > self.coast_timeout_s:
            self._enter_search(est, now)
            return self._search(est, now)
        # Continue the last commanded velocity — through the gate this IS the
        # sanctioned constant-speed open-loop crossing; yaw held down-track so
        # the camera keeps feeding the estimator's next-gate clusters.
        speed = _norm(self._last_vel)
        if speed < self.min_speed:
            self._enter_search(est, now)
            return self._search(est, now)
        return Setpoint(position=est.position, yaw=self._last_yaw,
                        max_speed=speed, velocity=self._last_vel)

    def _enter_search(self, est: StateEstimate, now: float) -> None:
        self._enter(SEARCH, now)
        self._hold_pos = est.position
        self._hold_yaw = est.attitude_rpy[2]
        self._ribbon_seen_since = None
        # Seed the scan from the last ribbon tangent: the course direction is
        # a measured prior, a blind 360° at 0.5 rad/s costs a 12.6 s
        # revolution (the attempt-4 stall spent 17 s scanning).
        if (self._last_ribbon is not None
                and now - self._last_ribbon.t_mono < self.ribbon_seed_max_age_s):
            self._hold_yaw = self._last_ribbon.tangent_azimuth

    def _search(self, est: StateEstimate, now: float) -> Setpoint:
        if (est.gate_position is not None and est.fix_age_s is not None
                and est.fix_age_s < self.fix_reacquire_s):
            # The transit choice needs the sigma bound too: right after a
            # blackout the FIRST fresh fix arrives while sigma is still wide,
            # and transit's blind-stack park would bounce straight back here
            # (measured: same-tick search<->transit recursion). Pursue is the
            # terminal fallback at any sigma.
            if (self._ribbon is not None and not self._engageable(est)
                    and self._ribbon_fresh(now) is not None
                    and est.position_sigma_m <= self.transit_sigma_max):
                self._enter(TRANSIT, now)
                return self._transit(est, now)
            self._enter(PURSUE, now)
            return self._pursue(est, now)
        # Sustained ribbon can end a search (dwell first — velocity must damp
        # toward the hover before a new translation leg launches) but ONLY
        # while the estimator is still sane (constructor comment): a blind
        # stack must park here for the mission's recover budget.
        if (self._ribbon is not None and self._ribbon_fresh(now) is not None
                and est.position_sigma_m <= self.transit_sigma_max):
            if self._ribbon_seen_since is None:
                self._ribbon_seen_since = now
            elif (now - self._ribbon_seen_since >= self.ribbon_reacquire_s
                    and now - self._state_since >= self.search_min_hold_s):
                self._enter(TRANSIT, now)
                return self._transit(est, now)
        else:
            self._ribbon_seen_since = None
        yaw = self._hold_yaw
        dt = now - self._state_since - self.scan_delay_s
        if dt > 0.0:
            yaw = _wrap_pi(self._hold_yaw + self.scan_rate * dt)
        assert self._hold_pos is not None
        if math.dist(est.position, self._hold_pos) > self.hold_rebase_m:
            self._hold_pos = est.position
        return Setpoint(position=self._hold_pos, yaw=yaw, max_speed=self.min_speed)

    def _miss_return(self, est: StateEstimate, now: float) -> Setpoint:
        if est.gate_position is None or est.gate_normal is None:
            # Lost the anchor while returning: hold and scan for it.
            self._enter_search(est, now)
            return self._search(est, now)
        if est.fix_age_s is not None and est.fix_age_s > self.fix_timeout_s:
            # Never launch a blind translation leg: without vision the
            # estimator's velocity is unobservable and the sim never damps
            # true velocity — hold, re-acquire, then return.
            self._enter_search(est, now)
            return self._search(est, now)
        g, n, p = est.gate_position, est.gate_normal, est.position
        d = sum((pi - gi) * ni for pi, gi, ni in zip(p, g, n, strict=True))
        if d < -self.switch_distance_m:
            # Back past the switch distance: re-approach in the approach-aim
            # regime (slower — the retry scale in _pursue is keyed on
            # _retries), never straight at the through point.
            self._enter(PURSUE, now)
            return self._pursue(est, now)
        aim = tuple(gi - (self.approach_offset_m + self.return_extra_m) * ni
                    for gi, ni in zip(g, n, strict=True))
        # Position mode at reduced speed: braking + turning back is exactly
        # the hover/recovery case the outer loop is kept for. Yaw faces the
        # gate centre to re-acquire it visually.
        yaw = math.atan2(g[1] - p[1], g[0] - p[0])
        return Setpoint(position=aim, yaw=yaw, max_speed=self.retry_return_speed)

    def _enter_abort(self, est: StateEstimate, reason: str) -> None:
        self.state = ABORT
        self.abort_reason = reason
        self._hold_pos = est.position
        self._hold_yaw = est.attitude_rpy[2]

    def _hold_setpoint(self) -> Setpoint:
        assert self._hold_pos is not None
        return Setpoint(position=self._hold_pos, yaw=self._hold_yaw,
                        max_speed=self.min_speed)

    # ---- guidance helpers -------------------------------------------------------

    def _ribbon_fresh(self, now: float) -> Any | None:
        """The latest ribbon estimate iff valid and fresh, else None."""
        if self._ribbon is None:
            return None
        rb = self._ribbon.latest()
        if rb is None or not getattr(rb, "valid", False):
            return None
        if now - rb.t_mono > self.ribbon_fresh_s:
            return None
        return rb

    def _engageable(self, est: StateEstimate) -> bool:
        """A terminal approach is on: fresh fix on an anchor inside the engage
        range. (With ribbon=None the range is treated as infinite — legacy.)"""
        if est.gate_position is None or est.gate_normal is None:
            return False
        if est.fix_age_s is None or est.fix_age_s >= self.fix_reacquire_s:
            return False
        if self._ribbon is None:
            return True
        return math.dist(est.position, est.gate_position) <= self.engage_range_m

    def _health_speed(self, est: StateEstimate, base: float, *,
                      fix_age_slow_s: float | None = None) -> float:
        """Scale a speed down on vision health. fix_age None = never fixed."""
        knee = self.fix_age_slow_s if fix_age_slow_s is None else fix_age_slow_s
        health = 1.0
        if est.fix_age_s is None:
            health = 0.0
        elif est.fix_age_s > knee:
            health = min(health, knee / est.fix_age_s)
        if est.position_sigma_m > self.sigma_slow_m:
            health = min(health, self.sigma_slow_m / est.position_sigma_m)
        return max(self.min_speed, base * health)

    @staticmethod
    def _vel_towards(p: Vec3, aim: tuple[float, ...], speed: float) -> Vec3:
        dx = (aim[0] - p[0], aim[1] - p[1], aim[2] - p[2])
        dist = _norm(dx)
        if dist < 1e-6:
            return (0.0, 0.0, 0.0)
        return (dx[0] * speed / dist, dx[1] * speed / dist, dx[2] * speed / dist)

    def _vel_towards_zfirst(self, p: Vec3, aim: tuple[float, ...],
                            speed: float) -> Vec3:
        """Velocity toward ``aim`` with vertical error converged FIRST: a
        proportional (capped) vz, horizontal filling the remaining speed
        budget. The straight-line split reaches the aim's altitude only AT
        the aim — which kept the live drone high and camera-blind for the
        whole leg (sim_findings2 §12)."""
        dz = aim[2] - p[2]
        vz_cap = min(self.vertical_speed_max, speed)
        vz = max(-vz_cap, min(vz_cap, self.vertical_gain * dz))
        dh = (aim[0] - p[0], aim[1] - p[1])
        dist_h = math.hypot(dh[0], dh[1])
        h_budget = math.sqrt(max(speed * speed - vz * vz, 0.0))
        if dist_h < 1e-6:
            return (0.0, 0.0, vz)
        return (dh[0] * h_budget / dist_h, dh[1] * h_budget / dist_h, vz)

    def _pursue_yaw(self, p: Vec3, g: Vec3, n: Vec3) -> float:
        dx, dy = g[0] - p[0], g[1] - p[1]
        if math.hypot(dx, dy) > self.yaw_face_gate_m:
            return math.atan2(dy, dx)
        return math.atan2(n[1], n[0])
