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
  advancement bound. From d >= -switch_distance the aim becomes the THROUGH
  point ``centre + through_offset * normal`` — but only once ALIGNED
  (§13.23, the MAVLab AIRR crossing doctrine): the commit additionally
  requires horizontal cross-track offset AND cross-track velocity under
  bounds, else the aim stays on the approach point at a reduced alignment
  speed until the drone is actually on the gate axis (with a patience cap so
  a noisy alignment can never park the run). Distance-only switching was the
  measured killer of attempts 61–66 (sim_findings2 §13.21–§13.22): the
  drone flipped to the through aim from 3–5 m off-axis and crossed the
  plane ~2.4 m off-centre — outside the aperture — or clipped furniture.
  Once committed the latch holds for the whole crossing (blind commit —
  never un-commit, never brake, inside the blind zone). switch_distance
  sits BEYOND the approach point's own distance on purpose: switching
  exactly at the approach point parks the drone on the boundary (measured
  deadlock).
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
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable

from aigp.estimation import StateEstimate
from aigp.planning import Setpoint
from aigp.state.vehicle_state import VehicleState

Vec3 = tuple[float, float, float]

# States (exposed via .state for tests/telemetry).
TAKEOFF = "takeoff"
PURSUE = "pursue"
COAST = "coast"
SEARCH = "search"
MISS_RETURN = "miss_return"
ABORT = "abort"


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
                 clock: Callable[[], float] = time.monotonic) -> None:
        cfg = dict(config or {})
        self._clock = clock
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
        # Wrong-gate miss refund (sim_findings2 §13.17): when the estimator
        # swaps the anchor to a DIFFERENT gate after a miss (its wrong-gate
        # blacklist or a displacement — the anchor position jumps), the miss
        # was the anchor's fault, not the flying's: the retry is refunded so
        # the new leg flies at full speed with its budget intact. Attempt
        # 32's endgame burned 105 s touring wrong gates at 0.8 m/s because
        # every wrong-gate miss decayed the speed like an alignment miss.
        self.wrong_gate_jump_m = float(cfg.get("wrong_gate_jump_m", 5.0))
        # Course-memory via offsets (§13.18, self-measured fair play): a
        # signed cross-track offset (+ = left of track) applied to the
        # APPROACH aim of legs where past runs recorded mid-leg strikes —
        # e.g. the parked jet on the g3→4 leg, hit by 7 of 17 runs. The
        # offset tapers to ZERO by the switch distance, so crossing geometry
        # is untouched; magnitude comes from the hints file.
        self._via: dict[int, float] = {}
        for key, off in (cfg.get("course_hints_via") or {}).items():
            self._via[int(key)] = float(off)
        self.via_taper_m = float(cfg.get("via_taper_m", 4.0))
        # Per-leg lineup geometry (§13.20): one fixed switch distance cannot
        # fit both 16 m and 8 m legs — at the §13.19 6.5 m switch the 8.2 m
        # g2 leg entered crossing mode 1.7 m after the previous gate,
        # mid-turn, and slid past the aperture (runs 51-60). Where course
        # memory knows the leg, the switch shrinks to leg_frac × leg length
        # (floored — shorter than ~3.5 m leaves no lineup at all) and the
        # approach offset tracks just inside it; the config values remain
        # the long-leg (and hint-less) geometry.
        self._hint_leg_len: dict[int, float] = {}
        for key, leg in (cfg.get("course_hints_legs") or {}).items():
            self._hint_leg_len[int(key)] = math.hypot(float(leg[0]), float(leg[1]))
        # Per-leg speed caps from course memory (§13.23, hand-seeded in the
        # hints file): cap the pursuit of gate k AND the crossing of gate
        # k-1 (arriving fast and braking is the ceiling-stare, so the cap
        # must apply before the leg starts). Seeded for the g3→4 leg, where
        # 4 m/s measurably never even DETECTS the real gate.
        self._leg_speed: dict[int, float] = {}
        for key, spd in (cfg.get("course_hints_speed") or {}).items():
            self._leg_speed[int(key)] = float(spd)
        self.switch_leg_frac = float(cfg.get("switch_leg_frac", 0.45))
        self.switch_min_m = float(cfg.get("switch_min_m", 3.5))
        # Alignment-gated commit (§13.23, from the 61–66 forensics + the
        # MAVLab AIRR doctrine): inside the switch distance the through-aim
        # only engages once the drone is ON the gate axis — horizontal
        # cross-track offset ≤ align_lateral_m (the live pass volume is the
        # 1.5 m inner aperture: ±0.75 m, corroborated by the elodin practice
        # sim) and cross-track speed ≤ align_vlat_max. Until then the aim
        # stays on the approach point (it sits on the axis) at
        # align_speed_factor × cruise — the literature's "alignment speed".
        # align_zone_m widens that slow-down to start before the switch so
        # braking finishes before the blind zone, and align_patience_s is
        # the anti-park bound: past it, commit regardless (an imperfect
        # crossing attempt beats hovering out the race clock).
        self.align_lateral_m = float(cfg.get("align_lateral_m", 0.8))
        self.align_vlat_max = float(cfg.get("align_vlat_max", 1.2))
        self.align_zone_m = float(cfg.get("align_zone_m", 3.0))
        self.align_speed_factor = float(cfg.get("align_speed_factor", 0.7))
        self.align_patience_s = float(cfg.get("align_patience_s", 4.0))
        # Never exit a gate faster than the next leg absorbs without braking
        # (§13.23, frame-measured on attempt 67): a post-crossing brake
        # pitches the nose up ~20°, which plus the camera's 20° up-tilt
        # points the lens at the CEILING — the recurring "blind g2 approach"
        # (runs 64/67) was self-inflicted by carrying crossing speed into a
        # short leg. Where course memory knows the NEXT leg and it is shorter
        # than short_leg_m, the crossing commits at the alignment speed
        # instead — braking happens at zero cost because it never happens.
        self.short_leg_m = float(cfg.get("short_leg_m", 10.0))
        # Pre-commit aim = a point ON the gate axis align_carrot_m ahead of
        # the drone's own axis station (clamped between the approach point
        # and 1.5 m short of the plane) — a sliding carrot, not a fixed
        # point. Attempts 70/71 measured why: a static approach point
        # decelerates the drone to near-hover, near-hover |f| corrupts the
        # Mahony attitude (the §13.2 mechanism), and the patience-forced
        # commit then dead-reckons the blind zone on exactly that corrupted
        # state — both runs grazed the frame with the estimate reading
        # dead-centre. Alignment must happen IN MOTION (the MAVLab shape:
        # their approach target slides toward the gate at fixed standoff).
        self.align_carrot_m = float(cfg.get("align_carrot_m", 3.0))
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
        self._miss_anchor: Vec3 | None = None    # anchor at the last miss (§13.17)
        self._state_since: float = 0.0
        self._hold_pos: Vec3 | None = None       # search/abort hold point
        self._hold_yaw = 0.0
        self._last_vel: Vec3 = (0.0, 0.0, 0.0)   # last commanded velocity (coast)
        self._last_yaw = 0.0
        self._last_setpoint: Setpoint | None = None
        self._commit_idx: int | None = None      # §13.23 blind-commit latch
        self._align_since: float | None = None   # first tick inside the switch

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
            self._miss_anchor = None
            if self.state == MISS_RETURN:
                self._enter(PURSUE, now)

        # Wrong-gate miss refund (§13.17): the estimator replaced the missed
        # anchor with a different gate — full speed on the new leg.
        if (self._miss_anchor is not None and estimate.gate_position is not None
                and math.dist(estimate.gate_position, self._miss_anchor)
                > self.wrong_gate_jump_m):
            self._retries = max(0, self._retries - 1)
            self._miss_anchor = None
            if self.state == MISS_RETURN:
                self._enter(PURSUE, now)

        if self.state == TAKEOFF:
            sp = self._takeoff(estimate, now)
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
        # Any state transition invalidates the commit cycle: a miss return,
        # a search, a coast re-entry — each restarts alignment from scratch.
        self._commit_idx = None
        self._align_since = None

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
            self._enter(PURSUE, now)
            return self._pursue(est, now)
        return Setpoint(position=target, yaw=self._origin_yaw,
                        max_speed=self.takeoff_speed)

    def _geom(self, gate_index: int | None) -> tuple[float, float]:
        """(approach_offset, switch_distance) for this gate — per-leg from
        course memory when the leg is known (constructor comment), the
        config values otherwise."""
        approach, switch = self.approach_offset_m, self.switch_distance_m
        if gate_index is not None:
            leg = self._hint_leg_len.get(gate_index)
            if leg:
                switch = min(switch, max(self.switch_leg_frac * leg, self.switch_min_m))
                approach = min(approach, switch - 0.5)
        return approach, switch

    def _pursue(self, est: StateEstimate, now: float) -> Setpoint:
        if est.gate_position is None or est.gate_normal is None:
            # Anchor gap: through-gate handover or lost acquisition.
            if self._had_anchor:
                self._enter(COAST, now)
                return self._coast(est, now)
            self._enter_search(est, now)
            return self._search(est, now)
        self._had_anchor = True

        g, n, p = est.gate_position, est.gate_normal, est.position
        d = sum((pi - gi) * ni for pi, gi, ni in zip(p, g, n, strict=True))
        approach_off, switch_dist = self._geom(est.gate_index)

        # Blind pursuit is abandoned only OUTSIDE the switch distance. Inside
        # it the fix gap IS the through-gate blind zone (the camera up-tilt
        # loses the gate ~4.5 m out — at low speed the gap outlives any
        # timeout), and a search-hold mid-crossing parks the drone against the
        # frame: measured gate clip -> tumble -> 6 kg*m/s strike
        # (sim_findings2 §13). The miss logic below covers the overshoot case.
        if (est.fix_age_s is not None and est.fix_age_s > self.fix_timeout_s
                and d < -switch_dist):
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
                self._miss_anchor = est.gate_position
                if self._retries > self.miss_retries:
                    self._enter_abort(est, "miss_retries_exhausted")
                    return self._hold_setpoint()
                self._enter(MISS_RETURN, now)
                return self._miss_return(est, now)
        else:
            self._crossed_at = None

        # §13.23 alignment-gated blind commit (module docstring): inside the
        # switch distance the through-aim engages only once the drone is ON
        # the gate axis (or patience expires); the latch then holds for the
        # whole crossing. est.gate_index is the latch key so an estimator
        # handover mid-crossing restarts alignment for the new gate.
        key = -1 if est.gate_index is None else est.gate_index
        committed = self._commit_idx == key
        in_zone = -d < switch_dist + self.align_zone_m
        if not committed and in_zone:
            # The patience clock runs over the whole align ZONE, not just
            # inside the switch — attempt 70 oscillated across the switch
            # boundary for 7 s because each excursion reset the timer, and
            # the near-hover wrestling pumped the very estimator error the
            # commit then flew on.
            if self._align_since is None:
                self._align_since = now
            patience = now - self._align_since > self.align_patience_s
            if d >= -switch_dist or patience:
                nh = math.hypot(n[0], n[1])
                if nh > 1e-6:
                    ex, ey = p[0] - g[0], p[1] - g[1]
                    along = (ex * n[0] + ey * n[1]) / nh
                    lat = math.sqrt(max(0.0, ex * ex + ey * ey - along * along))
                    v = est.velocity
                    v_along = (v[0] * n[0] + v[1] * n[1]) / nh
                    vlat = math.sqrt(max(0.0, v[0] ** 2 + v[1] ** 2 - v_along ** 2))
                else:
                    lat = vlat = 0.0  # degenerate normal: never block
                if patience or (d >= -switch_dist
                                and lat <= self.align_lateral_m
                                and vlat <= self.align_vlat_max):
                    self._commit_idx = key
                    committed = True
        elif not in_zone:
            self._align_since = None

        scale = self.retry_speed_factor ** self._retries
        if committed:
            # Blind zone: constant speed, no health throttling (docstring).
            # crossing_speed >= the alignment speed, so the commit only ever
            # ACCELERATES — braking blind both lengthens the window and
            # pitches the up-tilted camera off the gate.
            aim = tuple(gi + self.through_offset_m * ni
                        for gi, ni in zip(g, n, strict=True))
            cross = self.crossing_speed
            if est.gate_index is not None:
                next_leg = self._hint_leg_len.get(est.gate_index + 1)
                if next_leg is not None and next_leg < self.short_leg_m:
                    # Short next leg (constructor comment): commit at the
                    # alignment speed so the leg starts brake-free.
                    cross = min(cross, self.align_speed_factor * self.cruise_speed)
                # Per-leg caps: this leg's own cap, and the NEXT leg's cap
                # (never exit a gate faster than the next leg allows).
                cross = min(cross,
                            self._leg_speed.get(est.gate_index, cross),
                            self._leg_speed.get(est.gate_index + 1, cross))
            if self.gates_passed == 0:
                # Gate 0 always crosses at alignment speed: the launch
                # estimate is the campaign's measured worst (§13.5 pad
                # slide; attempts 68/70 frame-grazed/missed while their
                # estimate read dead-centre) and its long following leg
                # needs no exit speed. ~0.3 s cost, buys back the ±0.75 m
                # aperture margin where the estimator is least trustworthy.
                cross = min(cross, self.align_speed_factor * self.cruise_speed)
            speed = max(self.min_speed, cross * scale)
        else:
            # Sliding carrot (constructor comment): the axis point
            # align_carrot_m ahead of the drone's own station, never nearer
            # than 1.5 m to the plane, never farther back than the approach
            # point. Far out this IS the approach point; close in it keeps
            # the drone moving while it converges onto the axis.
            aim_d = max(-approach_off, min(-1.5, d + self.align_carrot_m))
            aim = tuple(gi + aim_d * ni for gi, ni in zip(g, n, strict=True))
            # Approach BELOW the gate line (constructor comment): larger NED z
            # is lower; never below floor_margin_m above pad level.
            aim = (aim[0], aim[1],
                   min(aim[2] + self.approach_below_m, -self.floor_margin_m))
            via = self._via.get(est.gate_index) if est.gate_index is not None else None
            if via:
                # Mid-leg avoidance (constructor comment): full offset far
                # out, tapering to zero at the switch distance (clamped —
                # the unaligned-inside-switch regime reaches here too).
                w = max(0.0, min(1.0, (-d - switch_dist) / self.via_taper_m))
                aim = (aim[0] - via * n[1] * w, aim[1] + via * n[0] * w, aim[2])
            base = self.cruise_speed * scale
            if est.gate_index is not None:
                base = min(base, self._leg_speed.get(est.gate_index, base))
            if -d < switch_dist + self.align_zone_m:
                # Alignment phase: slow before the blind zone, not in it.
                base = min(base, self.align_speed_factor * self.cruise_speed)
            speed = self._health_speed(est, max(self.min_speed, base))

        vel = self._vel_towards_zfirst(p, aim, speed)
        return Setpoint(position=aim, yaw=self._pursue_yaw(p, g, n),
                        max_speed=speed, velocity=vel)

    def _coast(self, est: StateEstimate, now: float) -> Setpoint:
        if est.gate_position is not None:
            self._enter(PURSUE, now)
            return self._pursue(est, now)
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

    def _search(self, est: StateEstimate, now: float) -> Setpoint:
        if (est.gate_position is not None and est.fix_age_s is not None
                and est.fix_age_s < self.fix_reacquire_s):
            self._enter(PURSUE, now)
            return self._pursue(est, now)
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
        approach_off, switch_dist = self._geom(est.gate_index)
        if d < -switch_dist:
            # Back past the switch distance: re-approach in the approach-aim
            # regime (slower — the retry scale in _pursue is keyed on
            # _retries), never straight at the through point.
            self._enter(PURSUE, now)
            return self._pursue(est, now)
        aim = tuple(gi - (approach_off + self.return_extra_m) * ni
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

    def _health_speed(self, est: StateEstimate, base: float) -> float:
        """Scale a speed down on vision health. fix_age None = never fixed."""
        health = 1.0
        if est.fix_age_s is None:
            health = 0.0
        elif est.fix_age_s > self.fix_age_slow_s:
            health = min(health, self.fix_age_slow_s / est.fix_age_s)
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
