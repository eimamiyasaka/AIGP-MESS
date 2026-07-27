from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, Protocol

from aigp.estimation import StateEstimate
from aigp.planning import Setpoint
from aigp.state.vehicle_state import GateInfo, VehicleState

if TYPE_CHECKING:
    from aigp.settings import MissionConfig

log = logging.getLogger(__name__)


@dataclass(frozen=True)
class MissionStatus:
    is_active: bool
    active_gate_index: int
    target_gate: GateInfo | None
    elapsed_s: float


class Mission(Protocol):
    def tick(self, estimate: StateEstimate, vehicle_state: VehicleState) -> bool:
        """Return True to keep running, False to stop."""
        ...

    def status(self) -> MissionStatus: ...


class RaceMission:
    """Runs until the race finishes or max_seconds elapses."""

    def __init__(self, max_seconds: float) -> None:
        self._max_seconds = float(max_seconds)
        self._t0: float | None = None
        self._last_status = MissionStatus(
            is_active=False, active_gate_index=0, target_gate=None, elapsed_s=0.0
        )

    def tick(self, estimate: StateEstimate, vehicle_state: VehicleState) -> bool:
        if self._t0 is None:
            self._t0 = time.monotonic()

        rs = vehicle_state.race_status
        gates = vehicle_state.track_gates
        idx = rs.active_gate_index
        target = gates[idx] if gates and idx < len(gates) else None
        elapsed = time.monotonic() - self._t0

        self._last_status = MissionStatus(
            is_active=rs.is_active,
            active_gate_index=idx,
            target_gate=target,
            elapsed_s=elapsed,
        )

        if rs.is_finished:
            return False
        return elapsed < self._max_seconds

    def status(self) -> MissionStatus:
        return self._last_status


# ---- VQ1 race lifecycle (plan v3, Phase 5) --------------------------------------

# Takeoff/recovery tolerances. Deliberately NOT config: they mirror the settle
# criteria the Phase 3/4 closed-loop gates were validated with.
_TAKEOFF_TOL_M = 0.3
_TAKEOFF_MAX_SPEED = 0.3
_RECOVER_GYRO_RAD_S = 1.0
_RECOVER_MAX_SPEED = 1.0
_RECOVER_DWELL_S = 0.5
_MAX_THREAT2_EVENTS = 20


class VQ1Mission:
    """The RaceMission upgrade for the VQ1 run — a phase machine driving the whole
    lifecycle around the Phase 2–4 subsystems (docs/plan.md Phase 5):

      bringup   wait for pose telemetry + race status + track data; the planner
                (which sees every snapshot via the pipeline) builds and validates
                the route — its abort is surfaced as a terminal stop.
      hold      START DISCIPLINE: command NOTHING until
                ``sim_boot_time_ms >= race_start_boot_time_ms + start_margin_ms``
                — moving early is a false-start DSQ. The condition is evaluated
                on received race status only, never extrapolated: sim_boot lags
                reality (~4 Hz status), so a release can only ever be late.
      takeoff   climb ``takeoff_height_m`` straight above the pad, levelling the
                17.8° spawn tilt, settle briefly, then hand to the planner.
      race      planner + controller fly the gates; every ``active_gate_index``
                increment is recorded with its sim/race timestamps.
      recover   persistent high gyro (tumble, e.g. after a threat-2 hit) →
                hover in place until calm, then let the planner re-approach.
      finish    ``race_status.is_finished`` → hover ``finish_hold_s``, then stop
                with ``stop_reason="race_finished"``.

    Terminal stop reasons: ``race_finished``, ``time_cap`` (``vq_time_cap_s``
    from race start, on the sim clock), ``link_loss`` (estimate stale beyond
    ``link_loss_s``), ``dsq_suspected`` (planner abort: bad map or retries
    exhausted with a frozen index), ``bringup_timeout``. Threat-1 collisions are
    ignored (ground-scrape spam); threat-2+ are logged into the summary and
    flight continues unless tumbling.

    Pipeline integration is via the optional mission hooks (all duck-typed, so
    the no-op default path is untouched): ``suppress_arm``,
    ``override_setpoint`` (returns None while nothing may be commanded),
    ``on_collision``, ``stop_reason`` and ``summary_fields``.
    """

    suppress_arm = True  # the VQ auto-arms; send nothing we don't have to

    def __init__(self, cfg: MissionConfig, *, planner, controller,
                 gates_total: int = 6) -> None:
        self._cfg = cfg
        self._planner = planner        # needs .abort_reason / .route / .phase
        self._controller = controller  # needs .reset()
        self._gates_total = int(gates_total)

        self._phase = "bringup"
        self._stop_reason: str | None = None
        self._stop_detail: str | None = None
        self._t0: float | None = None
        self._base_index: int | None = None
        self._last_index: int | None = None
        self._gate_passes: list[dict] = []
        self._finished_seen = False
        self._stale_since: float | None = None
        self._tumble_since: float | None = None
        self._settled_since: float | None = None
        self._recover_ok_since: float | None = None
        self._takeoff_t0: float | None = None
        self._finish_t0: float | None = None
        self._takeoff_sp: Setpoint | None = None
        self._recover_sp: Setpoint | None = None
        self._finish_sp: Setpoint | None = None
        # Collision tallies (appended from the bridge rx thread; reads are racy
        # but only ever monotonic counters — fine for a summary).
        self._threat1_count = 0
        self._threat2_events: list[dict] = []
        self._last_status = MissionStatus(
            is_active=False, active_gate_index=0, target_gate=None, elapsed_s=0.0
        )

    # ---- pipeline hooks ---------------------------------------------------

    @property
    def phase(self) -> str:
        return self._phase

    @property
    def stop_reason(self) -> str | None:
        return self._stop_reason

    def on_collision(self, collision_id: int, threat_level: int,
                     impulse: float) -> None:
        """Bridge rx-thread callback. Threat-1 = harmless scrape spam (count
        only); anything above is logged for the summary — never terminal by
        itself (a measured threat-2 hit at 34 kg·m/s was survivable)."""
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
        if self._phase in ("bringup", "hold", "stopped"):
            return None
        if self._phase == "takeoff":
            return self._takeoff_sp
        if self._phase == "recover":
            return self._recover_sp
        if self._phase == "finish":
            return self._finish_sp
        return planner_setpoint  # race

    def summary_fields(self) -> dict:
        gates_passed = 0
        if self._base_index is not None and self._last_index is not None:
            gates_passed = self._last_index - self._base_index
        return {
            "gates_total": self._gates_total,
            "gates_passed": gates_passed,
            "gate_passes": list(self._gate_passes),
            "finished": self._finished_seen,
            "mission": {
                "phase": self._phase,
                "stop_reason": self._stop_reason,
                "stop_detail": self._stop_detail,
                "planner_phase": self._planner.phase,
                "planner_abort_reason": self._planner.abort_reason,
                "collisions_threat1": self._threat1_count,
                "collisions_threat2plus": list(self._threat2_events),
            },
        }

    def status(self) -> MissionStatus:
        return self._last_status

    # ---- the phase machine ------------------------------------------------

    def tick(self, estimate: StateEstimate, vehicle_state: VehicleState) -> bool:
        now = time.monotonic()
        if self._t0 is None:
            self._t0 = now
        rs = vehicle_state.race_status
        if self._base_index is None and (rs.sim_boot_time_ms > 0
                                         or rs.race_start_boot_time_ms >= 0):
            # First REAL race status (the default snapshot is all-zero). The
            # measured index never rewinds (it survives resets), so passes are
            # counted relative to the first index this run observed.
            self._base_index = self._last_index = rs.active_gate_index
        self._record_gate_passes(rs, now)
        self._finished_seen = self._finished_seen or rs.is_finished

        gates = vehicle_state.track_gates
        idx = rs.active_gate_index
        self._last_status = MissionStatus(
            is_active=rs.is_active,
            active_gate_index=idx,
            target_gate=gates[idx] if gates and idx < len(gates) else None,
            elapsed_s=now - self._t0,
        )

        if self._phase == "stopped":
            return False

        # Finish always wins over the other terminal conditions — but only once
        # we have actually FLOWN. An is_finished seen while still on the pad is
        # a stale status from a previous race (e.g. the moment before our reset
        # lands): reporting "race_finished" for it would be a lie, and taking
        # off into it would command motion in a dead session. Bring-up and hold
        # therefore treat it as "not ready yet" (see _tick_bringup/_tick_hold)
        # and let the reset clear it, or bringup_timeout catch a session that
        # really is over.
        if rs.is_finished and self._phase not in ("bringup", "hold"):
            if self._phase != "finish":
                self._enter_finish(estimate, now)
        if self._phase == "finish":
            if now - self._finish_t0 >= self._cfg.finish_hold_s:
                return self._stop("race_finished")
            return True

        # Terminal ladder (each a distinct stop_reason).
        if self._planner.abort_reason is not None:
            return self._stop("dsq_suspected",
                              detail=f"planner abort: {self._planner.abort_reason}")
        if (rs.race_start_boot_time_ms >= 0
                and rs.sim_boot_time_ms - rs.race_start_boot_time_ms
                >= self._cfg.vq_time_cap_s * 1000.0):
            return self._stop("time_cap")
        if estimate.stale:
            self._stale_since = self._stale_since or now
            if (self._phase != "bringup"
                    and now - self._stale_since >= self._cfg.link_loss_s):
                return self._stop(
                    "link_loss", detail=f"stale sources: {estimate.stale_sources}")
        else:
            self._stale_since = None

        if self._phase == "bringup":
            self._tick_bringup(estimate, rs, gates, now)
        elif self._phase == "hold":
            self._tick_hold(estimate, rs, now)
        elif self._phase == "takeoff":
            self._tick_takeoff(estimate, now)
        elif self._phase == "race":
            self._tick_race(estimate, now)
        elif self._phase == "recover":
            self._tick_recover(estimate, now)
        return self._phase != "stopped"

    # ---- per-phase steps --------------------------------------------------

    def _tick_bringup(self, estimate: StateEstimate, rs, gates, now: float) -> None:
        ready = (not estimate.stale
                 and rs.race_start_boot_time_ms >= 0
                 and not rs.is_finished  # stale finish from a previous race
                 and len(gates) > 0
                 and self._planner.route is not None)
        if ready:
            log.info("bringup complete (telemetry + race status + %d-gate route); "
                     "holding for race start", len(gates))
            self._phase = "hold"
        elif now - self._t0 >= self._cfg.bringup_timeout_s:
            self._stop("bringup_timeout", detail=(
                f"stale_sources={estimate.stale_sources} "
                f"race_start_ms={rs.race_start_boot_time_ms} gates={len(gates)}"))

    def _tick_hold(self, estimate: StateEstimate, rs, now: float) -> None:
        if rs.is_finished:
            return  # stale finish (a race cannot end before it starts) — wait
        if rs.sim_boot_time_ms < rs.race_start_boot_time_ms + self._cfg.start_margin_ms:
            return  # countdown running — keep commanding nothing
        n, e, d = estimate.position
        yaw = estimate.attitude_rpy[2]
        self._takeoff_sp = Setpoint(
            position=(n, e, d - self._cfg.takeoff_height_m), yaw=yaw)
        self._takeoff_t0 = now
        self._settled_since = None
        self._controller.reset()
        log.info("race started (sim_ms=%d start_ms=%d margin=%d ms) — taking off "
                 "to %.1f m", rs.sim_boot_time_ms, rs.race_start_boot_time_ms,
                 self._cfg.start_margin_ms, self._cfg.takeoff_height_m)
        self._phase = "takeoff"

    def _tick_takeoff(self, estimate: StateEstimate, now: float) -> None:
        err = math.dist(estimate.position, self._takeoff_sp.position)
        if err < _TAKEOFF_TOL_M and _speed(estimate) < _TAKEOFF_MAX_SPEED:
            self._settled_since = self._settled_since or now
            if now - self._settled_since >= self._cfg.takeoff_settle_s:
                log.info("takeoff settled (err %.2f m) — handing to the planner", err)
                self._phase = "race"
        else:
            self._settled_since = None
        if self._phase == "takeoff" and now - self._takeoff_t0 >= self._cfg.takeoff_timeout_s:
            log.warning("takeoff never settled (err %.2f m) — racing anyway", err)
            self._phase = "race"

    def _tick_race(self, estimate: StateEstimate, now: float) -> None:
        if _gyro_norm(estimate) > self._cfg.tumble_gyro_rad_s:
            self._tumble_since = self._tumble_since or now
            if now - self._tumble_since >= self._cfg.tumble_window_s:
                self._recover_sp = Setpoint(position=estimate.position,
                                            yaw=estimate.attitude_rpy[2])
                self._recover_ok_since = None
                self._controller.reset()
                log.warning("tumble detected (|gyro| %.1f rad/s) — recovering to "
                            "hover", _gyro_norm(estimate))
                self._phase = "recover"
        else:
            self._tumble_since = None

    def _tick_recover(self, estimate: StateEstimate, now: float) -> None:
        calm = (_gyro_norm(estimate) < _RECOVER_GYRO_RAD_S
                and _speed(estimate) < _RECOVER_MAX_SPEED)
        if calm:
            self._recover_ok_since = self._recover_ok_since or now
            if now - self._recover_ok_since >= _RECOVER_DWELL_S:
                log.info("recovered — resuming the race (planner re-approaches)")
                self._tumble_since = None
                self._controller.reset()
                self._phase = "race"
        else:
            self._recover_ok_since = None

    # ---- internals --------------------------------------------------------

    def _enter_finish(self, estimate: StateEstimate, now: float) -> None:
        self._finish_sp = Setpoint(position=estimate.position,
                                   yaw=estimate.attitude_rpy[2])
        self._finish_t0 = now
        log.info("race finished — hovering %.1f s before stopping",
                 self._cfg.finish_hold_s)
        self._phase = "finish"

    def _stop(self, reason: str, detail: str | None = None) -> bool:
        self._phase = "stopped"
        self._stop_reason = reason
        self._stop_detail = detail
        log.info("mission stop: %s%s", reason, f" ({detail})" if detail else "")
        return False

    def _record_gate_passes(self, rs, now: float) -> None:
        if self._last_index is not None and rs.active_gate_index > self._last_index:
            self._gate_passes.append({
                "index": rs.active_gate_index,
                "sim_boot_time_ms": rs.sim_boot_time_ms,
                "race_time_ms": (rs.sim_boot_time_ms - rs.race_start_boot_time_ms
                                 if rs.race_start_boot_time_ms >= 0 else None),
                "t_wall_s": round(now - self._t0, 3),
                "last_gate_race_time": rs.last_gate_race_time,
            })
            self._last_index = rs.active_gate_index
            log.info("gate pass recorded: index -> %d (race_time_ms=%s)",
                     rs.active_gate_index, self._gate_passes[-1]["race_time_ms"])
        elif self._gate_passes:
            # last_gate_race_time can lag the index bump by a status period.
            last = self._gate_passes[-1]
            if rs.last_gate_race_time != last["last_gate_race_time"]:
                last["last_gate_race_time"] = rs.last_gate_race_time


def _speed(estimate: StateEstimate) -> float:
    return math.sqrt(sum(v * v for v in estimate.velocity))


def _gyro_norm(estimate: StateEstimate) -> float:
    return math.sqrt(sum(w * w for w in estimate.angular_velocity))
