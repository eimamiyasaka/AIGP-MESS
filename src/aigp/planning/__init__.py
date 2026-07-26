from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol

from aigp.estimation import StateEstimate
from aigp.settings import PlanningConfig
from aigp.state.vehicle_state import GateInfo, VehicleState

Vec3 = tuple[float, float, float]


@dataclass(frozen=True)
class Setpoint:
    position: tuple[float, float, float]  # NED [m]
    yaw: float                             # [rad]
    # Per-leg speed cap [m/s]; None uses the controller's cruise cap. Lets the
    # Phase 4 planner slow individual legs (e.g. through gate planes).
    max_speed: float | None = None


class Planner(Protocol):
    def next_setpoint(
        self,
        estimate: StateEstimate,
        vehicle_state: VehicleState,
    ) -> Setpoint: ...


class HoverPlanner:
    """Commands a fixed hover position. Used as the no-op default."""

    def __init__(self, x: float, y: float, z: float, yaw: float = 0.0) -> None:
        self._setpoint = Setpoint(position=(x, y, z), yaw=yaw)

    def next_setpoint(
        self,
        estimate: StateEstimate,
        vehicle_state: VehicleState,
    ) -> Setpoint:
        return self._setpoint


# ---- waypoint route (VQ1 Phase 4) -----------------------------------------------


@dataclass(frozen=True)
class GateLeg:
    """One gate's route points, all on the line through the (aim-offset) centre
    along the gate normal. `normal` is unit length and points to the NEAR side —
    the side the drone approaches from."""

    gate_id: int
    approach: Vec3
    centre: Vec3  # gate centre shifted up by gate_aim_up_m (still inside the aperture)
    exit: Vec3
    normal: Vec3


def _gate_normal(q: tuple[float, float, float, float]) -> Vec3:
    """Gate-plane normal = the gate's local +y axis in world frame. On the
    measured map every gate is a 90-degree-about-z quat whose plane spans world
    y/z, i.e. local y maps to the world x axis (docs/sim_findings.md §1)."""
    w, x, y, z = q
    return (2.0 * (x * y - z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + x * w))


def _validate_gates(gates: tuple[GateInfo, ...], expected: int) -> str | None:
    """Sanity-check the transmitted map before flying it. Returns a reason
    string if implausible, None if OK."""
    if len(gates) != expected:
        return f"expected {expected} gates, got {len(gates)}"
    for g in gates:
        if not all(math.isfinite(c) for c in (*g.position_ned, *g.orientation_ned,
                                              g.width, g.height)):
            return f"gate {g.gate_id}: non-finite pose"
        if max(abs(c) for c in g.position_ned) > 500.0:
            return f"gate {g.gate_id}: position out of range {g.position_ned}"
        if not (0.5 <= g.width <= 10.0 and 0.5 <= g.height <= 10.0):
            return f"gate {g.gate_id}: implausible size {g.width}x{g.height}"
        norm = math.sqrt(sum(c * c for c in g.orientation_ned))
        if abs(norm - 1.0) > 0.05:
            return f"gate {g.gate_id}: non-unit quaternion {g.orientation_ned}"
    return None


def _build_route(gates: tuple[GateInfo, ...], start: Vec3,
                 cfg: PlanningConfig) -> list[GateLeg]:
    """Approach/centre/exit per gate in gate_id order, on each gate's normal.
    The normal is oriented toward the previous route point (the start position
    for gate 0, the previous gate centre after), so 'near side' is always the
    side the drone actually comes from."""
    legs: list[GateLeg] = []
    ref = start
    for g in sorted(gates, key=lambda g: g.gate_id):
        n = _gate_normal(g.orientation_ned)
        mag = math.sqrt(sum(c * c for c in n)) or 1.0
        n = (n[0] / mag, n[1] / mag, n[2] / mag)
        to_ref = tuple(r - p for r, p in zip(ref, g.position_ned, strict=True))
        if sum(a * b for a, b in zip(n, to_ref, strict=True)) < 0.0:
            n = (-n[0], -n[1], -n[2])
        centre = (g.position_ned[0], g.position_ned[1],
                  g.position_ned[2] - cfg.gate_aim_up_m)
        legs.append(GateLeg(
            gate_id=g.gate_id,
            approach=tuple(c + cfg.approach_dist_m * ni
                           for c, ni in zip(centre, n, strict=True)),
            centre=centre,
            exit=tuple(c - cfg.exit_dist_m * ni
                       for c, ni in zip(centre, n, strict=True)),
            normal=n,
        ))
        ref = g.position_ned
    return legs


class WaypointPlanner:
    """Gate-map waypoint sequencer (plan v3, Phase 4).

    Reads the gate map from track data at race start (never hardcoded; the map
    is validated and an implausible one aborts before moving), flies each gate's
    approach point -> through the centre to the exit point, and treats an
    ``active_gate_index`` increment as the ONLY confirmation of a pass —
    proximity never advances a gate. The index does not rewind on sim reset, so
    passes are counted relative to the index observed when the route is built.

    Miss handling: reaching the exit point (or overshooting it) without the
    index advancing counts as a miss — fly back to the approach point and re-run
    the leg at ``retry_speed``, at most ``max_retries`` times, then abort with a
    reason for the mission layer (Phase 5) to act on.

    Yaw always faces the direction of flight (camera forward); through a gate it
    faces along the gate normal. Per-leg speed caps ride on
    ``Setpoint.max_speed``.
    """

    def __init__(self, cfg: PlanningConfig) -> None:
        self._cfg = cfg
        self._route: list[GateLeg] | None = None
        self._phase = "init"        # init|approach|cross|return|done|abort
        self._gate = 0              # index into the route
        self._retries = 0           # re-runs of the current gate's leg
        self._base_index = 0        # active_gate_index when the route was built
        self._hold: Setpoint | None = None
        self._yaw = 0.0
        self._abort_reason: str | None = None

    # ---- read-only state for tests / the Phase 5 mission layer ------------

    @property
    def phase(self) -> str:
        return self._phase

    @property
    def current_gate(self) -> int:
        return self._gate

    @property
    def retry_count(self) -> int:
        return self._retries

    @property
    def complete(self) -> bool:
        return self._phase == "done"

    @property
    def abort_reason(self) -> str | None:
        return self._abort_reason

    @property
    def route(self) -> list[GateLeg] | None:
        return self._route

    # ---- planner ----------------------------------------------------------

    def next_setpoint(
        self,
        estimate: StateEstimate,
        vehicle_state: VehicleState,
    ) -> Setpoint:
        if self._hold is None:
            self._yaw = estimate.attitude_rpy[2]
            self._hold = Setpoint(position=estimate.position, yaw=self._yaw)

        if self._phase in ("abort", "done"):
            return self._hold

        if self._route is None:
            gates = vehicle_state.track_gates
            if not gates:
                return self._hold  # map not transmitted yet — hold still
            reason = _validate_gates(gates, self._cfg.expected_gates)
            if reason is not None:
                return self._abort(f"bad gate map: {reason}", estimate)
            self._route = _build_route(gates, estimate.position, self._cfg)
            self._base_index = vehicle_state.race_status.active_gate_index
            self._phase = "approach"

        # Authoritative pass confirmation: the index increment, relative to the
        # base (the index survives resets and never rewinds).
        passed = vehicle_state.race_status.active_gate_index - self._base_index
        while self._phase not in ("done",) and self._gate < passed:
            self._gate += 1
            self._retries = 0
            self._phase = "approach"
            if self._gate >= len(self._route):
                final = self._route[-1]
                self._phase = "done"
                self._hold = Setpoint(position=final.exit, yaw=self._yaw)
                return self._hold

        leg = self._route[self._gate]
        pos = estimate.position
        slow = self._retries > 0

        if self._phase == "approach":
            if _dist(pos, leg.approach) < self._cfg.capture_radius_m:
                self._phase = "cross"
            else:
                speed = self._cfg.retry_speed if slow else self._cfg.cruise_speed
                return Setpoint(position=leg.approach,
                                yaw=self._aim_yaw(pos, leg.approach),
                                max_speed=speed)

        if self._phase == "return":
            if _dist(pos, leg.approach) < self._cfg.capture_radius_m:
                self._phase = "cross"
            else:
                return Setpoint(position=leg.approach,
                                yaw=self._aim_yaw(pos, leg.approach),
                                max_speed=self._cfg.retry_speed)

        # cross: fly through the centre to the exit point, yaw facing the gate.
        # Arriving at (or overshooting) the exit without the index advancing is
        # a MISS — the plane was crossed and the sim did not count it.
        along = sum((p - c) * ni for p, c, ni in
                    zip(pos, leg.centre, leg.normal, strict=True))
        if (_dist(pos, leg.exit) < self._cfg.capture_radius_m
                or along < -(self._cfg.exit_dist_m + 0.5)):
            self._retries += 1
            if self._retries > self._cfg.max_retries:
                return self._abort(
                    f"gate {leg.gate_id}: no index advance after "
                    f"{self._cfg.max_retries} retries", estimate)
            self._phase = "return"
            return Setpoint(position=leg.approach,
                            yaw=self._aim_yaw(pos, leg.approach),
                            max_speed=self._cfg.retry_speed)

        self._yaw = math.atan2(-leg.normal[1], -leg.normal[0])
        speed = self._cfg.retry_speed if slow else self._cfg.gate_speed
        return Setpoint(position=leg.exit, yaw=self._yaw, max_speed=speed)

    # ---- internals --------------------------------------------------------

    def _abort(self, reason: str, estimate: StateEstimate) -> Setpoint:
        self._phase = "abort"
        self._abort_reason = reason
        self._hold = Setpoint(position=estimate.position, yaw=self._yaw)
        return self._hold

    def _aim_yaw(self, pos: Vec3, target: Vec3) -> float:
        dn, de = target[0] - pos[0], target[1] - pos[1]
        if math.hypot(dn, de) >= 1.0:  # too close — keep the last yaw, don't spin
            self._yaw = math.atan2(de, dn)
        return self._yaw


def _dist(a: Vec3, b: Vec3) -> float:
    return math.dist(a, b)
