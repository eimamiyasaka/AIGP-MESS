# VQ1 Completion Plan — Clear Every Gate in `AIGP_3364`

**Goal:** Complete Virtual Qualifier 1. In a single uninterrupted, human-free run
against the `AIGP_3364` simulator, fly the drone through **every gate of the race in
order** until `race_status.is_finished` is true. **Time is explicitly not a priority** —
reliability of completion is. We optimise for "finishes every time," not "finishes fast."

This document supersedes the previous implementation-agnostic overarching plan. It is a
concrete, staged build order with tests and a hard success gate for every step.

---

## Strategy: VQ1 is a known-map waypoint problem, not a perception problem

The single most important design decision. The simulator already hands us everything
needed to fly the course blind:

- **Exact gate geometry.** Track info arrives over `ENCAPSULATED_DATA` / chunked
  `DATA_TRANSMISSION_HANDSHAKE` and is parsed into `VehicleState.track_gates`: a tuple of
  `GateInfo{gate_id, position_ned, orientation_ned (quat w,x,y,z), width, height}`. These
  are ground-truth poses in the same NED frame as our odometry.
- **Authoritative scoring signal.** Race status arrives over `ENCAPSULATED_DATA`
  (`<BQqqIq`) and is parsed into `VehicleState.race_status`: `active_gate_index`,
  `last_gate_race_time`, `race_start_boot_time_ms`, `race_finish_time_ns`. The sim itself
  tells us which gate is next and when one is cleared. We never have to *infer* a pass.
- **Direct position feedback.** `ODOMETRY` → `odom_position` / `odom_velocity` and
  `LOCAL_POSITION_NED` → `position_ned` give us where we are in NED.

Therefore VQ1 needs **no camera, no gate detector, no SLAM.** The `NoOpPerception` and
`PassthroughEstimator` defaults are sufficient. We build: a controller that reliably
reaches a NED waypoint, a planner that turns the gate map into an ordered waypoint
sequence threaded *through* each gate along its normal, and a mission that sequences the
run against the sim's `active_gate_index` and finish flag.

Perception / SLAM / racing-line optimisation are deferred to later qualifiers and are out
of scope here. If a later finding shows the gate map or odometry is *not* trustworthy
(see Phase 0), we revisit — but we do not build perception speculatively.

### Target pipeline wiring

```python
run_pipeline(
    config_path,
    perception=NoOpPerception(),        # unused for VQ1
    estimator=PassthroughEstimator(),   # odometry is ground-truth enough
    planner=GateSequencePlanner(...),   # NEW — Phase 3/4
    controller=PositionController(...), # NEW — Phase 2
    mission=RaceMission(...),           # UPGRADED — Phase 5
)
```

---

## Cross-cutting constraints (unchanged, from the technical spec)

Every phase must respect these:

- MAVLink v2 over UDP; heartbeat ≥ 2 Hz (already handled by `MAVLinkBridge`).
- Command rate **50–120 Hz** (pipeline default 100 Hz).
- Physics at 120 Hz; run cap **8 minutes** — abort cleanly if exceeded.
- No GPS — local NED only. Forward FPV camera is the only vision (unused for VQ1).
- **No human interaction during a timed run** (DQ otherwise). The whole run, from arm to
  finish, must be autonomous.
- Course is deterministic across runs — once a run works, it should keep working.

### Definition of done for VQ1

A run launched with a single command, against the real sim, ends with
`summary.json` reporting `stop_reason == "race_finished"`, every gate in
`track_gates` marked passed, and `race_status.is_finished == True` — with zero
keyboard input after launch. Reproduced on **≥ 5 consecutive runs** (Phase 6).

---

## Phase 0 — Ground-truth & connectivity probe (instrument before flying)

**Why first:** every later phase assumes facts about the sim we have not yet *observed* —
that track gates actually populate, that position setpoints actually move the drone, what
arming/mode handshake is required, and exactly how `active_gate_index` behaves on a pass.
Guessing here wastes the most expensive resource (sim time). Measure first.

**Implementation**
- Add `tools/probe.py`: opens a `MAVLinkBridge` against the live sim, arms, holds for
  ~30 s, and prints a structured report:
  - `bridge.metrics()` — which message types arrive and at what rate.
  - `track_gates`: count, and each gate's `gate_id`, `position_ned`, `orientation_ned`,
    `width`, `height`. Confirm the gate count matches the published course and that poses
    are finite and plausibly spaced.
  - `race_status` snapshots over time: does `active_gate_index` start at 0? Does
    `is_active` flip when the race starts?
  - Whether `COLLISION` messages ever arrive, and their fields.
- Control-authority check: stream a hover `send_position_ned(x, y, z)` at the current
  position for 10 s **with and without** an explicit mode change, and log whether
  `odom_position` responds. This answers "does `arm()` alone enable offboard, or do we
  need a `SET_MODE` / OFFBOARD handshake?"
- Gate-advance check: manually nudge the drone forward through gate 0's plane (small
  scripted position steps) and watch whether `active_gate_index` increments and
  `last_gate_race_time` updates. This nails down the *exact* pass condition.

**Tests**
- `tools/probe.py` runs clean against `fake_sim` first (extend `fake_sim` in Phase 0b if
  it does not yet emit track/race data — see below), then against the real sim.
- No pytest assertions here; this is a measurement tool. Output is reviewed by hand.

**Phase 0b — extend `fake_sim` to emit race + track data (offline parity)**
- `tools/fake_sim.py` currently emits only attitude/imu/odom/position on a canned circle.
  Add: a configurable list of gates published as chunked track info (mirroring
  `_parse_track_data`'s `<H>` + per-gate `<Hfffffffff>` layout), and a `RaceStatus`
  stream (`<BQqqIq>`) whose `active_gate_index` advances when the canned trajectory (or,
  in Phase 2+, the integrated commanded state) crosses each gate plane. Add an
  `is_active`/`is_finished` lifecycle. This makes the entire VQ1 stack testable offline.

**Success gate**
- A committed `docs/sim_findings.md` that answers, with observed evidence:
  1. Number of gates and their NED poses; whether `gate_id` order == fly order.
  2. Which control message actually moves the drone, and the exact arm/mode sequence.
  3. The precise condition under which `active_gate_index` advances (plane cross? radius?
     normal direction required?) and what `is_finished` looks like at the end.
  4. Whether collisions are reported and what they do (reset / freeze / penalty).
- `fake_sim` emits track + race status; `tools/probe.py` produces an identical-shaped
  report against both `fake_sim` and the real sim. `uv run pytest` and `uv run ruff check`
  stay green.

---

## Phase 1 — Reliable arm + offboard handshake

**Why:** `MAVLinkBridge` today has `arm()`/`disarm()` but **no mode control**. If Phase 0
shows the sim requires an OFFBOARD-style mode (and likely a pre-armed setpoint stream),
the drone will arm but ignore our setpoints until we set it. This phase makes "the drone
accepts our commands" deterministic and repeatable.

**Implementation**
- Add `MAVLinkBridge.set_mode(...)` (via `command_long` `MAV_CMD_DO_SET_MODE` or
  `set_mode_send`, whichever Phase 0 shows the sim honours).
- Add a `MAVLinkBridge.ensure_offboard_armed()` (or an orchestration helper in
  `mission`/`pipeline`) implementing the handshake Phase 0 revealed, typically:
  1. Stream a hold-position setpoint at ≥ 2 Hz for a brief warm-up.
  2. Set offboard/guided mode; confirm via HEARTBEAT/`base_mode` or mode telemetry.
  3. Arm; confirm `VehicleState.armed` flips true.
  4. Bounded retry with timeout; raise a clear error if it never arms.
- Wire this into `pipeline.py` before the main loop (replacing the bare `bridge.arm()`).

**Tests**
- Extend `fake_sim` to model arming + mode: only report `armed=True` after an arm command,
  and (optionally) only echo/accept setpoints once "offboard" is set.
- `tests/test_arming.py`: spawn `fake_sim`, run the handshake, assert
  `bridge.latest().armed` becomes true within a timeout, and that mode is reported as
  offboard/guided.

**Success gate**
- Against the **real sim**: handshake arms the drone and it holds a commanded hover
  position (stays within ~1 m of target) for 10 s with zero human input. Offline:
  `tests/test_arming.py` passes; `ruff` + full `pytest` green.

---

## Phase 2 — Position controller that reliably reaches a waypoint

**Why:** "fly through gates" reduces to "reliably reach a sequence of NED waypoints." We
need one component that, given a target waypoint and the current estimate, drives the
drone there and holds, without overshoot/oscillation that would clip a gate.

**Implementation**
- New `PositionController` implementing the `Controller` protocol
  (`src/aigp/control/__init__.py`).
- **Default path:** if Phase 0 shows the sim tracks `SET_POSITION_TARGET_LOCAL_NED`
  position setpoints well, `PositionController` is a thin wrapper that forwards the target
  (like `NoOpController` but with the waypoint, plus a commanded yaw that faces the next
  gate). Keep it if it meets the success gate.
- **Fallback path (if position-mode tracking is poor):** a cascaded controller —
  position error → desired NED velocity (P gain, saturated to `max_speed`) → either
  `send_velocity_ned(...)` or a velocity→attitude/thrust inner loop. Include:
  - Speed cap (`max_speed_mps`, small — time doesn't matter, reliability does).
  - Arrival deadband / slow-down within `arrival_radius_m` so we settle, not orbit.
  - Anti-windup if any integral term is added; command-loss hold behaviour.
- All gains, caps, and radii in `[control]` config — no code edits to tune.
- Add a pure helper `waypoint_reached(estimate, target, radius) -> bool`.

**Tests**
- Unit (`tests/test_controller.py`): feed synthetic position errors, assert the commanded
  velocity points toward the target, is saturated at `max_speed`, and goes to ~0 inside
  the deadband. No network.
- Closed-loop offline: extend `fake_sim` to integrate the commanded setpoint into its own
  rigid-body-ish state (so commands actually move the simulated drone), then
  `tests/test_position_hold.py`: command a 5 m step and assert convergence to within
  `arrival_radius_m` and settling (no sustained oscillation) within N seconds.

**Success gate**
- Both offline (`fake_sim` with integrated dynamics) and on the **real sim**: from hover,
  a commanded 5 m step is reached to within `arrival_radius_m` (target ≤ 0.3 m) and held
  steady with no visible oscillation. Controller is config-tunable. Tests + `ruff` green.

---

## Phase 3 — Gate geometry → ordered waypoint sequence (pure functions)

**Why:** clipping a gate edge ≠ clearing it. We must thread *through* each gate along its
normal, entering from the correct side. This is pure geometry on `track_gates` and is
100% unit-testable with no sim.

**Implementation** (new `src/aigp/planning/gates.py`, used by the planner)
- `gate_normal(gate: GateInfo) -> Vec3`: rotate the gate's forward axis by
  `orientation_ned`. **Which body axis is "through the gate" must be confirmed in Phase 0**
  (likely +X or +Z); encode the confirmed axis here.
- `gate_waypoints(gate, approach_m, exit_m) -> [approach, center, exit]`: the gate centre
  is `position_ned`; approach and exit are `center ∓ normal * distance`. Sign of the
  normal (which side is "entry") is disambiguated using the **vector from the previous
  gate (or start position) to this gate** — entry waypoint is the one on the incoming
  side.
- `build_course(gates, start_pos, cfg) -> list[Waypoint]`: order gates by the fly order
  established in Phase 0 (gate-index order), then flat-map `gate_waypoints` across them,
  carrying the previous gate centre forward for normal-sign disambiguation. Each waypoint
  carries a tag (`gate_id`, role ∈ {approach, center, exit}) for logging and for the
  mission to correlate with `active_gate_index`.

**Tests** (`tests/test_gate_geometry.py`, no network)
- `gate_normal` for an axis-aligned gate returns the expected unit vector; for a yawed
  gate, the rotated normal matches a hand-computed value.
- `gate_waypoints` are collinear with the normal, centred on the gate, spaced by the
  configured margins, with the approach point on the incoming side for several relative
  geometries (gate ahead, behind, to the side).
- `build_course` on a synthetic 3-gate track yields the expected ordered, tagged list.

**Success gate**
- Run `build_course` on the **real** `track_gates` captured in Phase 0; eyeball/print the
  result: a sane ordered list, every gate yielding approach→center→exit collinear with its
  normal, spacing = config. All `tests/test_gate_geometry.py` pass; `ruff` green.

---

## Phase 4 — Gate-following planner with advance + retry logic

**Why:** tie the waypoint list to the sim's authoritative scoring so we stay in lock-step
with what counts as "cleared," and add the retry behaviour that makes "clear *every* gate"
robust (we have all the time we want).

**Implementation** (new `GateSequencePlanner` implementing the `Planner` protocol)
- Holds the `build_course` waypoint list and a cursor.
- `next_setpoint(estimate, state)` returns the current waypoint as a `Setpoint`
  (position + yaw facing the upcoming gate).
- **Advance logic, sim-authoritative:** target the gate the sim says is active
  (`state.race_status.active_gate_index`). Within that gate, step the local cursor
  approach→center→exit by `waypoint_reached`. When the sim's `active_gate_index`
  increments, that gate is officially cleared — advance to the next gate's waypoints.
- **Retry-on-miss (the key VQ1 robustness):** if we reach `exit` but `active_gate_index`
  did **not** advance (we clipped or flew past wide), do **not** continue. Re-issue the
  `approach` waypoint for the same gate and try again, optionally with a tightened path.
  Cap retries per gate; on repeated failure, fall back to a slow centred re-approach.
  Because time is not scored, retrying indefinitely-but-bounded is the correct trade.
- Yaw command faces the next waypoint so any forward-facing dynamics are favourable.
- All distances/speeds/retry caps in `[planning]` config.

**Tests**
- Unit (`tests/test_gate_planner.py`): drive the planner with synthetic
  `StateEstimate` + `VehicleState` sequences; assert cursor advances on
  `active_gate_index` increment, and that a *non-advancing* pass triggers a re-approach to
  the same gate.
- Integration: with the gate-aware, dynamics-integrating `fake_sim` (Phases 0b/2), run the
  full planner→controller loop and assert the simulated drone visits every gate and
  `active_gate_index` reaches the last gate.

**Success gate**
- On the scripted `fake_sim` course, the planner+controller drive the drone through **all**
  gates, `active_gate_index` advances monotonically to the final gate, and a deliberately
  injected "missed gate" is recovered by the retry path. Tests + `ruff` green.

---

## Phase 5 — Mission orchestration: full autonomous run

**Why:** a single entry point that runs arm→wait-for-start→fly-all-gates→finish with no
human input and a structured summary — the actual VQ1 deliverable.

**Implementation**
- Upgrade `RaceMission` (`src/aigp/mission/__init__.py`):
  - **Bring-up:** wait until `track_gates` is populated and `race_status` is being
    received before flying; build the course once gates arrive.
  - **Start:** wait for `race_status.is_active` (race actually started) — but keep holding
    position / streaming setpoints so offboard stays alive (per Phase 1).
  - **Fly:** rely on the `GateSequencePlanner` (mission and planner share the
    `active_gate_index` view; mission tracks gates-passed for the summary).
  - **Finish:** stop with `stop_reason = "race_finished"` when
    `race_status.is_finished`.
  - **Safety / terminal conditions:** abort cleanly on (a) 8-minute cap →
    `"time_cap"`; (b) sustained link loss (no heartbeat for a threshold) →
    `"link_loss"`; (c) `COLLISION` handling per Phase 0 findings (if the sim resets, the
    mission must detect the index reset and resume; if it penalises, just continue); (d)
    estimator/controller divergence (position NaN or wildly out of bounds) → safe hold then
    `"diverged"`. On any abort, command a hold/zero-velocity, then disarm.
  - **Summary:** extend `summary.json` `metrics` with `gates_total`, `gates_passed`,
    `final_active_gate_index`, `finished: bool`, per-gate pass timestamps.
- Wire the real subsystems into `pipeline.py` (or a thin `tools/run_vq1.py` entry) so a
  single command runs the VQ1 stack against the configured sim URL.
- Add a periodic human-readable progress line to the log (`gate i/N, dist to target`),
  for monitoring only — not interaction.

**Tests**
- `tests/test_vq1_end_to_end.py`: spawn the gate-aware `fake_sim` with a multi-gate
  scripted course, run the full VQ1 stack via the real entry point, assert
  `summary.json` shows `finished: True`, `gates_passed == gates_total`, and
  `stop_reason == "race_finished"`. This is the offline mirror of the VQ1 goal and must be
  in CI.
- Abort-path tests: force a time cap and a simulated link loss; assert the corresponding
  `stop_reason` and that the drone is left disarmed/holding.

**Success gate (THE VQ1 GOAL)**
- A single command against the **real `AIGP_3364` sim** produces a run where every gate is
  cleared, `race_status.is_finished` is true, and `summary.json` reports
  `stop_reason == "race_finished"` with `gates_passed == gates_total` — start to finish
  with **no human interaction**, within the 8-minute cap. Offline end-to-end + abort tests
  pass in CI; `ruff` green.

---

## Phase 6 — Robustness, tuning & repeatability

**Why:** the course is deterministic; a real qualifier pass must be *repeatable*, not a
fluke. Time isn't scored, so we trade speed for margin everywhere.

**Implementation / activities**
- Run the real-sim VQ1 run repeatedly; capture every `runs/<timestamp>/` for diffing.
- Tune for reliability: increase `approach_m`/`exit_m` margins and lower `max_speed` until
  passes are consistent; widen `arrival_radius` only as much as still clears the narrowest
  gate (`width`/`height` from `GateInfo`).
- Harden retry-on-miss: confirm it recovers a clipped gate within the time cap; tune retry
  count and the re-approach back-off distance.
- Confirm collision behaviour handling from Phase 0 holds up under real misses.
- Confirm total run time stays comfortably under 8 minutes even with retries.

**Success gate**
- **≥ 5 consecutive** real-sim runs finish with `stop_reason == "race_finished"` and all
  gates passed, each within the 8-minute cap, with no human input and no code changes
  between runs. This certifies VQ1 complete.

---

## Build order & dependency summary

| Phase | Deliverable | Hard gate |
|---|---|---|
| 0  | `tools/probe.py`, `docs/sim_findings.md`, gate/race-aware `fake_sim` | Sim facts documented; probe runs on real sim + `fake_sim` |
| 1  | `set_mode` + arm/offboard handshake | Real sim arms & holds hover 10 s, autonomously |
| 2  | `PositionController` + `waypoint_reached` | 5 m step reached ≤0.3 m, no oscillation (sim + offline) |
| 3  | `planning/gates.py` geometry | Correct ordered waypoints on real track; unit tests pass |
| 4  | `GateSequencePlanner` + retry | All gates cleared on scripted `fake_sim`; miss recovered |
| 5  | Upgraded `RaceMission` + entry point | **Real sim: every gate cleared, `is_finished`, no human input** |
| 6  | Tuning | **≥5 consecutive clean real-sim completions** |

Each phase ends green only when its unit/integration tests pass, `uv run pytest` is fully
green, and `uv run ruff check src tests tools` is clean. Every real-sim and offline run
writes a `runs/<timestamp>/` bundle (telemetry, commands, summary) for debugging and
regression — this is the replay substrate if any phase regresses.

---

## Explicitly out of scope for VQ1 (deferred to later qualifiers)

- Camera / FPV image path, gate detection, pose-from-vision (`NoOpPerception` stays).
- VIO / SLAM / EKF fusion (`PassthroughEstimator` stays — odometry is enough).
- Racing-line optimisation, aggressive/fast trajectories, minimum-time planning.
- Obstacle avoidance beyond flying the known gate corridor.

These become relevant only if Phase 0 proves the gate map or odometry is untrustworthy, or
once VQ1 is banked and later rounds penalise time / withhold the map.

---

## Risk register (things that could break the "no perception" assumption)

- **Gate map withheld or approximate.** If `track_gates` is empty or poses are coarse at
  race time, Phase 0 catches it and we must add perception to refine gate pose — escalate
  before Phase 3.
- **Odometry drifts.** If `odom_position` diverges from truth over a run, waypoints become
  wrong; Phase 0/2 hold tests catch drift, and the estimator (not perception) is the first
  fix.
- **Position setpoints not honoured.** If the sim ignores `SET_POSITION_TARGET_LOCAL_NED`,
  Phase 2's fallback (velocity / attitude control) is required — Phase 0 flags this early.
- **Unknown gate normal axis.** If the through-gate axis is ambiguous, Phase 0's manual
  fly-through nails it before we trust `gate_normal`.
- **Collision = hard reset.** If a clip resets the run, retry-on-miss must detect the index
  reset and restart cleanly (Phase 5 terminal-condition handling).
