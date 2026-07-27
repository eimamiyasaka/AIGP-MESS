# VQ1 Completion Plan v3 — Waypoint Flight on `AIGP_VQ1_3390`

**Goal:** Complete Virtual Qualifier 1. In a single uninterrupted, human-free run
against the `AIGP_VQ1_3390` simulator, fly the drone through **every gate of the race
in order** until `race_status.is_finished` is true. **Time is explicitly not a
priority** — reliability of completion is. We optimise for "finishes every time," not
"finishes fast."

This is the third plan. v1 (`AIGP_3364`) assumed known-map waypoints; v2 (`AIGP_3379`)
assumed vision-plus-inertial after telemetry was disabled. **Both premises are now
superseded by live measurement of 3390** (Sessions 1–2b, 2026-07-25, recorded in
`sim_findings.md`): the pose telemetry is back, the gate map is real, and the control
interface is precisely characterised. This plan is built only on measured facts.

> **Progress (2026-07-27): 🏁 VQ1 COMPLETE — Phases 0–5 done.** The first full
> real-sim run finished the course in **71.8 s**, all 6 gates,
> `stop_reason="race_finished"`, one command, zero input
> (`runs/20260727T130252Z`; see the Phase 5 status block). Getting there took
> three live sessions that overturned three "measured" facts: the sim exports
> **left-handed attitude/rate conventions** (the cause of two violent
> runaways), hover thrust is **0.266** (not the recorded <0.30, nor the 0.40 a
> drag-contaminated sweep suggested), and the pad sits ~19 m above nearby
> terrain. Live runs use `config/real.toml` (convention maps + measured hover);
> `default.toml`/fake_sim still mirror the *old* build. **Next: Phase 6
> repeatability** (≥ 5 consecutive clean runs, no code changes between them),
> then fold the measured constants back into fake_sim and retire
> `config/real.toml`.

---

## Measured reality (the facts this plan stands on — `sim_findings.md`)

**State feedback — full.**
- `LOCAL_POSITION_NED` ~94 Hz: world-frame position and velocity, live.
- `ODOMETRY` ~73 Hz: position + **quaternion attitude** (velocity is body-frame —
  use LOCAL_POSITION_NED for world velocity). Preferred attitude source: the
  `ATTITUDE` euler stream flickers pitch sign near yaw = ±π.
- `HIGHRES_IMU` ~90–100 Hz: body-frame accel/gyro, consistent with ATTITUDE.
- Race status ~4 Hz (`ENCAPSULATED_DATA`): `active_gate_index`,
  `last_gate_race_time`, timers, `is_active` / `is_finished`.

**The course — known.** Track data arrives at race start (and after every reset):
**6 gates with real poses**, running along −x from the pad (which faces them,
yaw ≈ −π), ~160 m total, descending ~26 m, lateral offsets within ±5 m, all gates
2.72 m square facing along x. Gate table in `sim_findings.md` §1. Course content is
fixed but **re-read the map from track data every run** — never hardcode it.

**Control — rates + thrust, nothing else.**
- `send_rates` (SET_ATTITUDE_TARGET, **bit 16 always set**): the sim's internal
  body-rate controller tracks commands essentially exactly (pitch/roll 0.500/0.500,
  yaw ~0.443 for 0.5 commanded). Without bit 16 the scaling is inverted and ~2.6×.
- Attitude holds at zero rates, but the hold keeps the *current* attitude (the pad's
  17.8° nose-up tilt included) and there is **no velocity damping** — momentum
  persists until actively countered. The outer loops are entirely ours.
- **Velocity setpoints are broken** (undamped runaway; never send them).
  Position-setpoint behaviour unknown; not needed.
- Motors work (rpm echo exact) but the FL/FR/BL/BR labelling is front/back swapped or
  sign-inverted (differential test → pitch −3.18 rad/s, reproduced twice).
  Fallback only.
- Hover thrust **< 0.30** (liftoff at the first 0.30 sweep step; idle 0.05);
  exact value pending the 0.10-start sweep.

**Race protocol.**
- The VQ auto-arms; no mode/offboard handshake exists.
- A reset (`MAVLINK_CMD_SIM_RESET` = 31000) is cheap (~2 s), respawns on the pad
  still armed, restarts the countdown.
- **Moving before `race_start_boot_time_ms` elapses is a false start → DSQ** (observed
  repeatedly). Hold until `sim_boot_time_ms >= race_start_boot_time_ms`.
  How DSQ manifests in telemetry is unknown — treat "index refuses to advance" as a
  possible DSQ symptom and reset.
- Threat-1 environment collisions spam at command rate during ground scrapes
  (impulse ~0.01); a threat-2 hit at 34 kg·m/s neither reset the sim nor rewound
  `active_gate_index`. Gate collisions (id 1001) not yet observed.

**Camera** — 30 Hz unique (each frame sent twice; de-dup by `frame_id`), 640×360,
gates are glowing red squares with a blue course ribbon. **Demoted to optional
cross-check**; corpus saved at `runs/corpus_3390/`.

---

## Strategy

Fly the six known gate centres as waypoints, closing position/velocity loops on
`LOCAL_POSITION_NED` and attitude on the `ODOMETRY` quaternion, outputting body rates
+ thrust through `send_rates`. Sequence gates by `active_gate_index`, confirm every
pass by its increment, and re-approach on a miss. Slow is fine; wrong is not.

```python
run_pipeline(
    config_path,
    perception=NoOpPerception(),             # camera optional; not in the loop for VQ1
    estimator=PoseTelemetryEstimator(...),   # Phase 2 — thin passthrough + quat→euler
    planner=WaypointPlanner(...),            # Phase 4 — gate-map waypoint sequencer
    controller=CascadeRateController(...),   # Phase 3 — pos/vel → tilt+thrust → rates
    mission=RaceMission(...),                # Phase 5 — start-gate discipline + retries
)
```

### Cross-cutting constraints (from the technical spec, unchanged)

- MAVLink v2 over UDP; heartbeat ≥ 2 Hz (handled by `MAVLinkBridge`).
- Command rate **strictly below 100 Hz** — set `command_rate_hz = 90` before real runs.
- Physics 120 Hz; run cap **8 minutes** (the clock runs from race start, while the
  drone is still waiting on the pad — budget it).
- **No human interaction during a timed run.** No false starts.
- Course deterministic across runs.

### Definition of done for VQ1

A run launched with a single command ends with `summary.json` reporting
`stop_reason == "race_finished"`, `active_gate_index` advanced through all 6 gates,
`race_status.is_finished == True`, zero keyboard input after launch — reproduced on
**≥ 5 consecutive runs** (Phase 6).

---

## Phase 0 — Close the remaining probe gaps (cheap, folds into the next session)

Remaining unknowns, none blocking design: exact hover thrust (sweep now starts at
0.10); the `active_gate_index` advance condition (plane-cross vs radius, §4);
gate-collision behaviour (§5); DSQ telemetry signature. The first two fall out of the
next `--control-check` / first Phase 3 flight test; the rest are noted TODO in
`sim_findings.md` and filled opportunistically.

**Gate:** hover thrust bracketed; §4 advance condition observed during Phase 3/5 sim
sessions and recorded.

---

## Phase 1 — `fake_sim` fidelity v2 (the offline substrate for everything)

> **Status (2026-07-26): DONE — gate met.** `tools/fake_sim.py` rebuilt as the
> measured-3390 mirror (commit `bd7cf4e`). Full pose telemetry at measured rates
> (ATTITUDE ~115 Hz with the pitch-flicker quirk, LOCAL_POSITION_NED ~94 Hz,
> ODOMETRY ~73 Hz with body-frame velocity, IMU, actuator echo — MAVLink 2, since
> ODOMETRY/ACTUATOR_OUTPUT_STATUS are v2-only messages); real 6-gate map at race
> start/reset only; rate dynamics with yaw gain 0.886, legacy −2.572×, no damping,
> tilted spawn reproducing the rest IMU/quat; velocity-setpoint runaway; ground
> pinning + threat-1 scrape spam; auto-arm, ~3.3 s countdown, false-start DSQ
> (modelled as frozen gate index — a guess), plane-crossing advancement (working
> assumption). `probe.py --control-check` against it reproduces the Session 2b
> shape (liftoff at the 0.30 sweep step, 0.500/0.500/0.443 readbacks, −2.572 A/B,
> real gate table, −3.18 motor differential). 21 tests + ruff green.
> `hover_thrust` is a config constant (0.25) pending the real bracket (§ Phase 0).

`fake_sim` previously mirrored the obsolete 3379 budget (no pose telemetry, nulled
gates, velocity-integrating dynamics). Rebuilt to mirror measured 3390:

- Emit `LOCAL_POSITION_NED` (~94 Hz), `ODOMETRY` with quaternion (~73 Hz),
  `ATTITUDE` (~115 Hz), `HIGHRES_IMU`, `ACTUATOR_OUTPUT_STATUS`, race status, and
  track data **with the real 6-gate map** at race start / after reset.
- Dynamics: body-rate commands tracked ~exactly (first-order lag, yaw gain ~0.89);
  thrust → body-z force with hover at the measured constant; gravity; **no velocity
  damping**; ground plane contact with threat-1 collision spam when scraping; spawn
  pitched 17.8° nose-up at yaw −π.
- Race protocol: countdown after reset with **false-start detection** (motion before
  start → mimic whatever DSQ signature the real sim shows; until known, freeze index
  advancement), `active_gate_index` advance on gate-plane crossing, `is_finished`
  after gate 6.
- Honour `send_rates` only (mimic the velocity-setpoint runaway or simply ignore
  velocity setpoints); reset command respawns.

**Tests:** existing roundtrip tests updated to assert the *new* telemetry budget;
dynamics unit tests (rate tracking, gravity, ground contact); reset/countdown test.

**Gate:** probe output against `fake_sim` is shaped like the real Session 2b output;
`uv run python -m pytest` and `ruff check` green.

---

## Phase 2 — `PoseTelemetryEstimator` (thin)

> **Status (2026-07-26): DONE — gate met.** `PoseTelemetryEstimator` in
> `aigp.estimation`: position/world-velocity from `LOCAL_POSITION_NED`, attitude
> from the `ODOMETRY` quaternion via the now-public
> `aigp.state.vehicle_state.quat_to_rpy`, angular rate from the `HIGHRES_IMU`
> gyro. `StateEstimate` extended with `attitude_quat`, `angular_velocity`, and
> `stale`/`stale_sources` (per-source, window default 0.5 s, wall-clock receive
> timestamps — `VehicleState.position_time_us` added for this). Tests
> (`tests/test_estimator.py`): quat→euler round-trips incl. yaw ≈ ±π, the
> recorded Session-2b pad pose, flicker immunity (attitude follows the quat, not
> the euler stream), body-vs-world velocity source, per-source staleness, and a
> live fake_sim run (stable −0.311 pitch while the raw ATTITUDE stream visibly
> flickers, then link-kill → all sources stale). 35 tests + ruff green.

Replace `PassthroughEstimator`'s dead odometry path with the live sources:
position/velocity from `LOCAL_POSITION_NED`, attitude from the `ODOMETRY` quaternion
(convert to euler; do **not** trust the ATTITUDE euler stream's pitch sign), angular
rate from `HIGHRES_IMU` gyro. Output a complete `StateEstimate`; flag staleness if any
source stops updating (link-loss detection input for Phase 5).

**Tests:** quat→euler unit tests (including near yaw = ±π); staleness flagging; feed
recorded Session-2b telemetry shapes.

**Gate:** estimator emits correct pose on synthetic and `fake_sim` streams. Green.

---

## Phase 3 — `CascadeRateController`

> **Status (2026-07-26): OFFLINE GATE MET.** `CascadeRateController`
> (`aigp.control`): outer P position→velocity (magnitude-capped, per-setpoint
> override via the new `Setpoint.max_speed`), middle PI-D velocity→desired
> world acceleration → specific-force vector → yaw-rotated tilt (norm-capped
> ~20°) + thrust around the hover constant (conditional integration + clamp as
> anti-windup, floor on the upward specific force so beyond-free-fall demands
> can't flip the tilt math), inner P attitude→body rates with yaw error wrapped
> to ±π (spawn yaw ≈ −π), all through `send_rates` only. Stale estimate → zero
> rates at hover thrust. All gains/caps in `[control]` (defaults in code; an
> empty section works). `command_rate_hz` set to 90. Offline gate green on
> fake_sim v2: tilted-pad takeoff → climb to 2 m → 10 m translate along the
> nose → stop → 10 s hold (hold error mean ~0.06 m, peak speed ~0.14 m/s, zero
> post-takeoff scrapes); 21 unit tests cover tilt direction across yaws incl.
> −π, caps, anti-windup, yaw wrap, staleness. `tools/flight_check.py` (probe
> style: `--udp-url`/`--config`) runs the same manoeuvre, prints hold stats +
> the settled hover thrust (bracketing the real constant) + any
> `active_gate_index` change (§4), then resets the sim — verified against
> fake_sim (settled thrust read back 0.2500 exactly). 57 tests + ruff green.
> **Remaining for the full Phase 3 gate: the user-run real-sim
> `flight_check.py` session** (same manoeuvre live, record hover thrust and
> the §4 advance condition in `sim_findings.md`).
>
> **Update (2026-07-27): first real session FAILED — hover-thrust mismatch.**
> With the assumed 0.25 the cascade diverged (mean commanded thrust 0.8448
> while sinking; see the Session-3 revision note in `sim_findings.md`).
> "Hover < 0.30" is wrong. **(2026-07-27 later) `--thrust-check` ran: static
> hover ≈ 0.40 ± 0.05** (sim_findings Session-3b note — which also found the
> pad sits ~19 m above nearby terrain, and airborne |accel| readings that
> suggest velocity-dependent drag or a nonlinear thrust map; the 2026-07-25
> control constants are suspect — the build has likely changed in place).
> **(2026-07-27, Sessions 3c–3d): divergence root cause found — the live
> sim's conventions are a left-handed-engine export.** The ODOMETRY quat
> needs its x/z vector components negated to be the true attitude, and the
> gyro/rate-command interface is negated on ALL axes vs true body rates
> (gain ~0.73). Fitted exhaustively over both divergent flight_check bundles
> (thrust-direction agreement 0.974/676 samples; sim_findings Session-3c/3d
> notes). Fix deployed as identity-default convention maps:
> `[estimation].quat_signs`/`gyro_signs` + `[control].rate_signs`, set to
> the live values only in `config/real.toml` — fake_sim and the offline
> suite are untouched.
>
> **RESOLVED (2026-07-27, Session 3e) — THE GATE IS MET.** With the maps
> applied the manoeuvre flew clean (takeoff 0.28 m, translate 0.24 m, hold
> error mean 0.124 m / drift 0.157 m / peak speed 0.148 m/s, zero
> collisions) and pinned **hover thrust = 0.266**. Follow-up after the first
> full VQ run: re-mirror fake_sim to the CHANGED build (conventions, ~0.73
> rate gains, hover 0.266, elevated pad, confirmed vertical drag, ~47 Hz
> IMU), propagate the constants into `default.toml` + code/test defaults,
> and delete `config/real.toml`.

Desired position/velocity → `send_rates`, at 90 Hz:

- Outer P loop: position error → desired world velocity (capped, e.g. 3 m/s cruise,
  1.5 m/s near gates).
- Middle PD loop: velocity error → desired tilt (roll/pitch angles in world frame,
  rotated by yaw) + thrust around the hover constant. Tilt cap ~20°, anti-windup on
  any integral term.
- Inner P loop: attitude error (desired vs quaternion) → body-rate commands; yaw
  commanded to face the flight direction (keeps the camera forward, matches yaw's
  softer tracking).
- `hover()` primitive: hold current position; used for start-wait, post-finish, and
  aborts. Command-loss behaviour: zero rates at hover thrust.
- All gains/caps/hover-thrust in `[control]` config.

Critical behaviours the measurements demand: level the drone off the tilted pad
immediately after liftoff; never assume drag will kill momentum — decelerate
actively; never emit a velocity setpoint.

**Tests:** unit — tilt/thrust outputs point the right way, caps saturate, hover holds;
closed-loop on `fake_sim` v2 — takeoff, translate 10 m, stop within tolerance, hold
10 s without drift/oscillation.

**Gate:** offline: clean takeoff → translate → stop → 10 s hold. Then one real-sim
session: same manoeuvre, plus record hover thrust and the §4 advance condition en
route. Green tests + ruff.

---

## Phase 4 — `WaypointPlanner`

> **Status (2026-07-26): DONE — gate met.** `WaypointPlanner` (`aigp.planning`):
> route read from track data on first sight (never hardcoded) and validated
> before moving (count == `expected_gates`, finite poses, sane bounds, unit
> quats — else terminal abort with reason); per gate an approach point
> (`approach_dist_m` = 4 m), aim centre, and exit point (`exit_dist_m` = 3 m)
> on the gate normal (local +y, oriented toward the previous route point), all
> aimed `gate_aim_up_m` = 0.5 m above centre (inside the 0.75 m inner
> half-aperture — gate 0's centre sits at ground level). `active_gate_index`
> increments are the ONLY pass confirmation, counted relative to the index at
> route build (it survives resets and never rewinds). Miss = reaching/passing
> the exit with no increment → return to approach and re-run at `retry_speed`,
> ≤ `max_retries`, then abort with reason for Phase 5. Yaw faces the flight
> direction (gate normal through the plane). Per-leg speeds ride on
> `Setpoint.max_speed` (`cruise_speed` 3 / `gate_speed` 1.5 / `retry_speed`
> 0.8). All knobs in typed `PlanningConfig` with defaults. **fake_sim fidelity
> fix uncovered by this phase:** the global pad-level ground plane buried
> gates 1–5 (the measured map descends 26 m below the pad) — replaced with a
> pad plateau through gate 0 + piecewise-linear canyon descent holding terrain
> 3 m below each gate centre (comment in `fake_sim.py` cites the measured
> facts; the canyon profile itself is unmeasured). Gate met on fake_sim v2:
> planner + CascadeRateController clear all 6 gates and recover a deliberately
> injected miss (index suppressed at gate 2 until the retry crossing runs) in
> ~87 s, zero post-takeoff scrapes; 12 unit tests hand-check the route
> geometry against the recorded map, validation aborts, index-authoritative
> sequencing (incl. nonzero base index), and the miss/retry/abort ladder.
> 69 tests + ruff green.

- Read the gate map from track data at race start (never hardcoded; assert 6 gates
  with plausible poses, else abort before moving).
- Build the route: for each gate in index order, an approach point ~4 m before the
  gate plane on the near side, the gate centre, and an exit point ~3 m past it —
  all on the gate's normal (x axis). Altitude interpolates between gate centres.
- Emit the current target as a `Setpoint` for the controller; advance the route leg
  when `active_gate_index` increments (authoritative) — not merely on proximity.
- **Retry-on-miss:** if we crossed the gate's plane but the index did not advance
  within a grace window, fly back to the approach point and re-run the leg slower.
  Bounded retries per gate, then mission abort with a clear reason.
- Speeds per-leg in `[planning]` config; slow through the gate plane.

**Tests:** route construction from the recorded real gate table (hand-checked
geometry); leg advancement on index increments; miss → re-approach sequence.

**Gate:** on `fake_sim` v2, the planner+controller clear all 6 gates and recover a
deliberately injected miss. Green.

---

## Phase 5 — `RaceMission` upgrade (the VQ1 deliverable)

> **Status (2026-07-26): OFFLINE GATE MET.** `VQ1Mission` (`aigp.mission` — the
> RaceMission upgrade; the trivial `RaceMission` stays as the no-op default) is
> a phase machine: bringup (telemetry + race status + track data + planner
> route validation) → hold (**zero commands of any kind** until
> `sim_boot_time_ms >= race_start_boot_time_ms + start_margin_ms`, evaluated
> on received status only — never extrapolated, so a release can only be
> late) → takeoff (2 m over the pad, settle, hand to the planner) → race
> (per-gate pass records with sim/race timestamps + `last_gate_race_time`
> back-fill) → recover (persistent-high-gyro tumble → hover until calm, then
> the planner re-approaches) → finish (`is_finished` → hover 2 s → stop).
> Terminal ladder, each a distinct `stop_reason`: `race_finished`, `time_cap`
> (`vq_time_cap_s` = 470 s **from race start on the sim clock** — its own
> config field; `max_seconds` still caps only the no-op pipeline),
> `link_loss` (estimate stale > 2 s), `dsq_suspected` (planner abort: bad map
> or retries exhausted on a frozen index), `bringup_timeout`. Threat-1
> collisions counted and ignored; threat-2+ logged into the summary.
> Integration is via new OPTIONAL duck-typed pipeline mission hooks
> (`suppress_arm`, `override_setpoint` — None ⇒ send nothing, `on_collision`,
> `stop_reason`, `summary_fields`), so the no-op path and the smoke test are
> untouched. `summary.json` gains `gates_total` / `gates_passed` /
> `gate_passes` (timestamps) / `finished` / `mission{...}`. Entry point:
> `aigp.vq1.run_vq1()` wired as `tools/run_vq1.py` — one command, zero input,
> prints the summary, exit code 0 only on `race_finished`. Offline gate green
> on fake_sim v2: full course end-to-end through `run_vq1`
> (`race_finished`, 6/6 gates, monotonic pass timestamps, commands.jsonl
> proves rates-only and nothing sent before race start), tiny time cap →
> `time_cap`, sim killed mid-flight → `link_loss`, forced false start
> (negative margin, test-only) → fake_sim freezes the index → retries exhaust
> → `dsq_suspected`. 14 unit + 4 e2e tests; 87 total + ruff green.
> **Remaining: the real-sim run below (user-run; do `flight_check.py` first
> to bracket hover thrust — update `[control].hover_thrust` if ≠ 0.25).**

- **Bring-up:** wait for telemetry + race status + track data; validate the gate map.
- **Start discipline:** hold zero motion until
  `sim_boot_time_ms >= race_start_boot_time_ms` **plus a safety margin** (~200 ms) —
  a false start is a DSQ. Then take off, level, and fly the route.
- **Fly:** planner/controller as above; track per-gate pass times.
- **Finish:** on `is_finished` → hover, stop with `stop_reason="race_finished"`,
  write summary (`gates_total=6`, `gates_passed`, per-gate timestamps, `finished`).
- **Terminal handling:** 8-minute cap → `"time_cap"`; telemetry staleness →
  `"link_loss"`; bounded-retry exhaustion or suspected DSQ (index frozen despite
  clean passes) → `"dsq_suspected"`; threat-1 scrapes ignored, threat-2 collisions
  logged and flight continues unless tumbling (gyro peak persistent) → recover to
  hover, re-approach.
- Entry point: `tools/run_vq1.py` (or pipeline wiring) — one command, zero input.

**Tests:** end-to-end on `fake_sim` v2 (finish, all gates, correct summary); abort
paths (time cap, link loss, false-start guard holds until start time).

**Gate (THE VQ1 GOAL):** one command against the real sim → all 6 gates,
`is_finished`, `stop_reason == "race_finished"`, no human input, under 8 minutes.

> **Status (2026-07-27): ✅ MET — VQ1 IS COMPLETE.** `uv run python
> tools/run_vq1.py --config config/real.toml` → `runs/20260727T130252Z`:
> `stop_reason="race_finished"`, `gates_passed=6/6`, `finished=true`,
> **race time 71.8 s** (cap 480 s), zero human input after launch, zero
> collisions, no retries (`planner_phase="done"`, no abort). Gate passes at
> 13.7 / 23.9 / 36.0 / 51.3 / 61.6 / 71.8 s; every plane crossed
> perpendicular at the 1.5 m/s gate speed, cruise peaked at 3.03 m/s against
> the 3.0 cap. The run also closed the §4 unknowns (see `sim_findings.md`):
> the index advances on **plane crossing** (fake_sim's assumption confirmed),
> `last_gate_race_time` is **nanoseconds** since race start and updates every
> pass, index order is fly order, and the race ends exactly on the final gate
> crossing (`race_finish_time_ns` == last `last_gate_race_time`).

---

## Phase 6 — Repeatability

Run the real-sim VQ1 repeatedly; keep every `runs/<timestamp>/` bundle. Tune gains,
approach distances, and speeds only as needed for consistency. Confirm behaviour after
an incidental collision and after a mid-run reset.

**Gate:** **≥ 5 consecutive** clean completions, no code changes between runs.

---

## Contingency — vision fallback (parked, not deleted)

Two sim updates have already invalidated two plans; a third could null the map or the
telemetry again. The vision assets are kept warm but unbuilt: the frame corpus
(`runs/corpus_3390/`), the gate appearance notes (§2), and the v2 visual-servoing
design (git history of this file). First thing on any sim drop: re-run
`tools/probe.py` observe + reset-check and diff the reference client; the probe now
measures everything this plan depends on in one session.

## Risk register

- **False-start semantics** partially unknown (DSQ signature in telemetry). Mitigate:
  generous start margin; treat a frozen index as DSQ and reset+restart within the
  8-minute budget if the rules allow, else abort cleanly.
- **Advance condition unknown** (plane vs radius, direction sensitivity). Mitigate:
  fly through gate centres perpendicular to the plane — correct under every
  plausible rule; observe and record in the Phase 3 session.
- **Hover thrust unmeasured below 0.30.** Mitigate: first Phase 3 session brackets
  it; the middle loop's thrust term tolerates a rough constant.
- **The 17.8° tilted spawn** — takeoff must level immediately or the drone slides
  toward the course at ~1 m/s² while climbing. Handled explicitly in Phase 3.
- **Race clock runs during the pad wait** — the 8-minute budget includes the
  countdown hold; keep bring-up fast.
- **Further sim revisions.** See contingency above.

## Build order

| Phase | Deliverable | Hard gate |
|---|---|---|
| 0 | 🟡 Probe answers (hover ✅ 0.266; §4/§5/DSQ pending the first full run) | Recorded in `sim_findings.md` |
| 1 | ✅ `fake_sim` v2 mirroring measured 3390 (2026-07-26) | Probe output shape matches real; tests green |
| 2 | ✅ `PoseTelemetryEstimator` (2026-07-26) | Correct pose from live sources; quat edge cases tested |
| 3 | ✅ `CascadeRateController` (real-sim gate met 2026-07-27) | Real sim: takeoff → translate → stop → 10 s hold (err mean 0.124 m, drift 0.157 m) |
| 4 | ✅ `WaypointPlanner` + retry (2026-07-26) | All 6 gates + injected miss recovered on `fake_sim` v2 |
| 5 | ✅ `VQ1Mission` + `tools/run_vq1.py` (**real-sim gate met 2026-07-27**) | Real sim: 6/6 gates, `race_finished`, 71.8 s, no input |
| 6 | Tuning & repeatability | **≥ 5 consecutive clean completions** |

Each phase ends green only when its tests pass, `uv run python -m pytest` is fully
green, and `uv run ruff check src tests tools` is clean.
