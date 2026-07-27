# Phase 2 Handoff — `AttitudeFilter` (IMU-only attitude)

Context transfer for a fresh session. Read this first, then `docs/plan2.md`
(Phase 2 section + §1 observability), then `docs/sim_findings2.md` (measured
VQ2 ground truth), then `CLAUDE.md` (architecture — recently rewritten, it is
current).

---

## Where the project stands

- **VQ1 is complete and won** (6/6 gates, 71.8 s). Branch `vq2`.
- **Phase 0 (measure `AIGP_3391`) is DONE** — `docs/sim_findings2.md` is the
  ground-truth doc. Headlines: pose telemetry (`ATTITUDE`/`LOCAL_POSITION_NED`/
  `ODOMETRY`) is **gone**; track data is **never transmitted**; the camera is
  unchanged (640×360, ~30 Hz unique, every frame twice); hover 0.266; the
  **left-handed export persists on all three axes** (camera-confirmed).
- **VQ1 legacy is deleted** (WaypointPlanner, VQ1Mission, PoseTelemetryEstimator,
  `aigp.vq1`, `run_vq1.py`, `flight_check.py`, `config/real.toml` — its measured
  constants folded into `config/default.toml`).
- **Phase 1 (fake_sim v3) is DONE, both gates met**: `tools/fake_sim.py` now
  mirrors the measured 3391 — surviving telemetry budget only, left-handed
  conventions, hover 0.266, an 8-gate turning course, ns gate timestamps, a
  geometrically exact projective camera (render→detect→PnP closes within 4 %
  of range), and a **ground-truth UDP side channel** consumed via
  `tests/truthlink.py` (`TruthReceiver`). Probe output against it matches the
  real Phase 0 session line for line. Full suite: 57 tests green, ruff clean.
- If `git status` shows the Phase 1 work uncommitted, ask the user to commit
  before you start (they author their own commits — never commit unprompted).

## Your mission: Phase 2 of `docs/plan2.md`

Build `AttitudeFilter` — IMU-only roll/pitch attitude with online gyro-bias
estimation — the foundation the Phase 4 `VisualInertialEstimator` propagates
on. It is fully offline work: no live sim session needed.

**Plan requirements (plan2 Phase 2, binding):**
- Complementary / Mahony filter: gyro integration corrected toward the
  accelerometer gravity vector, with online gyro-bias estimation.
- **Gate the gravity correction on `| |a| − g |` being small** — under real
  acceleration the accelerometer is NOT a gravity reference; trusting it then
  is a known failure mode (see the physics note below).
- Yaw: integrate gyro only and expose it as a **relative** datum. There is no
  magnetometer; Phase 4 corrects yaw from gate sightings.
- Sign conventions as identity-default config maps, applied at the filter's
  input boundary (`[estimation].gyro_signs`, already `[-1,-1,-1]` in
  `config/default.toml` — the measured live value, which fake_sim v3 now
  shares).

**Hard gate (do not claim the phase without it):** roll/pitch error < ~2° over
a 60 s fake_sim flight *including aggressive manoeuvres*; bias converges from
an injected offset; no divergence under sustained acceleration. Plus unit
tests: static tilt, pure rotations about each axis, coning motion, gravity
rejection under high acceleration, replay of a real logged IMU stream.

## The physics you must get right

- **The accelerometer measures specific force, not gravity.** At rest it reads
  the support force: `(-3.00, 0.00, -9.34)` on the tilted pad (|a| = 9.81,
  17.8° pitch). In free flight with only thrust, it reads thrust along body
  −z **regardless of attitude** — during sustained acceleration there is no
  gravity information in it at all. That is exactly why the correction must be
  gated on `| |a| − g |` (and the sim's "no horizontal damping, real vertical
  drag at speed" makes long accelerating stretches common).
- **The gyro arrives negated on all axes** (wire frame). `gyro_signs` maps it
  to true body rates. The accel is already in the TRUE body frame (measured:
  it agrees with the corrected attitude — see sim_findings2 §3). fake_sim v3
  reproduces both conventions exactly.
- **Rates and jitter:** HIGHRES_IMU measured ~83–87 Hz on 3391, but ~47 Hz on
  one 3390 build — use per-sample `dt` from `imu_time_us` deltas, never a
  fixed rate, and survive gaps.
- fake_sim's IMU currently has **zero noise and zero bias** — perfect for
  scoring convergence, useless for tuning noise robustness. Inject bias/noise
  in your synthetic unit tests; don't overfit gains to a noiseless sim.

## Infrastructure you have

- **Truth channel:** spawn fake_sim with `--truth-port <free port>` and read
  `TruthReceiver.state()["quat"]` (TRUE attitude, w-x-y-z) at ~60 Hz for
  scoring. See `tests/test_fake_sim_dynamics.py` for the canonical fixture
  (spawns the sim subprocess, yields `(bridge, collisions, truth)`).
- **Driving the sim:** stream `bridge.send_rates(...)` (bit-16 rad/s) —
  remember commands are wire-frame, so commanding +0.5 pitch produces true
  −0.5. `tests/test_controller.py::test_takeoff_translate_stop_hold` shows a
  full closed-loop pattern with `CascadeRateController` + the live sign map
  (`LIVE_CONTROL`) — reuse it to fly "aggressive manoeuvres" for the 60 s
  gate test (or script open-loop rate sequences like `probe.py --corpus-flight`).
- **Real IMU replay:** `runs/<timestamp>/telemetry.jsonl` bundles from VQ1
  contain real `HIGHRES_IMU` streams (3390 build, same negated convention).
  There is no attitude truth in them post-3391, so use replay as a
  no-divergence / plumbing smoke test, not an accuracy gate.
- `quat_to_rpy` lives in `src/aigp/state/vehicle_state.py`; quat helpers
  (`_euler_to_quat`, rotation matrices) exist in `tools/fake_sim.py` — the
  filter needs its own minimal quat math in `src/aigp` (do not import from
  tools/).

## Where it goes

- New code in `src/aigp/estimation/` (e.g. `AttitudeFilter` in a submodule or
  the package `__init__`). It should consume raw `VehicleState` IMU fields
  (`imu_accel`, `imu_gyro`, `imu_time_us`) and expose quat + rpy + bias +
  a health/convergence signal. Constructor takes the `[estimation]` dict
  (`gyro_signs`, gains) with code defaults so an empty section works — the
  house style throughout.
- Tests in `tests/test_attitude_filter.py` (synthetic unit tests + the 60 s
  fake_sim gate test). Follow the existing fixture pattern.
- `StateEstimate` (`src/aigp/estimation/__init__.py`) is the eventual output
  contract for Phase 4 — the filter itself does not need to produce it yet.
- Update `CLAUDE.md`'s estimation row/paragraph when done.

## Working agreements (unchanged)

- Test with `uv run python -m pytest` (bare `uv run pytest` breaks on this
  machine); targeted runs while iterating, one full run at the end (~2 min).
  Lint: `uv run ruff check src tests tools`.
- **Do not commit unless asked** — offer the commit message text instead.
- **Do not advance past a gate that is not actually met — say so plainly.**
- Facts about the live sim come only from probe output; anything you infer
  offline is a hypothesis until measured. Live sessions are scarce; Phase 2
  needs none.
- Keep `docs/sim_findings2.md` current with dated revision notes if anything
  you find contradicts it.

## Known blocker you will NOT fix in this phase

`src/aigp/pipeline.py` still discards perception detections (`estimator.update(snap, [])`;
`on_frame` drops the return value). That plumbing is the Phase 4 prerequisite —
leave it unless you finish Phase 2 with room to spare and the user agrees.

## First message you should send back

A short design + test plan: filter state and update law, the gating rule, the
config surface, the list of unit tests, and how the 60 s gate flight will be
scripted and scored against the truth channel — then build it.
