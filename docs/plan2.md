# VQ2 Completion Plan — Competitive Flight on `AIGP_3391`

**Goal:** finish every gate of the VQ2 course, autonomously, with a **top-10
leaderboard time**. Unlike VQ1, time is the deliverable. But a DNF scores
nothing, so the plan is ordered **correctness first, then speed** — with speed
treated as its own engineering campaign (Phase 8), not as tuning done in the
margins.

This is plan v4. v1 (`AIGP_3364`) assumed a known map; v2 (`AIGP_3379`) assumed
vision-plus-inertial; v3 (`AIGP_VQ1_3390`, `docs/plan.md`) went back to a known
map with full pose telemetry and **won VQ1 in 71.8 s**. VQ2 is announced to
remove the telemetry v3 stood on, which puts us structurally back on the v2
premise — but this time with a validated controller, a validated comms layer,
and a validated race-protocol model already in hand.

---

## 0. What is actually established (and what is not)

A read-only review of the VQ2 drop (2026-07-27) found **less new information
than expected**. Recorded here so no phase is built on a rumour.

**Established by inspection:**
- `PyAIPilotExample-v4-VQ2/` is **byte-identical** to `PyAIPilotExample-v4/` —
  all 7 files. Its "telemetry has been disabled" and "gate poses will be
  nulled" comments were **already present in the VQ1 client**, and
  `docs/sim_findings.md` §1 records that they were **false** on 3390.
  `controller.py:37` still says `Simulator revision 3390`.
- `README-VQ2.md` adds nothing: it is the generic dev-kit README, still
  referencing `PyAIPilotExample-v2.zip`, silent on telemetry, flight modes,
  the leaderboard, and the audit policy.
- `AIGP_3391` vs `AIGP_VQ1_3390`: game binary 3,584 bytes **smaller**, built
  13.5 h later the same day. Content pak is the **same size to the byte** with
  a different hash — only **~2.9 %** of blocks differ, in localized ranges.
  Nothing was added. This is a patch of existing assets, not a new
  environment payload.
- **The updated technical specification is not in the repo.** `docs/` still
  holds only the VQ1-era `260624_Technical_Spec_0003.pdf`.

**Announced but UNVERIFIED against the running sim:**
- `ATTITUDE`, `LOCAL_POSITION_NED`, `ODOMETRY` removed.
- Gate poses nulled in track data.
- Training vs Competitive flight modes; a leaderboard; a code-audit policy.

**Standing rule for this plan — measure, never infer.** Two plans have already
been invalidated by trusting client comments and announcements over probe
output. Phase 0 is blocking for exactly this reason, and every constant below
is provisional until it appears in `docs/sim_findings2.md`.

**Action item, out-of-band:** obtain the updated technical spec and drop it in
`docs/`. It should settle the run cap, the attempt limit, how a Competitive
flight is started, and whether collisions carry a time penalty. Several
decisions below are pinned to those answers.

---

## 1. Observability — the real technical problem

Assuming the announcement holds, this is the signal budget and what each
signal can actually determine:

| Signal | Rate | What it makes observable |
|---|---|---|
| `HIGHRES_IMU` (accel, gyro) | ~47–100 Hz | **Attitude roll/pitch** (gravity reference), angular rate, gyro bias. **Not** position or velocity. |
| FPV camera, 640×360 | ~30 Hz unique | **Gate-relative 6-DoF pose** via PnP on a known-size square. The only absolute spatial reference. |
| Race status (`ENCAPSULATED_DATA`) | ~4 Hz | `active_gate_index` (**authoritative pass confirmation**), `last_gate_race_time` (ns, per-gate splits), `is_finished`, timers. |
| Track data | at start/reset | `num_gates` at minimum; poses if not nulled. |
| `ACTUATOR_OUTPUT_STATUS` | ~94 Hz | Echo of our own command. Weak thrust proxy only. |
| `COLLISION` | event | Contact events, threat level, impulse. |

Three consequences drive the whole architecture:

1. **Roll and pitch are observable; yaw about gravity is not.** There is no
   magnetometer. Absolute heading will drift on IMU alone — but it is
   observable from any gate sighting, and *relative* heading is all the
   guidance law needs.
2. **Position and velocity are not observable from the IMU.** Double
   integration diverges in seconds. Every spatial fix must come from the
   camera.
3. **Therefore the estimator must be gate-anchored**, not global. Between
   sightings it dead-reckons; each sighting re-anchors it. We never need, and
   never build, a global map.

The gates make this tractable: a **known-size square** (1.5 m inner / 2.7 m
outer) under **known intrinsics** (`fx=fy=320`, `cx=cy=320,180`, no
distortion) gives full relative pose from four corners. That is the entire
localisation problem.

---

## 2. Strategy

**Fly gate-relative, on velocity commands, and never stop.**

The VQ1 stack's shape survives; three of its five subsystems are replaced.

```python
run_pipeline(
    config_path,
    perception=GateDetector(...),        # Phase 3 — corners -> PnP -> relative pose
    estimator=VisualInertialEstimator(...), # Phase 4 — IMU propagation + gate fixes
    planner=GateRelativePlanner(...),    # Phase 5 — chase the next gate, carry speed
    controller=CascadeRateController(...),  # KEPT — validated on the real sim
    mission=VQ2Mission(...),             # Phase 6 — lifecycle, modes, recovery
)
```

### The key simplification: command velocity, not position

VQ1 flew position waypoints in a global NED frame. With a drifting local
frame that is the wrong primitive — position error against a drifting origin
is meaningless, and the outer P loop fights the drift.

Instead, the planner emits a **desired velocity vector + yaw**, computed
directly from the current gate-relative pose, and we use only the
controller's **middle loop** (velocity PI-D → tilt + thrust) and inner loop
(attitude → body rates). The outer position loop is retained solely for
hover, takeoff, and recovery, where holding a spot is the actual intent.

This is simpler *and* faster *and* drift-immune. It requires one small,
additive change to `Setpoint`/`CascadeRateController`: an optional
velocity-vector mode alongside the existing position mode.

### What we are deliberately NOT building

Named explicitly so scope cannot creep:

- No SLAM, no loop closure, no global map, no bundle adjustment.
- No learned gate detector unless classical CV is proven inadequate on the
  real corpus (Phase 3 decision point, with a hard gate).
- No trajectory optimiser. Guidance is a closed-form pursuit law.
- No multi-gate geometric reconstruction. One gate at a time, plus a
  look-ahead cue.

### Legacy: what is kept, replaced, and deleted

Do **not** delete anything until Phase 0 reports — if the gate map survives on
3391 as it did on 3390, `WaypointPlanner` becomes a powerful accelerator
rather than dead weight.

| Component | Disposition |
|---|---|
| `MAVLinkBridge`, `VisionBridge`, `VehicleState`, telemetry/logging, `settings` | **Keep unchanged.** Validated, protocol-correct. |
| `CascadeRateController` | **Keep**, extended with velocity-setpoint mode. Real-sim validated. |
| `tools/probe.py` | **Keep.** Phase 0 depends on it. |
| `tools/flight_check.py` | ~~Keep~~ **Deleted with the Phase 0 cleanup (2026-07-27):** it was built entirely on `PoseTelemetryEstimator` + position telemetry, neither of which exists on 3391. A VQ2 equivalent (vision-loop flight check) belongs to Phase 7. |
| `tools/fake_sim.py` | **Rebuild** (Phase 1) — new telemetry budget + real projective camera. |
| `PoseTelemetryEstimator` | **Delete** once Phase 0 confirms the streams are gone. Superseded by Phase 4. |
| `WaypointPlanner`, `VQ1Mission`, `tools/run_vq1.py`, `config/real.toml` | **Delete after Phase 0**, unless the map survives. Fold `real.toml`'s measured constants into `default.toml`. |
| `tests/test_planner.py`, `test_mission_vq1.py`, `test_estimator.py` | Replaced alongside their subjects. |

---

## 3. Definition of done

A Competitive flight launched with one command, zero human input after launch,
ends with `stop_reason == "race_finished"`, all gates passed, and a recorded
time that sits in the **top 10** of the VQ2 leaderboard — reproduced cleanly
enough that the submitted time is not a fluke (Phase 9).

---

## Phase 0 — Measure `AIGP_3391` (BLOCKING, one session)

Nothing below this line is safe to build until this phase reports. `probe.py`
already measures everything needed; budget one focused sim session.

- `--duration 60` → surviving message set and rates; `num_gates`; camera
  cadence and resolution; collision channel.
- `--reset-check` → does track data still arrive at race start / reset, and
  are the per-gate poses **real or nulled**? This single answer decides
  whether `WaypointPlanner` lives or dies.
- `--control-check` / `--thrust-check` → does bit-16 rad/s still hold; hover
  thrust (VQ1: 0.266); rate tracking gains (~0.73); and critically **whether
  the left-handed convention maps still apply**. With `ODOMETRY` gone,
  `quat_signs` is meaningless and `gyro_signs`/`rate_signs` must be re-derived
  against **accelerometer gravity**, which becomes the only absolute attitude
  reference. Getting this wrong caused both logged runaways in VQ1.
- `--save-frames` → **capture a real frame corpus in the VQ2 environment.**
  This is the highest-value artefact of the session: approach, centred,
  edge/partial, no-gate, and motion-blurred views. Everything in Phase 3
  depends on it.
- Manually record: how a **Training** flight is started vs a **Competitive**
  one, whether resets are available in each, the run cap, the attempt limit,
  the gate count, and the approximate course length.

**Gate:** `docs/sim_findings2.md` written from real output, with the VQ1-vs-VQ2
delta explicit; a frame corpus saved under `runs/corpus_3391/`; and a recorded
decision on the map-survives branch.

---

## Phase 1 — `fake_sim` v3 + a real synthetic camera

The highest-leverage investment in this plan. Today's synthetic camera
(`tools/fake_sim.py:644`) draws a centred square scaled by range — it has **no
projective geometry**, so it cannot validate a detector or PnP. Every
perception iteration would otherwise cost a live sim session.

- Mirror the measured 3391 telemetry budget: emit only what Phase 0 saw, at
  the rates it saw. Delete the streams 3391 no longer sends.
- Fold in the measured constants (hover thrust, rate gains, conventions) and
  retire `config/real.toml`.
- **Render gates properly:** project the 3D gate quads through the real
  intrinsics with the real camera extrinsics (20° up-tilt, same origin as
  body), with correct occlusion ordering and off-centre/partial gates. It
  need not be photorealistic — it must be *geometrically* exact, because its
  job is to provide ground truth for pose error.
- Expose ground-truth pose alongside each rendered frame so tests can score
  detector and estimator output numerically.
- Model a multi-gate course with turns, not VQ1's straight line.

**Tests:** projection unit tests (a gate at a known pose lands on known
pixels); round-trip test (render → detect → PnP recovers the pose within
tolerance); telemetry-budget assertions.

**Gate:** probe output against `fake_sim` v3 matches the shape of the real
Phase 0 output; render→PnP round-trip closes on synthetic frames.

---

## Phase 2 — `AttitudeFilter` (IMU-only attitude)

- Complementary / Mahony filter: gyro integration corrected toward the
  accelerometer gravity vector, with online gyro-bias estimation.
- Gate the gravity correction on `| |a| − g |` being small — during hard
  acceleration the accelerometer is not a gravity reference, and blindly
  trusting it is a known failure mode.
- Yaw: integrate gyro only, and expose it as a **relative** datum. Do not
  pretend it is absolute; Phase 4 corrects it from gate sightings.
- Re-derive the sign conventions against gravity (Phase 0 input) and keep
  them as identity-default config maps, as VQ1 did.

**Tests:** synthetic IMU traces (static tilt, pure rotations, coning); recovery
from an injected bias; correct rejection of accelerometer updates under high
acceleration; replay of a real logged `telemetry.jsonl` IMU stream.

**Gate:** roll/pitch error < ~2° over a 60 s fake_sim flight including
aggressive manoeuvres; bias converges; no divergence under sustained
acceleration.

---

## Phase 3 — `GateDetector` + PnP (perception)

The single largest source of risk, because VQ2's environment is announced as
"visually complex" where VQ1's was "high-contrast, desaturated".

**Pipeline:** segment gate candidates → extract quadrilateral → refine four
corners sub-pixel → PnP against the known square → relative pose + confidence.

- Start classical: colour/saturation/brightness segmentation, contour
  extraction, quad fit with rectangularity/area/aspect ranking. Check the
  Phase 0 corpus for whether VQ1's glowing frame and blue course ribbon
  survive into the new environment.
- **Resolve the square's 4-fold rotational ambiguity** using the gravity prior
  — gates are upright, so the solution whose "up" aligns with estimated
  gravity wins. Cheap and robust.
- Prefer the **inner 1.5 m square** if it is cleanly detectable (sharper
  edges), else the 2.7 m outer boundary; whichever is used must be consistent
  or the range scale is wrong.
- Output a proper `GateDetection`: corners, centre, relative pose, apparent
  size, confidence, `frame_id`, `sim_time_ns`. The current pose-only
  placeholder (`src/aigp/perception/__init__.py:11`) is insufficient.
- Build `tools/eval_perception.py` — run any `Perception` over a directory of
  frames, emit detections, overlays, and scores. Iterate in seconds, not
  flights.

**Decision point:** if classical CV cannot reach the gate below on the real
corpus, escalate to a small learned detector — but only then, and treat it as
a scoped sub-project with its own dataset and its own gate.

**Tests:** unit tests for pixel→bearing using spec intrinsics; PnP recovers
synthetic poses; corpus regression (detection rate, false-positive rate,
pose error vs hand-labelled or fake_sim ground truth).

**Gate:** on the real corpus, ≥ 95 % detection on frames where a gate is
clearly visible, < 1 % false positives on no-gate frames, and translation
error < 10 % of range at ≤ 15 m on synthetic ground truth.

---

## Phase 4 — `VisualInertialEstimator` (gate-anchored)

- Propagate position/velocity from IMU specific force rotated by the Phase 2
  attitude, in a **local frame** whose origin is arbitrary but consistent.
- **Correct on every gate detection:** the PnP pose plus the gate's known
  geometry re-anchors position and yaw. A simple EKF (or even a well-damped
  complementary blend) is enough — resist the urge to build more.
- Track and expose **fix age** and drift covariance. The planner must know
  when the estimate is stale, because at speed a 1 s vision gap is metres of
  uncertainty.
- Handle the vision gap explicitly: while passing *through* a gate it fills
  the frame and then vanishes, so the estimator flies open-loop for a beat
  and must hand over cleanly to the next gate's first sighting.

**Blocking prerequisite — the pipeline currently discards detections.**
`src/aigp/pipeline.py:114` calls `estimator.update(snap, [])`, and `on_frame`
(`pipeline.py:94`) drops `process_frame`'s return value. Add a thread-safe
latest-detections holder written by the vision thread and read by the loop.
Small change; nothing in Phase 4 works without it.

**Tests:** on fake_sim v3, position error vs ground truth over a full course;
behaviour across a deliberate vision blackout; recovery after re-acquisition;
yaw drift bounded across a multi-turn course.

**Gate:** over a complete fake_sim course, position error stays within the
gate's inner half-aperture (0.75 m) at every gate plane, with no divergence
through blackouts.

---

## Phase 5 — `GateRelativePlanner` + velocity guidance

- **Pursuit law:** from the current gate-relative pose, command a velocity
  vector toward an aim point at the gate centre, biased along the gate normal
  so the crossing is perpendicular-ish. Speed from a per-leg cap.
- **Yaw** faces the flight direction, keeping the gate in frame — the camera
  is the sensor, so pointing it correctly *is* navigation.
- **Sequencing** on `active_gate_index` increments, exactly as VQ1 did — it is
  the only authoritative pass confirmation and it survives into VQ2. Count
  relative to the index at route start.
- **Search behaviour:** no gate visible → hold heading and continue at reduced
  speed on the last estimate; still nothing after a timeout → yaw-scan. Must
  never fly blind at full speed.
- **Miss handling:** crossed the plane with no index increment → decelerate,
  re-acquire, re-approach slower. Bounded retries, then a reasoned abort.

**Tests:** guidance unit tests (aim point and velocity direction across
relative geometries); full-course fake_sim run; injected miss recovered;
injected vision dropout survived.

**Gate:** all gates cleared on fake_sim v3 at a conservative speed, with an
injected miss and an injected dropout both recovered.

---

## Phase 6 — `VQ2Mission`

Reuse the VQ1 phase machine's shape — it worked — with VQ2's additions.

- **bringup** → telemetry + race status + gate count; validate perception is
  producing detections *before* committing.
- **hold** → zero commands until `sim_boot_time_ms >= race_start_boot_time_ms
  + start_margin_ms`, on received status only, never extrapolated. A false
  start is a DSQ; this logic is proven and should not be rewritten.
- **launch** → replaces VQ1's sedate takeoff. See Phase 8: the race clock runs
  from race start, so this is worth real seconds.
- **race** → planner/controller, per-gate splits recorded from
  `last_gate_race_time`.
- **recover** → tumble or sustained loss of vision → stabilise, re-acquire.
- **finish** → `is_finished` → hover briefly → stop.
- Distinct stop reasons: `race_finished`, `time_cap`, `link_loss`,
  `lost_visual`, `dsq_suspected`, `bringup_timeout`.
- **Mode discipline:** an explicit Training/Competitive switch. Anything
  developmental — resets, probes, experimental gains — is available in
  Training and **locked out in Competitive**.

**Tests:** end-to-end on fake_sim v3; each abort path forced.

**Gate:** full course end-to-end offline, every terminal path exercised.

---

## Phase 7 — First complete real run (correctness only)

Fly the real 3391 course, conservatively, on a **Training** flight. No speed
tuning. The only objective is `race_finished`.

Expect to discover that some Phase 0 constant moved — it happened twice in
VQ1. Keep the full run bundle for every attempt.

**Gate:** one complete Training run, all gates, `race_finished`, zero human
input.

---

## Phase 8 — The speed campaign (this is where the placing is won)

Only now optimise time. Each item is measurable against per-gate splits from
`last_gate_race_time`, which gives a per-leg profile of exactly where time
goes.

1. **Carry velocity through gates.** VQ1 slowed to 1.5 m/s at every plane.
   Continuous flight is the single largest win available.
2. **Cut the corners.** Bias the aim point toward the *next* gate rather than
   flying each gate's normal in and out, whenever the turn angle allows it
   within the aperture.
3. **Look ahead.** Acquire gate N+1 while still approaching gate N, so there
   is no acquisition stall after each pass.
4. **Fast launch.** VQ1's first gate came at 13.7 s of race time, most of it
   a 2 m climb and settle. Accelerate toward gate 0 as the climb happens.
   Several seconds, essentially free.
5. **Speed ladder with a repeatability gate at each rung.** Raise the cruise
   cap in steps (3 → 5 → 7 → 10 → 12 m/s, revised against the measured
   course), and require ~3 consecutive clean Training runs before the next
   rung. Record the split profile at each rung.
6. **Respect the measured physics.** There is significant vertical drag at
   speed and **no horizontal velocity damping** — the controller must brake
   actively, and braking distance grows quadratically. Higher cruise means
   earlier deceleration, not just a bigger number in the config.
7. **Watch perception degrade with speed.** At 10 m/s the drone covers 0.33 m
   per camera frame and motion blur rises. There will be a speed at which
   detection, not thrust, is the binding constraint — find it deliberately
   rather than by crashing into it.

**Strategy note — optimise best-of-N, not the average.** The leaderboard takes
your best run. If attempts are unlimited (confirm in the spec), the optimal
policy is to push speed until the per-run success probability falls to roughly
a third, and then take many attempts — *provided* every attempt is a Training
flight until you are ready to submit. If attempts are limited, invert this and
fly the fastest rung that is reliably clean.

**Gate:** a Training time that would place top-10 against the visible
leaderboard, achieved at least twice.

---

## Phase 9 — Competitive submission

- Freeze the code. No changes between the qualifying runs.
- Re-run the full offline suite and `ruff` clean.
- Submit Competitive flights at the fastest rung with proven repeatability —
  not the fastest rung ever achieved once.
- Keep every `runs/<timestamp>/` bundle.

**Gate:** a Competitive time on the leaderboard inside the top 10.

---

## Code integrity & fair play

The announced audit policy makes this a first-class engineering constraint,
not a footnote.

- **Never hardcode a gate map.** Gate geometry comes from the API or the
  camera, every run. This was already the VQ1 rule
  (`src/aigp/planning/__init__.py:189`) and it stays.
- **Resets are a Training-only tool.** VQ1's `run_vq1` sent
  `MAVLINK_CMD_SIM_RESET` (31000) on its own connection because the gate map
  only arrives at race start or after a reset. Self-resetting during a
  time-tracked Competitive run is exactly what a race director would scrutinise
  — it must be locked out in Competitive mode (Phase 6), and the sanctioned
  Competitive start path confirmed in Phase 0.
- **No reading sim memory, files, or process state; no modifying the sim.**
  Input is the documented MAVLink and camera interfaces, nothing else.
- **Our logging is an asset here.** Every run already writes full inbound
  telemetry, every outbound command, the config used, and a summary. That is
  a complete, timestamped audit trail — keep the bundles for every
  Competitive attempt.

---

## Risk register

| Risk | Impact | Mitigation |
|---|---|---|
| **Gate detection fails in the complex VQ2 environment** | Fatal — nothing flies | Corpus first (Phase 0), `eval_perception` harness (Phase 3), classical→learned escalation with a hard gate |
| Telemetry removal is *not* real (as on 3390) | Wasted effort | Phase 0 checks first; `WaypointPlanner` kept until then. A surviving map is a large accelerator, not a problem |
| Convention maps changed again with the build | Violent runaway | Re-derive against gravity in Phase 0; `flight_check` before any full run; conventions stay as config sign maps |
| Yaw drift on IMU-only between sightings | Wrong heading, missed gate | Yaw corrected by every gate fix; fix age exposed to the planner; yaw-scan search |
| Vision gap while passing through a gate | Open-loop at speed | Explicit blackout handling (Phase 4); look-ahead acquisition (Phase 8) |
| Perception becomes the speed limit before thrust does | Plateaued time | Find it deliberately on the ladder; consider raising the aim point tolerance rather than the speed |
| Run cap / attempt limit unknown | Wrong speed-risk tradeoff | Blocked on obtaining the updated spec; treat best-of-N policy as provisional |
| Course longer than VQ1 vs an 8-minute cap | Time-cap DNF | Measure course length in Phase 0; budget from race start, which includes the countdown hold |
| Collisions may carry a time penalty | Silent scoring loss | Unknown in VQ1 too; confirm in the spec. Until then treat contact as costly and fly clean |

---

## Build order

| Phase | Deliverable | Hard gate |
|---|---|---|
| 0 | Measure `AIGP_3391` + frame corpus | `sim_findings2.md` written from real output; map-branch decided |
| 1 | `fake_sim` v3 + projective camera | render→detect→PnP round-trip closes; probe shape matches real |
| 2 | `AttitudeFilter` | < ~2° roll/pitch over 60 s incl. aggressive manoeuvres |
| 3 | `GateDetector` + PnP + `eval_perception` | ≥ 95 % detection, < 1 % FP on the real corpus; pose error < 10 % of range |
| 4 | `VisualInertialEstimator` (+ pipeline detection plumbing) | error within 0.75 m at every gate plane over a full course |
| 5 | `GateRelativePlanner` + velocity guidance | all gates offline; injected miss and dropout recovered |
| 6 | `VQ2Mission` + one-command entry point | full course offline; every abort path exercised |
| 7 | First real Training run | `race_finished`, zero human input |
| 8 | Speed campaign | top-10-grade Training time, achieved twice |
| 9 | Competitive submission | top-10 leaderboard placement |

Each phase ends green only when its tests pass, `uv run python -m pytest` is
fully green, and `uv run ruff check src tests tools` is clean.

---

## Immediate next actions

1. **Obtain the updated VQ2 technical specification** and place it in `docs/`.
   Several decisions above are pinned to it.
2. **Run Phase 0** against `AIGP_3391` in a single session — and capture the
   frame corpus, which is the long pole for Phase 3.
3. Only then delete VQ1 legacy, per the disposition table in §2.
