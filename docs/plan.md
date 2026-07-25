# VQ1 Completion Plan — Clear Every Gate in `AIGP_VQ1_3390`

> **REVISION PENDING (2026-07-25, after live Session 1 on 3390).** This plan's core
> premise — "no attitude, no position, no odometry; vision + inertial only" — is
> **falsified by live measurement**: `ATTITUDE` (~115 Hz), `LOCAL_POSITION_NED`
> (~94 Hz) and `ODOMETRY` (~73 Hz) are transmitted again on 3390, with live, plausible
> values (see `sim_findings.md` §1). The reference-client diff missed this because the
> client never subscribed to those streams. Consequences, to be folded in properly
> after the Session 2 control-authority check: Phase 2 collapses to (near-)
> `PassthroughEstimator`; Phase 3 can close loops on real position/velocity; Phase 1
> perception is still required (gate poses are still nulled — vision must *find* the
> gates) but visual servoing gains pose ground truth. Camera is confirmed 30 Hz unique
> (each frame sent twice). Until the rewrite lands, read every "we have no
> attitude/position telemetry" claim below with this note in mind.
>
> **Session 2 addendum (2026-07-25, control authority measured — `sim_findings.md`
> §3):** the sim's **body-rate + thrust interface tracks exactly** (internal rate
> controller; always set bit 16 — the legacy scaling is inverted and ~2.6x);
> **velocity setpoints are broken** (undamped runaway, no braking — do not fly them);
> motors work. Attitude holds at zero rates but there is **no velocity damping** —
> the outer velocity/position loops are ours to build on the live pose telemetry.
> Phase 3 is therefore a cascaded position/velocity → rates+thrust controller.
> Reset (31000) is cheap and reliable. **num_gates = 6** (track data arrives at race
> start / after reset); whether gate poses are real or nulled is the top open
> question — if real, Phases 1/4 shrink dramatically.

**Goal:** Complete Virtual Qualifier 1. In a single uninterrupted, human-free run
against the `AIGP_VQ1_3390` simulator, fly the drone through **every gate of the race in
order** until `race_status.is_finished` is true. **Time is explicitly not a priority** —
reliability of completion is. We optimise for "finishes every time," not "finishes fast."

This document supersedes the previous (`AIGP_3364`) plan. That plan bet VQ1 was a
known-map waypoint problem needing no perception. **The `AIGP_3379` sim update invalidated
that bet** (see "What the sim update changed" below): the gate map and all pose telemetry
are gone. VQ1 is now a **vision + inertial** problem. This is a concrete, staged build
order with tests and a hard success gate for every step.

The subsequent `AIGP_VQ1_3390` update (2026-07-23) **did not change that strategy** — it
changed the *control interface*. See "The 3390 update" below.

---

## What the sim update changed (`AIGP_3364` → `AIGP_3379`)

Confirmed by diffing the reference client (`PyAIPilotExample` → `PyAIPilotExample-v2`),
by live probing, and by the current technical spec (`docs/260624_Technical_Spec_0003.pdf`).
The new VQ-style sim disables every telemetry stream the old plan depended on.
**All of this still holds in `AIGP_VQ1_3390`** — the v4 reference client carries the same
"telemetry has been disabled" / "gate poses nulled" annotations, byte-for-byte unchanged.

| Stream | `AIGP_VQ1_3390` status | What it broke |
|---|---|---|
| `ATTITUDE` | **disabled** | no orientation telemetry |
| `LOCAL_POSITION_NED` | **disabled** | no position/velocity feedback |
| `ODOMETRY` | **disabled** | `PassthroughEstimator` has nothing to forward |
| Track data: gate **positions, orientations, dimensions** | **nulled** ("no longer published") | the entire known-map waypoint strategy |

**What survives — our complete sensor & signal budget:**

- **`HIGHRES_IMU`** — body linear acceleration + angular rate (our only proprioception).
- **FPV camera** — forward-facing JPEG frames over UDP 5600 (`VisionBridge`, header
  `<IHHIIQ>`). Spec cadence is 30 Hz at 640x360. **The only exteroceptive sensor.**
- **Race status** (`ENCAPSULATED_DATA`, `<BQqqIq>`) — `active_gate_index`,
  `last_gate_race_time`, `race_start_boot_time_ms`, `race_finish_time_ns`,
  `is_active`/`is_finished`. The authoritative scoring signal still tells us which gate is
  next and when one is cleared. **We never have to *infer* a pass — but we must *find* the
  gate ourselves.**
- **Track data header** — `num_gates` may arrive even though per-gate poses are nulled,
  but the first real observe run reported `track header: 0 gate(s)`. Treat gate count as
  unavailable until a later real run proves otherwise.
- **`COLLISION`** — `id` (1001 = gate, 1002 = environment), `threat_level` (1–2),
  impulse magnitude (the `horizontal_minimum_delta` field, despite its name).
- **`ACTUATOR_OUTPUT_STATUS`** — motor outputs. **`HEARTBEAT`** — armed state.

**Control outputs available** (the v2 client demonstrates all three; Phase 0 confirms
which the sim actually honours and whether it stabilises internally):

- `SET_ACTUATOR_CONTROL_TARGET` — direct motor (the reference client's active default).
  **Argument order corrected in v4** — see "The 3390 update".
- `SET_ATTITUDE_TARGET` — attitude quaternion **or** body rates + collective thrust.
  **As of 3390, set type_mask bit 16 to get true rad/s body rates.**
- `SET_POSITION_TARGET_LOCAL_NED` — position and/or **velocity** setpoints (the v2 client
  shows a velocity-only example, "2 m/s forward").
- `COMMAND_LONG` arm/disarm; new sim-reset command `MAVLINK_CMD_SIM_RESET = 31000`.

**Known geometry / camera constants from `260624_Technical_Spec_0003.pdf`:**

- Camera: 640x360, pinhole, no distortion, `fx=320`, `fy=320`, `cx=320`, `cy=180`.
- Camera/body: same origin; camera is tilted 20° upward from body.
- Gate outer boundary: 2.7 m x 2.7 m x 0.26 m.
- Gate inner square: 1.5 m x 1.5 m x 0.26 m.
- Drone chassis: 0.28 m x 0.28 m x 0.16 m.

---

## The 3390 update (`AIGP_3379` → `AIGP_VQ1_3390`, 2026-07-23)

Confirmed by diffing the reference client (`PyAIPilotExample-v2` → `-v4`) and by
inspecting the two builds. The scope is **narrow but load-bearing**: the strategy is
unchanged, two send-path details are not.

**Telemetry: nothing changed.** `mavlink_rx.py`, `vision_rx.py`, `main.py`, `setup.py`
and `requirements.txt` are **identical** between v2 and v4. Attitude / local position /
odometry are still disabled, gate poses are still nulled, `COLLISION` is still there,
race status is still `<BQqqIq>`, the camera header is still `<IHHIIQ>`. Every Phase 0
finding in `docs/sim_findings.md` about *received* data carries over unchanged.

**1. `SET_ACTUATOR_CONTROL_TARGET` argument order was wrong in v2 (a bug fix).**
The v2 client — and, because we mirrored it, `MAVLinkBridge.send_motors` — passed
`(time_usec, target_system, target_component, group_mlx, controls)`. The pymavlink
signature is `(time_usec, group_mlx, target_system, target_component, controls)`, so
every motor command we have ever sent went out with `group_mlx=1`,
`target_system=191`, `target_component=0` — addressed to nothing. **Any earlier
conclusion that "motor control does not move the drone" is void; it was never tested.**
Fixed in `send_motors`.

**2. `SET_ATTITUDE_TARGET` body rates now have a real unit (the substantive change).**
Sim revision 3390 adds a **non-standard extension bit, value 16**, to
`type_mask`. Bits 8 and 16 are unused by the `ATTITUDE_TARGET_TYPEMASK` enum (which
defines only 1/2/4/64/128), so the sim repurposes bit 16 as an opt-in flag:

- **bit 16 set** → `body_roll/pitch/yaw_rate` are interpreted as documented physical
  **rad/s**.
- **bit 16 clear** → pre-3390 legacy scaling (units effectively undefined/uncalibrated).

The v4 client sets it (`USE_RAD_PER_SEC_BODY_RATES = True`, "Recommended for new
integrations"). `MAVLinkBridge.send_rates` now sends `128 | 16 = 144`. This matters
directly for Phase 3: a rate controller can now be designed in real units instead of
being empirically scaled against an unknown gain.

**Build artefacts.** `DCGame-Win64-Shipping.exe` grew ~7 KB and
`FlightSim-WindowsNoEditor.pak` grew ~633 KB (4.5738 GB → 4.5744 GB) — consistent with
a small code change plus added VQ1 track/environment content. **The pak change means the
Phase 1 frame corpus must be captured against 3390, not reused from 3379**; the VQ1
course content may not be identical.

**What this update does *not* change:** the sensor budget, the visual-servoing strategy,
the phase order, or any success gate below. Phases 1–6 stand as written.

---

## Strategy: VQ1 is now a visual-servoing problem

The drone must fly a known *number* of gates in a known *order*, but with **no map, no
position, and no attitude telemetry** — only a forward camera, an IMU, and a signal that
says which gate is next and when it's cleared. The only robust way to clear a gate you
cannot localise in world coordinates is to **fly toward its image**: detect the active
gate in the FPV frame, steer to centre it, drive forward through it, and use the sim's
`active_gate_index` increment to confirm the pass and switch to the next gate.

We therefore build, in dependency order:

1. **Perception** — detect the gate(s) in the FPV frame and output, per gate, a bearing
   (image offset → yaw/pitch error) and an apparent size (coarse range / time-to-pass).
2. **State estimation** — fuse IMU (and optical flow / gate cues) into a short-horizon
   estimate of body attitude and velocity, enough to *stabilise* and to *coast* through
   the brief window after a pass before the next gate is acquired. Scope depends on Phase
   0: if the sim stabilises internally and honours velocity setpoints, this stays light.
3. **Inner-loop control** — turn a desired body velocity / attitude into the setpoint type
   the sim honours, holding steady without position feedback.
4. **Visual-servoing guidance** — convert gate detections into velocity/yaw commands that
   thread the gate; search (yaw scan / hold) when the active gate is not yet in view.
5. **Mission** — sequence against `active_gate_index`, retry/search on a missed gate,
   handle collisions, finish on `is_finished`.

### Target pipeline wiring

```python
run_pipeline(
    config_path,
    perception=GateDetector(...),        # NEW — Phase 1 (was NoOpPerception)
    estimator=InertialVisualEstimator(...),  # NEW — Phase 2 (was PassthroughEstimator)
    planner=VisualServoPlanner(...),     # NEW — Phase 4
    controller=BodyVelocityController(...),  # NEW — Phase 3
    mission=RaceMission(...),            # UPGRADED — Phase 5
)
```

The `NoOpPerception` / `PassthroughEstimator` defaults are **no longer viable for VQ1** —
they were the old plan's foundation and now have no data to pass through.

---

## Cross-cutting constraints (unchanged, from the technical spec)

Every phase must respect these:

- MAVLink v2 over UDP; heartbeat ≥ 2 Hz (already handled by `MAVLinkBridge`).
- Command rate **strictly below 100 Hz** per the current spec. The existing config default
  is 100 Hz and should be lowered (for example to 90 Hz) before qualification-like runs.
- Physics at 120 Hz; run cap **8 minutes** — abort cleanly if exceeded.
- No GPS — local frame only. **The forward FPV camera is now the primary navigation
  sensor, not an unused extra.**
- **No human interaction during a timed run** (DQ otherwise). The whole run, from arm to
  finish, must be autonomous.
- Course is deterministic across runs — once a run works, it should keep working.

### Definition of done for VQ1

A run launched with a single command, against the real sim, ends with
`summary.json` reporting `stop_reason == "race_finished"`, `active_gate_index`
having advanced through every gate, and `race_status.is_finished == True` — with zero
keyboard input after launch. Reproduced on **≥ 5 consecutive runs** (Phase 6).

---

## Phase 0 — Ground-truth & connectivity probe (re-measure the new sim)

**Why first:** the old Phase 0 was never run against the real sim, and the update changed
the facts underneath every later phase. We must observe, against `AIGP_VQ1_3390`, exactly
what remains and how it behaves before building on it. Guessing wastes the most expensive
resource (sim time).

**Status after the 3390 update:** the *observe* half of Phase 0 is done and still valid
(§1–2 of `sim_findings.md`; telemetry is byte-identical in v4). The *control-authority*
half — §3, the single most important open question — was never completed, **and the two
send-path bugs above mean it could not have produced a valid answer.** Phase 0 is
therefore re-opened with a narrowed scope: re-run `--control-check` against 3390 with the
corrected `send_motors` and rad/s `send_rates`, and capture the frame corpus against the
new pak.

**Implementation**
- Update `tools/probe.py` for the new telemetry budget:
  - default observe mode (`uv run python tools/probe.py --duration 30`): report
    `bridge.metrics()` rates (expect IMU + race status + heartbeat, and **confirm
    attitude/position/odometry are absent**); print whether `num_gates` arrives and
    whether per-gate poses are nulled; print race status over time; count `COLLISION` and
    dump its fields.
  - **Camera check:** stand up the `VisionBridge` and report that frames decode. The spec
    says 30 Hz at 640x360; the first probe reported decoded frames at ~480-510 Hz.
    Our reassembly logic has since been checked line-by-line against the reference
    `vision_rx.py` (identical in v2 and v4) and is **functionally equivalent** — so the
    discrepancy is not a divergence from the reference. It is either a genuine
    uncapped-render stream or duplicate frames being counted twice.
    **Settle it cheaply:** count *distinct* `frame_id`s (and log min/max/gaps) rather than
    completed decodes. If unique-frame rate ≈ 30 Hz, we are decoding duplicates and should
    de-duplicate by `frame_id`; if it is ≈500 Hz, the stream really is uncapped and
    perception should sample it down rather than try to keep up.
  - **Frame corpus must be recaptured on 3390** — the pak changed, so 3379 frames are not
    a safe Phase 1 fixture set.
  - `--control-check` (**the key open unknown**): for each candidate setpoint
    type — `send_velocity_ned`, `send_rates` (rates+thrust), `send_motors` — command a
    gentle input and report, *from the camera and IMU* (we have no position telemetry),
    whether the drone responds and whether it **self-stabilises** (does a zero-velocity /
    hover-thrust command hold attitude, or does it tumble?). This decides how much of
    Phases 2–3 we must build ourselves.
    **Must be re-run on 3390 with the corrected send path** (both bugs above sat squarely
    in this check's send calls). Additionally, now that rates have a real unit, record the
    *observed gyro response to a known commanded rate* — commanding 0.5 rad/s should read
    back ≈0.5 rad/s on `HIGHRES_IMU` gyro if bit 16 is honoured. That single number both
    confirms the extension bit works and calibrates the Phase 3 rate loop.
    Worth also sampling bit 16 clear vs. set to see how large the legacy scaling error was.
  - `--advance-check`: arm, drive gently forward, and watch `active_gate_index` /
    `last_gate_race_time` to confirm the pass condition and that the index sequence is the
    fly order.
- **Phase 0b — make `fake_sim` a faithful `AIGP_VQ1_3390` mirror.** It currently emits
  odometry, local position, and full gate poses — all now *wrong*. Update it to: stop
  emitting the disabled streams (or emit them nulled exactly as the sim does), keep IMU +
  race status + (poseless) track header, model arming, and advance `active_gate_index`
  when the *commanded* state crosses a (sim-internal, not transmitted) gate plane. The
  camera is the hard part — see "Offline test strategy" below.

**Tests**
- `tools/probe.py` runs clean against the updated `fake_sim`, then against the real sim.
- No pytest assertions here; output is reviewed by hand and pasted into `sim_findings.md`.

**Success gate**
- A committed `docs/sim_findings.md` answering, with observed evidence:
  1. Exact surviving telemetry set + rates; confirmation that attitude/position/odometry
     are gone; whether any nonzero `num_gates` is available. First observe run: no
     attitude/position/odometry, camera decoded, and `track header: 0 gate(s)`.
  2. **Which control setpoint type actually moves the drone, and whether the sim
     stabilises internally** (the single most important finding — it sizes Phases 2–3).
     Measured on 3390 with the corrected send path, plus the commanded-vs-observed
     body-rate number that validates the rad/s extension bit.
  3. Camera: decoded frame evidence and what a gate looks like in-frame (the perception
     target). Resolution/intrinsics are known from spec; frame-cadence resolved by the
     unique-`frame_id` count.
  4. The precise `active_gate_index` advance condition and what `is_finished` looks like.
  5. Whether collisions reset / freeze / penalise, and whether a reset rewinds
     `active_gate_index`.
- `fake_sim` mirrors the new telemetry; probe produces a like-shaped report on both.
  `uv run pytest` and `uv run ruff check` stay green.

---

## Phase 1 — Gate detection from the FPV camera (perception)

**Why:** with gate poses nulled, the camera is the only thing that tells us where a gate
is. Everything downstream consumes its output. This is the load-bearing new subsystem.

**Implementation** (replace `NoOpPerception` with a real `Perception`)
- `GateDetector.process_frame(frame_id, image_bgr, sim_time_ns)` → zero or more
  `GateDetection{centre_px, bbox, confidence, apparent_size, est_bearing, est_range}`.
- Start with a **classical CV** detector (no training data, fast to iterate): the AIGP
  gates are visually distinctive (lit/coloured rectangular frames). Pipeline: colour /
  edge segmentation → quad/contour detection → rank candidates → pick the gate to fly.
  Convert the chosen quad's image centre to a bearing using the spec intrinsics
  (`fx=fy=320`, `cx=320`, `cy=180`) and camera 20° upward tilt. Use apparent size for a
  coarse range estimate against the known 1.5 m inner square / 2.7 m outer boundary, then
  calibrate the practical scale empirically in Phase 6.
- Camera intrinsics and gate dimensions go in `[perception]` config so tests and tuning do
  not hard-code them.
- Keep it deterministic and CPU-cheap (must run at camera rate without starving the
  command loop. Design for the spec's 30 Hz camera stream; investigate the current probe's
  much higher decoded-frame count separately).
- A learned detector (e.g. a small YOLO) is a **fallback** only if classical CV proves
  unreliable on real frames; deferred unless Phase 1's gate fails.

**Tests** (`tests/test_gate_detection.py`)
- Run the detector on **captured real-sim frames** from Phase 0 (committed as fixtures):
  assert it returns a plausible gate bbox/centre for frames with a gate, and nothing for
  empty frames. Tolerances on centre/size, not exact pixels.
- Pure-function tests for the pixel→bearing and size→range mappings against hand-computed
  values for the spec intrinsics and known gate sizes.

**Success gate**
- On a folder of real-sim frames spanning approach/centre/edge views, the detector finds
  the gate with the correct rough centre and size on the large majority, with few false
  positives on empty frames. Bearing/range mappings unit-tested. `ruff` green.

---

## Phase 2 — Inertial (+ visual) state estimation

**Why:** we have no attitude or velocity telemetry. To stabilise and to *coast* through
the brief blind window just after passing a gate (before the next is acquired), we need a
short-horizon estimate of body attitude and velocity from the IMU, optionally corrected by
visual cues (gate-relative motion / optical flow).

**Implementation** (replace `PassthroughEstimator` with `InertialVisualEstimator`)
- Integrate `HIGHRES_IMU` gyro for attitude and accel (gravity-compensated) for a
  short-horizon body-velocity estimate; bound drift with complementary/Mahony-style
  attitude filtering using the accelerometer gravity vector.
- Optionally fuse a visual velocity cue (gate-corner motion or sparse optical flow) to
  arrest translational drift over longer blind windows.
- **Scope is set by Phase 0:** if the sim stabilises attitude internally and honours
  velocity setpoints, this collapses to "estimate body velocity + heading well enough to
  servo," and full attitude estimation/stabilisation is unnecessary. Build the minimum the
  control authority finding requires — do not build a full VIO/EKF speculatively.
- Output `StateEstimate` with the fields downstream control/guidance actually use
  (attitude or heading, body velocity, confidence), `None`/low-confidence when unobserved.

**Tests** (`tests/test_estimator.py`, no network)
- Feed synthetic IMU streams (pure rotation, constant accel, gravity-only) and assert the
  estimated attitude/velocity tracks ground truth within tolerance and that drift stays
  bounded under the gravity correction.
- If a visual cue is fused: feed synthetic flow + IMU and assert velocity error shrinks
  versus IMU-only.

**Success gate**
- On synthetic IMU (and optional flow) sequences with known ground truth, attitude/heading
  and body-velocity estimates stay within tolerance over a multi-second window without
  unbounded drift. Tests + `ruff` green.

---

## Phase 3 — Inner-loop control without position feedback

**Why:** "fly toward the gate" reduces to "command and hold a desired body velocity /
heading." We need one component that turns a desired motion into the setpoint type the sim
honours (Phase 0) and holds steady — no orbiting, no tumbling — using only the Phase 2
estimate, since there is no position telemetry to close on.

**Implementation** (new `Controller`)
- **Default path:** if Phase 0 shows the sim honours velocity setpoints and self-
  stabilises, `BodyVelocityController` is a thin mapper: desired (forward speed, lateral,
  vertical, yaw-rate) → `SET_POSITION_TARGET_LOCAL_NED` velocity (or body-frame
  equivalent). Keep it if it meets the gate.
- **Fallback path (if the sim only honours attitude/motor):** a cascaded loop — desired
  velocity → desired attitude (tilt) + thrust → `send_rates` (rates+thrust) or
  `send_motors`, using the Phase 2 attitude/velocity estimate. As of 3390 the rate
  command is in **true rad/s** (extension bit 16), so this loop can be designed against
  physical units rather than an empirically-fitted unknown gain — a meaningful
  simplification versus what this plan originally assumed. Include speed caps
  (small — reliability over speed), a "hold/hover" command for the search and post-pass
  phases, anti-windup on any integral term, and a defined command-loss hold.
- All gains/caps in `[control]` config — no code edits to tune.
- Pure helper `hover_command()` and a `command_loss_hold` behaviour.

**Tests**
- Unit (`tests/test_controller.py`): feed synthetic estimates + desired velocities; assert
  the emitted setpoint points the right way, saturates at the cap, and that a hover command
  produces a stable hold (zero net commanded velocity). No network.
- Closed-loop offline: with the dynamics-integrating `fake_sim` (Phase 0b), command a
  velocity step and a hover and assert the simulated body velocity converges and holds
  without sustained oscillation.

**Success gate**
- Offline (`fake_sim` with integrated dynamics) and on the **real sim**: from a hover, a
  commanded gentle forward translation is achieved and then a hover command brings the
  drone to a stable hold (no visible drift/tumble/oscillation) for ~10 s, autonomously.
  Config-tunable. Tests + `ruff` green.

---

## Phase 4 — Visual-servoing guidance (thread the gate)

**Why:** tie perception to control — convert "the active gate is *there* in the image"
into a velocity/heading command that flies *through* it, plus the search behaviour for
when the active gate is not yet in view.

**Implementation** (new `VisualServoPlanner` implementing `Planner`)
- Consume the latest `GateDetection` for the gate the sim says is active
  (`race_status.active_gate_index`) and the Phase 2 estimate.
- **In view:** command yaw / lateral / vertical to drive the gate centre to the image
  centre, and a forward speed scaled down as apparent size grows (slow as we approach so we
  pass cleanly, not clip). Hold a small forward bias so we keep penetrating the gate plane.
- **Post-pass coast:** for a brief window after a detected pass (size blooms then the gate
  leaves frame), coast forward straight using the Phase 2 estimate until the next gate is
  acquired.
- **Search (gate not visible):** yaw-scan (and gently hold altitude) to reacquire; bounded
  scan, then a fallback slow climb/descend to widen the view. Because time is not scored,
  patient search is the correct trade.
- **Retry-on-miss (key VQ1 robustness):** if `active_gate_index` does **not** advance when
  we expected a pass (clipped or flew wide), do not continue — re-enter search for the same
  active gate and re-approach, bounded retries, then a slower centred re-approach.
- Yaw always faces the target so the forward camera keeps the gate in view.
- All gains/speeds/search & retry params in `[planning]` config.

**Tests**
- Unit (`tests/test_visual_servo.py`): drive the planner with synthetic detection +
  estimate sequences; assert it commands toward an off-centre gate, slows as size grows,
  enters search when detection is absent, and triggers re-approach when a pass fails to
  advance the index.
- Integration: with a `fake_sim` that synthesises detections (see offline strategy), run
  perception→estimator→planner→controller and assert the simulated drone advances
  `active_gate_index` through the course.

**Success gate**
- On the synthetic-detection `fake_sim` course, guidance drives `active_gate_index`
  monotonically to the final gate, recovers a deliberately injected miss via search +
  re-approach, and never issues an unsafe (uncapped) command. Tests + `ruff` green.

---

## Phase 5 — Mission orchestration: full autonomous run

**Why:** one entry point that runs arm → wait-for-start → fly-all-gates → finish with no
human input and a structured summary — the VQ1 deliverable.

**Implementation**
- Upgrade `RaceMission`:
  - **Bring-up:** wait until camera frames and race status are flowing; confirm armed +
    whatever offboard/mode handshake Phase 0 revealed.
  - **Start:** wait for `race_status.is_active`, holding a stable hover (Phase 3) so the
    drone stays controlled and the camera sees the first gate.
  - **Fly:** rely on `VisualServoPlanner`; mission tracks gates-passed (via
    `active_gate_index`) for the summary.
  - **Finish:** stop with `stop_reason = "race_finished"` on `race_status.is_finished`.
  - **Safety / terminal conditions:** abort cleanly on (a) 8-minute cap → `"time_cap"`;
    (b) sustained link loss → `"link_loss"`; (c) `COLLISION` per Phase 0 findings — if a
    clip resets the run, detect the `active_gate_index` rewind and restart cleanly; if it
    penalises, continue; (d) estimator divergence / prolonged no-detection with no progress
    → safe hover then `"diverged"`/`"lost"`. On abort, command hover/zero velocity, then
    disarm.
  - **Summary:** extend `summary.json` `metrics` with `gates_total` (from `num_gates` if
    available, else inferred), `gates_passed`, `final_active_gate_index`, `finished: bool`,
    per-gate pass timestamps.
- Wire the real subsystems into `pipeline.py` (or a thin `tools/run_vq1.py`) so a single
  command runs the VQ1 stack against the configured sim URL.
- Periodic human-readable progress line (`gate i/N, detection conf, search/approach`) for
  monitoring only — not interaction.

**Tests**
- `tests/test_vq1_end_to_end.py`: spawn the synthetic-detection `fake_sim` with a
  multi-gate course, run the full stack via the real entry point, assert `summary.json`
  shows `finished: True`, `gates_passed == gates_total`, `stop_reason == "race_finished"`.
- Abort-path tests: force a time cap and a simulated link loss; assert the corresponding
  `stop_reason` and that the drone is left disarmed/holding.

**Success gate (THE VQ1 GOAL)**
- A single command against the **real `AIGP_VQ1_3390` sim** produces a run where every gate is
  cleared, `race_status.is_finished` is true, and `summary.json` reports
  `stop_reason == "race_finished"` with `gates_passed == gates_total` — start to finish
  with **no human interaction**, within the 8-minute cap. Offline end-to-end + abort tests
  pass in CI; `ruff` green.

---

## Phase 6 — Robustness, tuning & repeatability

**Why:** the course is deterministic; a real pass must be *repeatable*, not a fluke.

**Implementation / activities**
- Run the real-sim VQ1 run repeatedly; capture every `runs/<timestamp>/` (including saved
  frames + detections) for diffing.
- Tune perception thresholds for the real lighting/track; tune the size→range scale and
  the approach slow-down so we pass centred, not clipping.
- Tune search/re-approach so a missed gate reliably recovers within the cap.
- Confirm collision handling holds under real misses; confirm total run time stays under
  8 minutes even with retries.

**Success gate**
- **≥ 5 consecutive** real-sim runs finish with `stop_reason == "race_finished"` and all
  gates passed, each within the 8-minute cap, with no human input and no code changes
  between runs. This certifies VQ1 complete.

---

## Offline test strategy (the camera makes this harder than before)

`fake_sim` can faithfully replay MAVLink (IMU, race status, arming, collisions) and
integrate commanded dynamics — but it **cannot easily render a photorealistic gate** for
the perception path. So we split offline testing:

- **Perception (Phase 1):** test against **captured real-sim frames** committed as
  fixtures. This is why Phase 0 must save a frame corpus.
- **Estimation / control / guidance / mission (Phases 2–5):** test against `fake_sim`,
  which integrates commanded dynamics and **synthesises `GateDetection`s** from the
  (internally known) gate geometry and the simulated pose — i.e. it injects *detections*,
  not pixels, so the closed loop is exercisable without rendering.
- The real camera + real detector are only validated together on the **real sim** (Phase
  1 gate on captured frames, then Phases 4–6 live).

Every real-sim and offline run still writes a `runs/<timestamp>/` bundle (telemetry,
commands, summary, and now saved frames/detections) — the replay substrate for regression.

---

## Explicitly out of scope for VQ1 (deferred to later qualifiers)

- Known-map / absolute-NED waypoint flying — **no longer possible** (no map, no position).
- Full metric VIO / SLAM / EKF mapping — build only the short-horizon estimate Phase 0
  shows control needs; defer global consistency.
- Learned gate detectors — only if classical CV fails Phase 1's gate.
- Racing-line optimisation, minimum-time trajectories, obstacle avoidance beyond flying
  the visible gate corridor.

---

## Risk register (new sim, new failure modes)

- **Gate not reliably detectable.** Lighting, motion blur, or partial views break the
  classical detector → escalate to a learned detector (Phase 1 fallback). Phase 0's frame
  corpus surfaces this early.
- **Sim does not self-stabilise / ignores high-level setpoints.** If only motor/attitude
  control is honoured, Phases 2–3 grow into full attitude estimation + stabilisation —
  Phase 0's control-authority check flags this before we build guidance.
- **IMU-only drift in the blind window.** If the post-pass coast drifts too far to
  reacquire the next gate, add the visual-velocity cue (Phase 2) or shorten the blind
  window with a wider search.
- **Losing the gate right after passing.** The next gate may be off-axis; the yaw-scan
  search must reacquire reliably — the dominant Phase 4/6 tuning risk.
- **Camera latency / frame rate too low** for the command loop. Phase 0 measures it; if
  low, slow the approach speed (time isn't scored) to keep control stable.
- **Collision = hard reset.** If a clip rewinds `active_gate_index`, the mission must
  detect the reset and restart cleanly (Phase 5 terminal handling).
- **Further sim revisions mid-build.** Two updates (3379, 3390) have landed during this
  project, and each invalidated work. Mitigation: keep the reference-client diff
  (`PyAIPilotExample-vN`) as the first thing checked on any new drop, keep our send path a
  thin, auditable mirror of it, and keep sim-revision-specific constants (like the rad/s
  extension bit) named and commented so the next delta is a one-line change.
- **The VQ1 track content changed in 3390** (pak grew ~633 KB). Gate appearance, lighting,
  or course layout may differ from 3379 — do not carry perception tuning or frame fixtures
  across the revision boundary without re-validating.

---

## Build order & dependency summary

| Phase | Deliverable | Hard gate |
|---|---|---|
| 0  | Re-measured `tools/probe.py` + camera/frame corpus, `docs/sim_findings.md`, `AIGP_VQ1_3390`-faithful `fake_sim` | New sim facts documented; probe runs on real sim + `fake_sim` |
| 1  | `GateDetector` (FPV gate detection) | Detects gate on real-sim frame corpus; bearing/range maps unit-tested |
| 2  | `InertialVisualEstimator` | Attitude/heading + body-velocity tracks synthetic IMU within tolerance, bounded drift |
| 3  | Inner-loop `Controller` (velocity or attitude/motor) | Hover hold + gentle translate, no position feedback, real sim + offline |
| 4  | `VisualServoPlanner` + search/retry | All gates cleared on synthetic-detection `fake_sim`; injected miss recovered |
| 5  | Upgraded `RaceMission` + entry point | **Real sim: every gate cleared, `is_finished`, no human input** |
| 6  | Tuning | **≥5 consecutive clean real-sim completions** |

Each phase ends green only when its tests pass, `uv run pytest` is fully green, and
`uv run ruff check src tests tools` is clean.
