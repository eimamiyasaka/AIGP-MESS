# Sim Findings — `AIGP_3391` (VQ2 Phase 0)

Measured ground truth from the live VQ2 simulator, captured with `tools/probe.py`
on **2026-07-27** in one session (five probe runs, in order: `--duration 60
--save-frames`, `--reset-check`, `--thrust-check`, `--control-check
--hover-thrust 0.266 --save-frames`, `--corpus-flight`). Every later phase of
`docs/plan2.md` depends on these facts. Facts here came out of probe output or
frame analysis of the captured corpus; anything still unmeasured is marked
**OPEN**.

Session context: mid-session connect first (hence 0 gates in §2 step 1 — that
part is expected), then resets. All runs were in the default sim state; no
Training/Competitive UI selection was exercised (see §8).

---

## 1. Telemetry budget — the removal is REAL this time

60 s observe (`runs` connect ~09:00 sim uptime; steady state):

| Message | Rate | Notes |
|---|---|---|
| `ATTITUDE` | **ABSENT** | present at ~115 Hz on 3390 |
| `LOCAL_POSITION_NED` | **ABSENT** | present at ~94 Hz on 3390 |
| `ODOMETRY` | **ABSENT** | present at ~73 Hz on 3390 |
| `HIGHRES_IMU` | ~83–87 Hz | only inertial source now; rest gyro exactly 0.000 |
| `ACTUATOR_OUTPUT_STATUS` | ~93.5 Hz | command echo (idle rpm 0.05) |
| `ENCAPSULATED_DATA` (race status 0x01) | ~4.0 Hz | struct unchanged, fields live |
| `HEARTBEAT` | ~9.9 Hz | armed reflected as before |
| `TIMESYNC` | ~9.1 Hz | |
| `DATA_TRANSMISSION_HANDSHAKE` | **ABSENT** | see §2 |
| `COLLISION` | event | threat-1 scrape spam confirmed alive (§6) |

Unlike 3390 (where the same "telemetry disabled" announcement was false), the
pose streams are **really gone**. `PoseTelemetryEstimator` has nothing to read:
the vision-inertial branch of plan2 §1–2 is **confirmed as the architecture**.

## 2. Track data — GONE ENTIRELY (the map-survives branch is DEAD)

`--reset-check`: reset accepted, auto-arm + countdown restart observed
(`race_start_boot_time_ms` → fresh value ~3.3 s out, `active_gate_index` 0,
`is_active` true). But over the 10 s post-reset window — where 3390 delivered
the full 6-gate map every time — **zero track data arrived**. No
`DATA_TRANSMISSION_HANDSHAKE` appeared in any run of the session (nor in the
60 s observe), and the track header stayed at 0 gates after every one of the
~15 resets across the session. This is not "poses nulled": the transmission
itself no longer happens.

Consequences:
- **`WaypointPlanner` is dead** as primary navigation (plan2 §2 disposition
  table applies: delete after Phase 0, fold `real.toml` constants forward).
- Gate **dimensions** can no longer be read from the track struct. VQ1's
  measured 2.72 × 2.72 outer (1.5 inner per spec) is the working assumption;
  the gates *look* identical (glowing square frame). **OPEN:** verify the
  absolute scale early in Phase 3/4 (e.g. IMU-integrated translation between
  two sightings, or apparent-size change over a short dead-reckoned approach).
- **OPEN:** whether a *UI-started* Training/Competitive flight transmits track
  data (this session only used MAVLink resets). Watch for it the first time
  the UI flow is exercised.

## 3. Control authority — send path intact, left-handed conventions PERSIST

All measured with `--control-check --hover-thrust 0.266` plus frame analysis
of the pulse corpus (`runs/corpus_3391_pulses`, 2333 frames spanning every
experiment; episode boundaries recovered by pad-view segmentation).

- **Bit-16 rad/s extension unchanged:** type_mask 144 → commanded 0.5 rad/s
  reads 0.443 on the gyro; mask 128 (legacy) → −1.139; legacy/rads ratio
  **−2.572** — byte-for-byte the 3390 behaviour. `send_rates` remains the
  flight interface.
- **Command→gyro gains (in the commanded frame):** roll **1.000**, pitch
  **0.998**, yaw **0.886**. Command and gyro agree in sign with each other on
  all axes — exactly as on 3390, where both were negated against true motion.
- **The left-handed negation is still there, on all three axes** (this is the
  trap that caused two VQ1 runaways; now confirmed by camera, the only
  absolute reference left):
  - **Yaw:** +0.5 rad/s commanded → scene pans so pillars march *right* through
    the image → camera yawed *left* → true yaw negative.
  - **Pitch:** +0.5 rad/s commanded → camera sweeps *down* to stare at the
    hangar floor → true nose-down → negative.
  - **Roll:** +0.5 rad/s commanded → world rotates *clockwise* in the image
    (floor bottom → left edge) → true roll left → negative.
  - Therefore `[control].rate_signs = [-1,-1,-1]` and
    `[estimation].gyro_signs = [-1,-1,-1]` **carry over from `real.toml`
    unchanged**. `quat_signs` is moot (no `ODOMETRY`).
- **Motors:** `send_motors` v4 arg order still correct (RPM echo matches);
  collective 0.32 lifts (|a| 12.09); front-pair-high differential → pitch gyro
  **−2.93 rad/s** (same sign/magnitude class as 3390's −3.2).
- **Velocity setpoints:** not re-characterised beyond a 2 s nose-forward probe
  (no position telemetry left to quantify the runaway). Standing VQ1 rule
  stays: **never fly them**.

## 4. Hover thrust ≈ 0.266 (unchanged from VQ1)

`--thrust-check` from rest (no position stream — airborne judged from |accel|
departing 1 g, the fallback validated against fake_sim):

- 0.10/0.15 pinned (|a| 9.81/9.80) → **0.20 read |a| 11.26** — a pad-edge
  slide/terrain-contact transient, the same artefact VQ1 Session 3b documented
  (sub-hover thrust slides the tilted drone off the ~19 m-elevated pad); not a
  liftoff → 0.25 pinned again (9.81) → **0.30 airborne, |a| 11.44 → hover
  0.257** → dwell at 0.257 read |a| 9.29 (still climbing, vertical drag)
  → refined **0.272**.
- Bracket **0.257–0.272**, consistent with VQ1's settled-hold **0.266**, which
  stays the working constant. Re-refine in the first closed-loop settled hover.
- Pad geometry/attitude unchanged: rest accel **(−3.00, −0.00, −9.34)**,
  |a| = 9.81 at the familiar **17.8° tilt**; auto-arm on; idle rpm 0.05;
  countdown ~3.3 s after reset; false-start hold logic behaved as on 3390.

## 5. Camera — unchanged transport, NEW environment

- 640×360 BGR, **~30 Hz unique, every frame transmitted twice** (~60 Hz
  decodes), sequential `frame_id`s, same JPEG chunking. De-dup by `frame_id`
  still mandatory.
- **The VQ2 course is an indoor hangar/warehouse**: dark scene, numbered
  "Station NN" pillars (numbers observed up to 28), overhead truss + glowing
  ceiling grid, parked fighter jets on the floor (obstacles!), yellow floor
  markings and painted aircraft outlines.
- **Gates are glowing red/orange square frames** (gate 0 carries an "AI-GP"
  banner); the **blue course ribbon survives from VQ1** and weaves between
  pillars at low altitude past multiple small red gates. High-contrast glow on
  dark background — favourable for classical CV — but there is red clutter to
  reject: red "E"-shaped signage next to gate 0, small red station markers,
  pink spheres flanking the pad view.
- The overhead pitch-pulse frames give a partial course overview: several red
  gates visible along one aisle. **OPEN:** total gate count and course length
  (count from the first flight's `active_gate_index`, or the UI).
- **Phase 3 corpus analysis (2026-07-28, offline — no new sim session):**
  - The gate glow **washes out toward pink/white at the core**: HSV saturation
    collapses (measured S p10 ≈ 70–90 on ring pixels at ~11 m), so an HSV red
    mask shatters the ring. Red-dominance (`R − max(G,B)`) segmentation holds.
  - The frame bars carry **dark decorations** ("AI-GP" lettering, checker
    bands) that flicker the ring topologically open frame-to-frame under JPEG
    noise, and the top bar can read almost entirely dark from below-gate
    viewpoints. Detection cannot rely on the aperture being an enclosed hole.
  - The red "E" signage next to gate 0 is a **detector-grade decoy**: it is a
    red frame structure genuinely enclosing dark windows, and produces a
    persistent low-confidence "gate" at ~30 m from the pad viewpoint
    (centre ≈ (427, 152) px). Phase 4 must associate detections against the
    predicted gate position rather than existence/confidence alone.
  - Gate 0 reads **~10.6–10.8 m from the pad** through the assumed intrinsics
    and assumed gate sizes (inner- and outer-square PnP agree with each other;
    absolute truth still open, §8.4).

## 6. Collisions

Threat-1 scrape spam is alive (229 events logged across the control-check's
ground episodes, id 1002 = environment, impulses 0.002–0.35 kg·m/s). Same
semantics as VQ1 assumed: threat-1 = contact noise, not terminal.

## 7. Frame corpus (Phase 3 input) — CAPTURED

| Location | Content |
|---|---|
| `runs/corpus_3391_pad/` | 117 static pad frames: gate 0 centred, ribbon, signage clutter |
| `runs/corpus_3391_pulses/` | 2333 frames through every control experiment: rotation sweeps, floor overviews, motion blur |
| `runs/corpus_3391_flight/` | 906 frames: takeoff, ~360° yaw scan (gates/pillars at every bearing), forward translation |

Filenames carry `frame_id` + epoch-ns timestamps; the corpus-flight console
output maps phases to `sim_boot_time_ms`.

## 8. OPEN items (need the sim UI / organisers — not measurable over MAVLink)

1. How a **Training** vs **Competitive** flight is started; whether resets are
   available in each; run cap; leaderboard display. **Attempt limit CLOSED
   (§13.4): spec §9.4 grants unlimited attempts.**
2. Whether a UI-started flight transmits track data (§2). **CLOSED (§13.4):
   spec §9.3 blocks GATE_INFO from Phase 2 — it will not, by rule.**
3. Total gate count / course length (§5) — falls out of the first full flight
   if not shown in the UI.
4. Absolute gate size (§2). **CLOSED (§13.1): inner 1.5 m / outer 5.35 m
   confirmed by offline replay across all bundles.**
5. Updated technical spec — still unpublished; plan2's resolution table stands.
6. The mid-flight `active_gate_index` 2 → 0 reset (§13.2) — what re-racks a
   race without a reset command?

## 9. Phase 4 notes (2026-07-29, offline — measured on fake_sim v3, not the live sim)

Dated here because plan2 assigns the §8.4 scale check to Phase 4 and these
numbers set expectations for the first real flight.

- **§8.4 scale-check method, built into `VisualInertialEstimator`**: between
  consecutive accepted gate fixes, the PnP range change is regressed against a
  DEAD-RECKONED range change (accel-only track, rebased at each anchoring —
  the vision-corrected velocity must not be used, fixes drag it toward the
  scaled velocity and the leak cancels the very factor being measured).
  `scale_stats()` reports (ratio, weight) per square ("inner"/"outer"); ratio
  = (actual gate size)/(assumed size). Offline validation: a deliberately
  wrong detector size (1.8 m configured vs 1.5 m rendered) reads
  1.20 ± 0.08 on a clean accelerate-then-cruise profile (unit test); across
  full racing courses with turns the inner ratio scattered 0.85–1.04.
  **Accuracy bound is attitude error**: a sustained tilt at near-hover |f|
  sits inside the Mahony trust gate (the Phase 2 unobservable hole) and
  G·eps pollutes the metric yardstick at ~0.17 m/s² per degree. For the real
  measurement, fly one straight, constant-speed, dead-reckoned approach and
  expect ~±10 % — enough to catch a wrong-square-class error (1.5 vs 2.72 or
  a metric/foot mixup), not a 5 % trim.
- **Through-gate vision blind zone ≈ 4.5 m**: with the 20° camera up-tilt, a
  gate at drone height sits ~116 px below image centre in level flight, so
  the aperture border-clips (Phase 3 correctly rejects it) once closer than
  ~4.5 m — ~1.0–1.5 s open-loop into EVERY crossing at 3 m/s. Geometry, not
  a render artifact; it will hold on the live sim. Crossing at constant speed
  keeps the window short — braking inside it both lengthens it and tilts the
  drone at near-hover |f|, feeding the attitude hole above (measured: braking
  approaches roughly doubled the at-plane error).
- **Full-course estimator error (fake_sim v3, 8 gates, 3 m/s crossings, one
  1.5 s injected mid-leg blackout)**: gate-relative position error at every
  gate plane 0.25–0.66 m (hard gate 0.75 m), fix age at the plane ~1.0 s.
  The local frame's ABSOLUTE datum random-walks by design (yaw datum wandered
  ~0.27 rad, common-mode z drifted ~0.05 m/s over 70 s) — gate-relative
  quantities are what stay tight, which is what gate crossing and the Phase 5
  planner consume.
- **Machine-load sensitivity (measured on the dev machine)**: with ~40 %
  background CPU load (Discord/Chrome/etc.), detector latency inflates from
  p95 ≤ 26 ms to p95 ~43 ms — past the 33 ms frame period — and Phase 3's own
  corpus latency regression fails on untouched code. Two estimator fixes keep
  the course gate met under that load: correction latency is compensated from
  `sim_time_ns` (clamp 0.3 s), and detections are rotated through the
  CAPTURE-time attitude from a ~0.7 s history — rotating a 150 ms-stale frame
  with the current attitude during a ~1 rad/s yaw slew misplaces a 10 m
  relative vector by up to a metre, and was the dominant load-dependent error.
  For Competitive attempts, run on a quiet machine anyway: the wall-clock
  budget is real.

## 10. Phase 5 notes (2026-07-29, offline — measured on fake_sim v3, not the live sim)

Everything below was measured while making the estimator-flown full course
pass (`tests/test_planner_full_course.py` — the first time the stack flies on
its own estimate; the Phase 4 course test was truth-guided). Each item cost a
failed course run to find.

- **Wide-σ misassociation is real and one fix is fatal.** After a long blind
  handover (est-flown wobble stretched one to ~2.7 s, σ_p ≈ 3.7), the
  association tolerance `1 + 3σ + 5 %·range` opened to ~13 m — wider than the
  fake_sim gate spacing (~14 m) — and a sighting of the NEXT gate associated
  with the current anchor: the anchored rel-error went 2.8 m → 20 m in one
  correction burst with σ collapsing to 0.3 (confidently wrong), the drone
  then faithfully flew to the phantom plane and DNF'd. Fix:
  `vio_assoc_tol_max_m = 6` caps the tolerance below plausible gate spacing;
  rejected sightings feed candidate clusters instead.
- **The association cap needs re-anchoring as its counterpart** or it
  deadlocks: an anchor wrong (or a datum drifted) beyond the cap rejects
  every genuine sighting into clusters, clusters only promote at a handover,
  and the wrong anchor holds forever while the planner searches blind
  (measured as a permanent-search DNF). Fix: a stale anchor (`vio_reanchor_s`
  = 2.5 s since the last accepted fix, with a cooldown) plus a ready cluster
  re-anchors the SAME index — but the qualifying test must be distance vs the
  UNCAPPED σ gate (`min(1 + 3σ_p, vio_reanchor_tol_max_m = 10)`), NOT plane
  side: on a turning course the next gate's look-through cluster sits BESIDE
  the current plane, and a plane-side filter promoted it during a miss
  recovery — the anchor teleported one spacing over and the drone chased a
  phantom (two identical DNFs). With σ small the gate is ~1.6 m and nothing
  can hijack; with σ large a distant recovery cluster is accepted, which is
  the point.
- **Back-face sightings grind the yaw datum.** Seen from BEHIND the plane
  (any miss recovery), the ring's PnP normal points the other way, the yaw
  innovation lands near ±π, and at 30 Hz the capped yaw steps rotate the
  datum at ~2.6 rad/s — fatal within a second. Fix (in `_correct`): innovation
  > π/2 → flip the measured normal (the position is still a valid sighting of
  the same gate).
- **Blind translation is unrecoverable in this sim.** Constant-velocity
  sliding/flight is invisible to the IMU (no damping ⇒ no decelerating
  specific force), so once vision is gone the velocity estimate is fiction
  and any translation command diverges truth from estimate without bound —
  observed as km-scale floor-scrape runaways from a single blind return leg.
  Planner consequences (all defaults in `gate_relative.py`): `fix_timeout_s`
  = 4 s gives up pursuit for a hold+scan; the miss return leg refuses to
  launch on a stale fix; search re-captures its hold point if the estimate
  jumps > 5 m in a tick (post-blackout corrections teleport the datum).
- **The estimator-flown takeoff/hover wanders.** Position-holding the local
  datum's random walk wobbles the pad hover by metres and delays the handover
  to gate-relative pursuit (where the estimate is actually tight). The
  takeoff settle is therefore loose (0.5 m) and time-capped (8 s) — get up,
  get out. Height is **1.5 m, deliberately below gate height**: with the 20°
  camera up-tilt a drone-height gate already sits near the image bottom, and
  one run climbed ~1 m high on estimator error and border-clipped the gate
  into a blind-start DNF — too high is as blind as too low. Phase 6's launch
  replaces this anyway.
- **Full-course result (the Phase 5 hard gate): three consecutive passes**,
  8/8 gates estimator-flown in 73.6–77.2 s race time at the 3 m/s
  conservative rung, each through a 1.5 s injected vision dropout AND an
  injected off-bound crossing (~3.8 m lateral vs the 3 m advancement bound) —
  miss detected via the `active_gate_index` non-increment, returned,
  re-approached at 0.6× speed, passed; recovery cost ~10–14 s on that split
  (gate 4→5: ~21 s vs ~8 s clean). Miss injection must be expressed in the
  ESTIMATE frame: the local yaw datum is an arbitrary rotation of truth's,
  and a truth-frame velocity command flies in the wrong direction entirely.

## 11. Phase 6 notes (2026-07-29, offline — measured on fake_sim v3, not the live sim)

Measured while making `VQ2Mission` + `tools/run_vq2.py` fly end-to-end through
`run_pipeline` and while forcing every terminal path
(`tests/test_vq2_end_to_end.py`).

- **Full-pipeline course (the Phase 6 hard gate): three consecutive
  `race_finished` runs via `run_vq2`**, 8/8 gates in 60.4 / 62.5 / 67.7 s race
  time, zero misses, splits from `last_gate_race_time`. The gate-0 split alone
  varies 9.0–16.2 s with takeoff-settle luck (the planner's loose climb often
  runs its full 8 s timeout — by design) — that spread is where Phase 8's
  "fast launch" seconds live.
- **The §10 blind-drift runaway, now traced end to end at mission level.** A
  1 Hz truth trace of a permanent-search run: the search HOLD looks perfect in
  the estimate (position frozen to ~0.1 m) while the TRUE state drifts away
  under a small unobservable attitude/thrust bias — |v| grew 0.33 → 7.2 m/s
  over ~60 s with no damping, the drone settled onto the floor and slid ~220 m
  away, σ railed at its 15 m cap, and every later gate-0 sighting fell outside
  the 6 m association cap. Nothing in the stack can recover this (velocity is
  unobservable without vision); the ONLY correct move is the mission's
  budgeted stop — `recover_budget_s` (20 s) → `lost_visual`.
- **After a frozen-index (false-start) crossing, a second gate attempt is
  structurally unlikely.** The first crossing ends in the through-gate blind
  window; with no index increment the estimator never hands over, the drone
  sits in the camera's ~4.5 m up-tilt blind zone exactly when re-acquisition
  matters (traced: d_gate0 stayed 3.5–4.5 m for the first ~8 s of search), and
  by the time it drifts clear the innovation exceeds the association cap →
  blind-drift regime. Consequence for the mission: a DSQ detector that waits
  for TWO misses never fires; `dsq_suspected` needs the pre-start evidence
  below.
- **Pre-start motion is observable on the raw IMU and is the DSQ
  discriminator.** A false start IS motion during the countdown, and the
  mission commands nothing before release. Rotation shows on the body rates,
  but a pure-translation hop/slide (the realistic pad mode — fake_sim trips
  at 5 cm / 0.10 rad) has ZERO body rates and shows only as the accel norm
  leaving the 9.81 rest signature (the tilted pad's rest accel (−3.00, 0,
  −9.34) also norms to 9.81). `VQ2Mission` senses both channels, 3 consecutive
  ticks, latching, on the RECEIVED countdown only; with the flag armed one
  frozen-index miss stops `dsq_suspected`, without it a quiet run's gate-0
  miss stays ordinary miss handling / `lost_visual`.
- **One clean pipeline run in ~6 missed gate 0 and entered the same blind
  deadlock** (takeoff timed out, one phantom-plane miss, 20 s search, stopped
  `lost_visual`). The stop ladder handled it correctly; note the per-run
  failure probability for Phase 7/8 planning — the best-of-N strategy in
  plan2 §Phase 8 already assumes exactly this.
- **Yaw rotation during the countdown preceded a vision-dead takeoff (n=1,
  mechanism unexplained).** A test variant that tripped the false start by
  rotating ~0.27 rad in place (instead of hopping) produced a run whose fixes
  died somewhere in hold/takeoff — pursue entered search at +1 s with
  `fix_age > 4 s` and zero misses. Not investigated further (the hop variant
  is the realistic one and behaves); if Phase 7 ever holds through a countdown
  with the drone rotated off its anchor-acquisition attitude, re-check.

## 12. First live run notes (2026-07-29, LIVE `AIGP_3391` — Training, `runs/20260729T112147Z`)

The first real Phase 7 attempt: reset → bringup anchored from the pad →
clean hold/launch → **gate 1 in 6.21 s race time** (faster than every
fake_sim gate-0 split) → struck the LEFT bar of gate 2 → tumbled → fell to
terrain → mission stopped `link_loss`. One gate, one crash, several measured
facts:

- **HIGHRES_IMU stops selectively after a terminal crash.** At t+34.1 s the
  IMU stream ceased COMPLETELY while `ACTUATOR_OUTPUT_STATUS` (92 Hz),
  heartbeat, timesync and race status all kept flowing to the end. The link
  is fine; the sim just stops exporting the IMU. Consequence: on 3391,
  `link_loss` (stale-IMU budget) doubles as the crash detector — do not
  "fix" a link_loss stop that follows a threat-2 hit.
- **Crash sequence, from the bundle:** threat-2 at t+22.0 (impulse 2.3
  kg·m/s, `altitude_minimum_delta` 5.5) = the gate-2 bar strike; threat-2 at
  t+27.2 (impulse 3.5, `altitude_minimum_delta` **23.5**) = the terrain
  impact after falling off the course shelf (~19 m pad elevation, §5).
  Neither impulse is destructive by itself (VQ1 measured 34 survivable); the
  tumble + fall is what ends the flight. Vision died in the tumble (planner
  search at t+28), IMU at t+34.
- **The gate-2 lateral error is UNDIAGNOSED — the bundle couldn't answer.**
  Candidates: assumed-gate-size scale error (§8.4, still unverified),
  real-camera estimator error at the plane (fake_sim's validated 0.25–0.66 m
  is an ideal-projective floor), or turn-geometry corner-cutting. The bundle
  recorded every MAVLink byte but nothing the estimator believed, no
  `scale_stats()`, no frames. Fixed in code the same day: `scale_check` in
  summary.json, a 2 Hz estimator/planner trace in run.log
  (`trace_interval_s`), and `run_vq2 --save-frames DIR` (Training-only, probe
  corpus format). **Do not fly attempt 2 without reading the scale_check.**
- **Roll-axis jank on the gate-1 leg:** command trace shows ±0.9 rad/s roll-
  rate swings at ~1 Hz around t+10–11.5, decaying — the velocity PI-D
  underdamped against real-camera velocity-estimate noise. Tune only AFTER
  the scale question is settled: a scale error corrupts the velocity blend
  and could itself be the oscillation.
- Live race-status cadence, countdown timing, auto-arm, and the start
  protocol all matched the §6 measurements — the mission's bringup/hold
  logic transferred unchanged.

**Attempts 2–3 (same day, `runs/20260729T114148Z` + `runs/20260729T114221Z`,
with the trace + frames + scale_check live). Both crashed; the instruments
found the causes:**

- **The 20° camera up-tilt bottom-clips a level-height approach from ~7–8 m
  out.** Measured twice in the traces (fix age growing monotonically from
  ~7 m range while ~0.5–1 m above gate centre) and CONFIRMED in the saved
  frames: the gate sits cut off at the bottom image edge, aperture ring
  incomplete, inner path blind. The geometry: at 7.5 m range, 0.55 m above
  centre, the gate needs 9.9° of below-axis view and the tilt leaves 9.4°.
  Blind approach → run 1 crossed its estimated plane uncounted (miss →
  search → the §10 blind drift, ending in a 17 m/s wall strike); run 2
  struck gate 3 on a leg that went blind right after handover. Fix (planner,
  validated offline): the APPROACH aim sits `approach_below_m` (0.8) below
  the centre — below the gate line the tilt works FOR the camera — clamped
  `floor_margin_m` above pad level, with vertical-priority velocity shaping
  (`vertical_gain`/`vertical_speed_max`) so the drone is under the line
  early in the leg, climbing through the centre from the switch.
- **The real course's gate 0 is LOW and close: centre ~0.65 m above pad
  level, ~10.7 m range** (anchor, repeatedly consistent across both runs).
  Fake_sim's 2–3.5 m-high gates never exercised the low-gate case.
- **The real gate portal is ~2x the VQ1 outer assumption.** §8.4 scale
  regression: inner ratio 1.028 (weight 6.6) — the 1.5 m aperture is right;
  outer ratio 0.509 (weight 6.9) → real outer ≈ 5.35 m (banner-topped, wide
  checkered columns — visible in the frames). Consequences: outer PnP
  ranges were ~2x wrong, and the detector's ring window (0.30–0.75 around
  the assumed 0.55 ratio) EXCLUDED genuine inner/outer pairs (real ratio
  ~0.28). `config/real3391.toml` carries the corrected `gate_outer_m = 5.35`
  + recentred window (PROVISIONAL — one run, weight ~7; re-check the
  scale_check every flight).
- **Short legs exist: gate 2 → gate 3 is ~7.7 m** (anchor-to-anchor). With
  the old blind-from-8-m geometry that whole leg was blind; even with the
  below-approach it is mostly switch/blind-zone — expect open-loop-ish
  crossings there and mind it in the Phase 8 speed ladder.
- **Post-collision the estimator is garbage by design** — crash accels
  integrate into 17–26 m/s velocity estimates and the position rockets away
  (est. −51 m in 4 s while tumbling). Decision (owner call): no investment
  in post-hit recovery — clean gates are the goal; the mission's budgeted
  stops handle the aftermath.

**Attempt 4 (`runs/20260729T115734Z`, frames in `runs/frames_attempt3/`).
Three clean gates, then a hard stall — the binding constraint is now
NEXT-GATE ACQUISITION, i.e. perception, not flight:**

- **The approach-from-below + gate-geometry corrections are VALIDATED
  live.** Gates 1–3 passed clean with fresh fixes the whole way (fix age
  ≤ ~0.5 s on every leg, σ 0.1–0.3), splits 6.12 / 11.95 / 14.92 s — the
  ~7.7 m short leg crossed in 2.97 s. No collisions, no droughts.
- **The stall: gate 4 sits far LEFT of gate 3's exit and was never in view
  before the crossing** (the pursue yaw faces the current gate's normal, so
  the camera never sampled hard-left) → no look-through cluster → anchor
  gap at the idx→3 handover → 2 s coast STRAIGHT (the wrong direction) →
  search hold at est (40, 13.7). The hold itself was stable for 17 s (est
  |v| ≈ 0.02 — with a healthy velocity estimate at vision loss the §10
  blind drift does NOT occur; the runaway needs a corrupted velocity), and
  the yaw scan completed a full 360° (0.5 rad/s × 13+ s). ZERO fixes were
  accepted the entire time.
- **The scan frames show why, and it is a perception-stack problem, not a
  "nothing visible" problem:** multiple gates ARE in frame during the scan
  (four-plus at once at one heading), but every sighting is some mix of (a)
  distant — 20–40 m, aperture ~12–24 px, (b) OBLIQUE — the ring nearly
  edge-on, which the detector's aspect/ring checks were never validated
  against, (c) low in the frame (drone at ~3.1 m, distant low gates + the
  20° up-tilt), (d) partially occluded by station pillars and parked
  aircraft. Additionally the estimator only anchors a cluster within 25 m
  (`vio_anchor_*`) — a genuine gate-4 sighting beyond that could never
  anchor even if detected. The saved scan frames are a ready-made corpus
  for the perception investigation (feed to `tools/eval_perception.py` /
  the detector directly to separate "no detections" from "detections
  rejected by clustering/anchoring" — the current trace cannot distinguish
  these; a detections-per-second field in the mission trace would).
- **The §8.4 scale regression is UNSETTLED — do not over-trust 5.35.** This
  run read inner ratio 1.62 (weight 4.7) vs the previous run's 1.03 (6.6)
  with identical inner config. Candidate contaminations: the new vertical
  maneuvering in the dead-reckoned denominator, or mis-tagged squares under
  the recentred ring window. Needs a controlled measurement as part of the
  perception work before further geometry corrections. **RESOLVED in §13.1:
  the 1.62 was accumulator noise; inner 1.5 / outer 5.35 confirmed.**
- Course knowledge gained: after the ~7.7 m gate-2→3 straight, the course
  turns HARD LEFT to gate 4 — a turn sharper than anything fake_sim v3's
  course exercises, with the next gate outside the camera's look-through
  cone during the prior approach.

## 13. Scale settled, attempt-4 forensics, and the ribbon architecture (2026-07-29, live + offline)

Follow-up session to §12: two slow "scale-settling" Training runs
(`runs/20260729T165726Z`, `20260729T165859Z`, `config/scale_run.toml` since
deleted), offline replay of every bundle, frame-level forensics of the
attempt-4 scan window, and the resulting stack rework.

### 13.1 The gate-size question is SETTLED: inner 1.5 m, outer 5.35 m

- **The in-flight §8.4 accumulator is a high-variance, timing-fragile
  instrument.** Replaying attempt 4's own telemetry + frames offline
  (`tools/replay_vio.py`, capture-time stamps instead of flight
  vision-thread latency) reproduces its weight but not its ratio: the
  in-flight 1.6247 becomes 1.06. Per-leg long-baseline re-pairing (pairs
  gated on ≥ 0.5 m of dead-reckoned range change, ≤ 3 s windows) across the
  two clean 3 m/s bundles gives leg ratios 0.64/1.51/1.30/1.08/0.50 — mean
  ≈ 1.0, scatter ±0.4. A true 1.62 is rejected at ~3σ. **The §12 1.62 was
  accumulator noise; keep `gate_side_m = 1.5`.**
- **Outer = 5.35 m closes geometrically**: the measured apparent inner/outer
  ratio ≈ 0.28 times the confirmed 1.5 m inner — no dead-reckoning involved.
- **The metric is INVALID below ~3 m/s.** At 1.5 m/s the dead-reckoned
  denominator diverges (accel-only drift grows ~t² while true motion accrues
  half as fast): run 2's gate-1 leg closed PnP range 17.3→3.0 m while the DR
  range GREW 20.5→31.0 m. Slow flight is the WRONG instrument for scale.
  Read future `scale_check` blocks only from ≥ 3 m/s runs, and prefer the
  replay's long-baseline form.

### 13.2 What the slow runs measured instead (both terminated early)

- **fix_timeout mid-crossing crash (run `165859Z`)**: at 1.5 m/s the
  through-gate blind window outlives `fix_timeout_s = 4.0`, and the planner
  abandoned pursuit into a search-hold INSIDE the blind zone at gate 2 —
  hold against the frame, 0.5 kg·m/s clip, blind tumble, 6.0 kg·m/s strike.
  Run 1 hit the same mechanism twice and got lucky. **Fixed**: the
  abandonment now applies only outside the switch distance
  (`gate_relative.py`; regression test in `test_gate_relative_planner.py`).
- **Race-index reset anomaly (OPEN)**: run 2's `active_gate_index` went
  2 → 0 at 17:59:31, BEFORE the terminal strike, while flying blind after
  floor scrapes. Something re-racked the race mid-flight (crash detection?
  course departure?). Unexplained — watch for it in future bundles.
- Constant threat-1 scrape spam on the low gate-0 leg (the below-approach
  aim rides `floor_margin_m` above the pad) — contact accels also poison
  the scale denominator (§13.1).

### 13.3 Attempt-4 scan forensics: the detector saw everything, the policy discarded it

World-frame clustering of all 448 search-window frames (attitude replayed
from telemetry, detections rotated through capture-time attitude):

| object | sightings | world az (std) | range | height above floor | conf p50 |
|---|---|---|---|---|---|
| **real gate 4** | 70 (one 2.4 s window/scan rev) | −93.1° (3.6°) | ~32 m | ~1.7 m | 0.41 |
| **"E" signage decoy** | 87 | −166° (<0.6°) | 29–36 m | ~3.5 m | 0.44–0.46 |
| far down-course gates | 17 | −43°…−59° | 49–58 m | elevated | 0.15–0.20 |

Frame-verified (the −93° object is a red gate WITH the ribbon arcing to it;
the −166° object is the Station-22 AI-GP sign). Consequences:

- The stall was the estimator's 25 m anchor cap (`vio.py`), not detector
  blindness — every gate-4 sighting was discarded before clustering.
- **Naively raising the cap would have anchored the DECOY**: first-ready
  (2.8 s earlier), more sightings, HIGHER confidence, and the beyond-plane
  preference is vacuous on a hard-left turn (everything is behind the old
  plane). Confidence cannot discriminate (0.44 vs 0.41). **Floor-relative
  height can** (3.5 m vs 0.65–1.7 m) — the decoy discriminator.
- Gate 4 sits at a ~100° left turn, ~30 m leg; the far gates line the
  return side of the hangar.

### 13.4 Spec closures (260624_Technical_Spec_0003.pdf, p.12 — re-read)

- **§9.3 lists ATTITUDE, LOCAL_POSITION_NED, ODOMETRY and GATE_INFO as
  blocked "Starting in Phase 2"** — the §1/§2 telemetry blackout and the
  absent track data were spec'd all along (3390 simply hadn't enforced it).
  Closes §8 item 2: a UI-started flight will NOT transmit track data.
- **§9.4: "Contestants are permitted an unlimited number of attempts to set
  their fastest time."** Closes §8 item 1's attempt-limit question; best-of-N
  in plan2 Phase 8 stands. Team-centric scoring, best single time counts.

### 13.5 Ribbon-primary transit (the architecture change)

The blue floor ribbon traces the racing line through every gate and is the
one camera feature that says where the course goes NEXT. Measured: cyan
dominance `min(B,G) − R > 40` segments it in 89 % of flying-leg frames
(38 % during the ceiling-staring scan hover); on the attempt-4 frames the
tracker validates 56 % overall with a structured tangent trace. New stack
(offline-validated; owner decision — ribbon PRIMARY for transit):

- **`RibbonTracker`** (`aigp.perception.ribbon`): scale-free normalized-
  ground-coordinate fit (direction exact, unknown height scale never used),
  far-segment band, PCA tangent + look-ahead bearing; published snapshot
  consumed by the planner (`ribbon=`) and the estimator (`heading=`).
- **Planner `transit` state** (`gate_relative.py`): between gates the drone
  pure-pursues the ribbon look-ahead at `transit_alt_m`, yaw down-course;
  gate pursuit owns only the terminal approach (engage 18 m; one-way —
  a fresh anchor always beats the ribbon). The tracker fits a LOCAL ball
  at the nearest visible ribbon point: any fit reaching other legs reads a
  chord of the polyline and corner-cuts (measured ~26° on the hard course).
  Search seeds its scan from the last ribbon tangent.
  **Blind-stack park**: a "valid" ribbon proves nothing about estimator
  sanity (constant pixel-width rendering keeps it "visible" from anywhere) —
  the first hard-course run flapped search↔transit forever on a σ=15 stack,
  defeating even the mission's continuous-search recover budget; the
  search→transit exit now also requires `position_sigma_m ≤
  transit_sigma_max` so a blind planner parks and the mission stops it.
- **Estimator anchor policy** (`vio.py`): range cap 25→45 m, range-scaled
  cluster merging (8 %·range), expiry 3→8 s, cluster cap 4→8 with
  count-aware eviction, and anchor-candidate vetoes — floor-relative height
  window (the decoy killer), retired-anchor backstop (5 m; deliberately
  below the 7.7 m minimum gate spacing — it rejects back-face re-anchors,
  NOT the decoy). The ribbon course-hint prior (±60° cone) is implemented
  but UNWIRED: with it on, the hard-course gate-0 crossing measurably
  degraded (A/B isolated), and the go/no-go replay passes without it —
  re-evaluate before wiring.
  **Go/no-go replay passed**: against the attempt-4 bundle the new policy
  anchors a gate-height object at the real gate-4 geometry during the
  previously-dead scan window; the decoy never anchors.
- **fake_sim `--course hard`**: 6 gates mirroring the live course (close
  gate 0 like the live 10.7 m, a ~28 m acquisition leg, 7.8 m short leg →
  ~110° turn → 30 m leg, post-turn gate outside the look-through cone at
  ~16 px). `tests/test_planner_hard_course.py` flies it closed-loop.
- **Pre-existing launch transient exposed by hard-course iteration (OPEN,
  separate from the ribbon work):** the takeoff slides up to ~8-10 m true
  lateral off the pad while the estimator tracks only ~1-2 m of it (the
  two-body blend absorbs slow real motion into the anchor early on; the
  legacy stack shows the identical slide). With a 20 m first gate the
  residual true offset at the plane is 1.6-4.2 m across runs — coin-flip
  against the sim's 3 m advancement bound. A CLOSE first gate (live: 10.7 m)
  keeps the accumulation small; worth its own investigation before Phase 8
  speed increases.
- **`tools/replay_vio.py`**: offline bundle replay (anchor timeline, per-leg
  scale regression, `--ribbon` tangent-quality report) — run it over every
  future bundle before changing knobs.
- **Verification status at session end (2026-07-30 00:30):** every unit
  suite green (219 passed). Flagship closed-loop (default course, full
  ribbon wiring, injected blackout + miss) passed twice at 73.0 s — parity
  with the pre-ribbon 73.6–77.2 s band. The vq2 end-to-end race test
  completed a full `race_finished` flight in one bundle but flaked
  `lost_visual` in two others, and the hard-course test is xfail on the
  launch transient — HOWEVER the machine measurably degraded across the
  evening (the detector-latency canary `test_corpus_regression[pulses]`
  reads p95 62–87 ms vs its normal ≤26 on UNCHANGED detector code, which
  lengthens every closed-loop handover window). Re-run
  `test_gate_detector.py` first on a fresh machine; only when that canary
  passes do closed-loop verdicts mean anything (CLAUDE.md's standing
  load-sensitivity rule, now with a concrete canary).

## VQ1 → VQ2 delta (summary)

| Fact | 3390 (VQ1) | 3391 (VQ2) |
|---|---|---|
| ATTITUDE / LOCAL_POSITION_NED / ODOMETRY | present (115/94/73 Hz) | **gone** |
| Track data at start/reset | full 6-gate map, real poses, w=h=2.72 | **never transmitted** |
| HIGHRES_IMU | ~47–101 Hz (varied by build) | ~83–87 Hz |
| Camera | 640×360, 30 Hz unique ×2 | unchanged |
| Environment | outdoor canyon, high-contrast | **indoor hangar, dark, cluttered** |
| Gate visual | glowing frame | glowing red frame + "AI-GP" banner, ribbon kept |
| Hover thrust | 0.266 (settled) | **0.257–0.272 → keep 0.266** |
| Rate interface | bit-16 rad/s, gains 1/1/0.886, legacy −2.572 | **identical** |
| Left-handed negation (rate + gyro) | all axes | **all axes (camera-confirmed)** |
| Pad | 17.8° tilt, ~19 m above terrain, auto-arm, ~3.3 s countdown | unchanged (accel identical) |
| Race status struct | `<BQqqIq>` @ 4 Hz | unchanged, fields live |
| Collisions | threat-1 scrape spam | unchanged |
