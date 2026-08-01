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
   available in each; run cap. **Attempt limit CLOSED (§13.4): spec §9.4
   grants unlimited attempts. Leaderboard READ (2026-07-30, UI): 10th ≈ 35 s,
   1st ≈ 12 s — the bar for docs/plan3.md.**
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
  perception work before further geometry corrections.
- Course knowledge gained: after the ~7.7 m gate-2→3 straight, the course
  turns HARD LEFT to gate 4 — a turn sharper than anything fake_sim v3's
  course exercises, with the next gate outside the camera's look-through
  cone during the prior approach.

## 13. Scale settled, attempt forensics, ribbon verdict (2026-07-29/30, live + offline)

Condensed from the blue-ribbon session (full detail in that branch's docs,
commit `ebcf01c`). What is ported to this branch: the fix_timeout-inside-
switch crash fix (planner), the §13.3-driven anchor policy (vio), and
`tools/replay_vio.py`. What is NOT ported: the RibbonTracker/transit planner
state (see §13.5).

### 13.1 Gate size SETTLED: inner 1.5 m, outer 5.35 m

The in-flight §8.4 accumulator is a high-variance, timing-fragile instrument
and **INVALID below ~3 m/s** (the dead-reckoned denominator diverges — a slow
run measurably read ratios of 0.03–0.1). Replaying every bundle offline with
capture-time stamps (`tools/replay_vio.py`, per-leg long-baseline pairing:
≥ 0.5 m of dead-reckoned range change per pair) gives leg ratios clustering
at ~1.0 (0.64/1.51/1.30/1.08/0.50 across the clean 3 m/s bundles); the §12
in-flight 1.62 was accumulator noise (the same data replays to 1.06) and a
true 1.62 is rejected at ~3σ. Outer 5.35 closes geometrically: measured
apparent inner/outer ratio ≈ 0.28 × the confirmed 1.5 m inner. Trust the
replay's regression, never the in-flight `scale_check`, and only from
≥ 3 m/s runs.

### 13.2 Slow-run crashes (two Training runs at 1.5 m/s, both terminated)

- **fix_timeout mid-crossing crash (run `20260729T165859Z`)**: at low speed
  the through-gate blind window outlives `fix_timeout_s` and the planner
  abandoned pursuit into a search-hold INSIDE the blind zone — hold against
  the frame, clip, blind tumble, 6.0 kg·m/s strike. **FIXED (ported)**: the
  abandonment now applies only outside the switch distance.
- **Race-index reset anomaly (OPEN, §8 item 6)**: `active_gate_index` went
  2 → 0 mid-flight BEFORE the terminal strike. Something re-racked the race
  without a reset command. Watch future bundles.

### 13.3 Attempt-4 scan forensics → the ported anchor policy

World-frame clustering of the 448 attempt-4 search-window frames (attitude
replayed from telemetry): the detector was NOT blind — it fired 177 times at
three static object groups. The real gate 4 (70 sightings in one 2.4 s window
per scan revolution, az std 3.6°, ~32 m, **~1.7 m above floor**, conf 0.41)
was discarded entirely by the old 25 m anchor cap; the AI-GP "E" signage
decoy (87 sightings, HIGHER conf 0.44–0.46, **~3.5 m above floor**) would
have anchored under a naive cap raise (first-ready, more sightings, and the
beyond-plane preference is vacuous on a hard-left turn). Confidence cannot
discriminate; **floor-relative height can** — hence the ported vio policy:
cap 45 m, range-scaled cluster merge (~8 %·range — PnP depth scatter at 32 m
exceeds the old flat 2 m tolerance), expiry 8 s (one sighting window per scan
revolution), 8 cluster slots with count-aware eviction, height veto
(`vio_anchor_height_min/max_m`), retired-anchor backstop
(`vio_retired_radius_m` 5 m < the 7.7 m min gate spacing — kills back-face
re-anchors, deliberately NOT the decoy). **Validated**: the attempt-4 replay
anchors the real gate 4 during the previously-dead window, decoy stays out;
live attempt 5 (2026-07-30) promoted gate 1 at **35 m** — impossible under
the old cap.

### 13.4 Spec closures (260624_Technical_Spec_0003.pdf p.12, re-read)

- **§9.3 blocks ATTITUDE, LOCAL_POSITION_NED, ODOMETRY and GATE_INFO
  "Starting in Phase 2"** — the §1/§2 blackout was spec'd all along (3390
  hadn't enforced it). A UI-started flight will NOT transmit track data.
- **§9.4: unlimited attempts; team-centric scoring, best single time
  counts.** Best-of-N is the sanctioned strategy; DNFs cost nothing.
- Code-audit clause: audits target cheating/sim manipulation — camera-derived
  perception of visible course features is fair play.

### 13.5 Ribbon verdict (parked on branch `blue-ribbon`, commit `ebcf01c`)

A full ribbon-primary transit layer (RibbonTracker + planner `transit` state
+ fake_sim hard course) was built and offline-validated: the flagship
closed-loop test passed at parity (8/8 gates, 73.0 s) and the blind-turn
acquisition worked on renders. Parked because: live tangent validity is only
**28 %** with a noisy azimuth trace (the live ribbon is visually unlike the
rendered one — needs a live-frame tuning pass), the live attempt-5 run showed
the 45 m anchor cap already handles long-leg acquisition (35 m promotion),
and the extra state machine is complexity the speed campaign doesn't need.
Revive ONLY if a blind turn proves unsolvable by detector+cap alone. Known
traps recorded on the branch: the vio course-hint prior measurably degraded
gate-0 crossings (keep unwired); ribbon azimuths must use the yaw-datum-
corrected attitude; "ribbon valid" carries no estimator-sanity information.
Also measured there, ribbon-independent: a **launch transient** — the pad
slide reaches ~8–10 m true lateral while the estimator tracks only ~1–2 m of
it (the two-body blend absorbs slow real motion into the anchor early); at a
20 m first gate that is a coin-flip against the 3 m advancement bound. The
LIVE course's 10.7 m gate 0 keeps the accumulation small, but if gate-0
misses appear during the speed campaign, fix launch first.

### 13.6 Live attempt 5 (2026-07-30, `runs/20260730T001936Z` + `runs/frames_attempt5`)

Interrupted by the operator at 13 s while HEALTHY (lesson: let runs play
out). Gate 0 crossed at 6.46 s (slow — takeoff + conservative approach; a
Phase-B target) WITH a 2.59 kg·m/s frame clip (survivable band; crossing
slightly low/off-centre — clip impulse scales with speed, fix aim margins
before the ladder). Estimator promoted gate 1 at 35 m and tracked it at
3 m/s. Replay scale legs 0.78/1.30 — consistent with 1.0.

### 13.7 Live attempt 6 (2026-07-31, `runs/20260731T101028Z` + `runs/frames_attempt6`)

3 m/s Training run, stop `lost_visual`, 1 gate. What it measured:

- **Gate 0 crossed CLEAN at 6.618 s race time** (no clip — attempt-5's 2.59
  clip did not repeat; run.log has the split; summary.json recorded
  `last_gate_race_time_ns=-1` because the status-lag split update read a
  post-reset status — bookkeeping only, trust run.log).
- **Gate 1 measured** (in-flight anchor, continuous close-range fixes,
  frame-confirmed — ribbon through the aperture, banner-topped portal beside
  the "Station 22" pillar): local **(33.1, 10.8, −2.9)** ⇒ leg 0→1 ≈
  **24.9 m**, ~**26° right** of the pad axis, **climbing ~2.2 m**. Gate-1
  centre sits **~2.8–2.9 m above pad level — a HIGH gate, only 0.1–0.2 m
  under `vio_anchor_height_max_m` = 3.0**. The ceiling was calibrated on the
  2.4/3.5 gate/decoy gap (§13.3); gate 1 busts the assumption. If gate-1
  acquisition ever stalls on a vetoed cluster, the pre-agreed change is
  ceiling → 3.2 (splits the now-measured 2.9/3.5 gap). Not changed yet.
- **Replay-instrument caveat (measured divergence)**: the flight promoted the
  correct gate 1; `replay_vio` over the same bundle promoted a different
  max-count cluster at **(48.1, 2.6, −1.4)** — almost certainly the NEXT gate
  seen through gate 0's aperture (on a turning course the look-through cone
  points at gate k+2, not k+1). Offline frame-complete processing changed the
  cluster count ordering. Treat the replay anchor timeline as *a* plausible
  clustering, not authoritative on which cluster wins promotion — cross-check
  against the in-flight trace. Tentative course datum: **gate 2 ≈
  (48, 2.6, −1.4)** (cluster estimate only). Leg-1 scale ratio 1.39 is
  untrustworthy (wrong replay anchor + crash contamination); leg-0 ratio
  0.956 re-confirms the 1.5 m inner.
- **The run-ender: right-bar clip on gate 1** (2.29 kg·m/s, t=16.6 s, frames
  722/727: the right vertical bar fills the camera at centre height).
  Mechanism: the **Station 22 pillar sweeps across the gate during the final
  run-in and kills detections from ~8 m out** (fix age already 1.06 s at
  ~6 m) — pillar occlusion, the known detector blind spot, extending the
  blind zone well past the geometric ~3 m; ~2.5 s of dead-reckoning at 3 m/s
  drifted ~1 m right. First occurrence of this specific mechanism (attempt-5's
  clip was gate 0, low aim, no pillar). No knob changed.
- **§13.2 race-index anomaly RECURRED and is now characterized**: at 19.8 s —
  **3.2 s after the clip** — the race status block fully re-initialized:
  `active_gate_index` 1→0, `sim_boot_time_ms` = 7 (!), `last_gate` = −1,
  `finish` = −1. This is a **sim-side race-state reset, not just an index
  glitch**. Both known occurrences follow a threat-2 gate clip by a few
  seconds (2 data points; hypothesis: the sim re-racks the race on a gate
  strike). After the reset: 22.6 kg·m/s strike (object id 1002 — plausibly
  the pillar), tumble (34.4 later), estimator fiction by design, 20 s search,
  `lost_visual`. Consequence if confirmed: **a clip doesn't just cost time —
  it voids the attempt sim-side.** Crossing accuracy is therefore a
  completion blocker, not merely a speed-ladder concern.
- **Operator UI report (NOT probe-measured): the course has ~20 gates**, not
  the assumed ~8. If true at ~25 m legs the course is 400 m+ and sub-35 s
  needs >11 m/s average — re-do the speed math from the first completion's
  map before believing it.

### 13.8 Live attempts 7–8 (2026-07-31, `runs/20260731T103912Z` + `runs/20260731T103953Z`, shared `runs/frames_attempt7`) — the height veto vetoed the real gate 1

Both runs crossed gate 0 cleanly (8.00 s / 6.12 s) and then promoted the SAME
wrong anchor at the gate-0→1 handover: a far gate ~46 m nearly straight ahead
(anchors (47.3, 1.2, −1.4) / (45.6, 4.6, −0.8); the operator identified it in
the UI as roughly the course's 4th gate — it is REAL, run 8 flew 35 m to it
dead-on, crossed a non-active gate plane, got no increment, missed, searched,
`lost_visual`). Run 7 went `miss_return` while still ~27 m short of its
anchor plane (a back-facing cluster normal reads "already crossed" — planner
plane-side wart, noted not fixed) and died `link_loss` with ZERO collision
messages of any threat level — IMU stopped without a crash signature
(unexplained; possibly out-of-bounds termination). No race-state resets in
either run — consistent with the §13.7 clip→reset correlation (no clips
here).

**Mechanism, measured** (cluster dump at run-8's handover, offline tooling):
gate-1 sightings had formed the LARGEST clusters (counts 59 + 29 + 8) but
every one measured **3.4–4.0 m high and was killed by the
`vio_anchor_height_max_m` = 3.0 veto**; the far gate (h 0.9, count 4) was the
only ready survivor → promoted by default. Same-run clusters formed from
close range measure gate 1 at 2.2–2.9 m. Detector probe on the distant
frames shows why: at 23–48 m the same physical gate yields BOTH inner-tagged
quads (12–18 px; PnP range 23–30 m, but implied size ~1.2 m ≠ 1.5 — corner
noise makes small-quad PnP range/height mush) and outer-tagged quads
(~50 px; self-consistent at 33–36 m) — positions smear ~10 m along the ray
into multiple clusters with inflated heights. **Perception debt (Phase E
candidate): far-range inner/outer geometry disagrees by ~35 % in range.**
Attempt 6's in-flight promotion (§13.7) was the lucky draw of an
under-ceiling cluster mean (−2.8); its own replay and both these runs drew
means above 3.0 — a ~deterministic wasted run per attempt.

**Change applied (one knob): `vio_anchor_height_max_m` 3.0 → 4.2 in
`config/real3391.toml`** (validated by replaying run 8 with the override:
handover promotes the 59-count gate-1 cluster, leg-1 long-baseline scale
1.005; live convergence of an offset promoted cluster onto the true gate was
demonstrated by attempt 6). Tradeoff accepted and documented: the 3.5 m
E-decoy height discriminator (§13.3) is open during scans — and note the
decoy's 3.5 m was itself measured at ~32 m range, i.e. possibly inflated the
same way, so height-at-range was never the discriminator it appeared to be;
height *near* still discriminates. Watch scan-phase anchors in every bundle.

**Course fragment so far (local frame, origin = pad):** gate 0 (10.7, 0,
−0.65); gate 1 (33.1, 10.8, −2.9) — leg 24.9 m, ~26° right, climbing, HIGH
(§13.7); a real far gate ~(46, 4, −0.9) nearly straight ahead of gate 0
(operator: ~4th gate); operator UI reports ~20 gates total (unmeasured).

### 13.9 Live attempt 9 (2026-07-31, `runs/20260731T110321Z` + `runs/frames_attempt9`) — 6 gates, the course goes UP, the height ceiling dies

**Best run yet: gates 0–5 all crossed clean** (race times 5.75 / 13.03 /
16.20 / 22.26 / 30.29 / 37.52 s), first with the 4.2 ceiling from §13.8.
Then the gate-6 handover found ZERO promotable clusters → 2 s coast → blind
search hold → drift, graze (2.42), sim race reset (3 s later, the §13.7
pattern), tumble, `lost_visual`.

- **The course climbs onto an elevated section.** Frame-confirmed: after
  gate 5 the ribbon ramps steeply into a banner gate ~7.5 m up, with more
  high gates beyond (~8-9 m clusters at (117, −3) / (122, −3) local). The
  estimator SAW gate 6 continuously — clusters with counts 23/25/42 at
  h 7.4–8.8 m — and the height ceiling (even 4.2) vetoed every one.
  **Measured gate heights now span 0.65–8.8 m: a height ceiling cannot
  discriminate the 3.5 m E-decoy from real gates. Doctrine dead.**
  `vio_anchor_height_max_m` raised 4.2 → 12.0 (floor-side −0.5 veto kept);
  validated by replaying this bundle: gate 6 anchors, 69 accepted fixes,
  leg-6 long-baseline scale 1.01. Decoy rejection now rests on association +
  retired backstop + 45 m cap + beyond-plane; watch scan-phase anchors.
- **Race-reset hypothesis REVISED**: two mid-run threat-2 clips (2.89 on the
  gate-1 crossing, 2.58 mid-leg-4) caused NO reset; the reset again followed
  a strike DURING degraded flight by ~3 s (graze at 50.2 s → reset 53.1 s →
  bigger strikes after). Best current model: **the sim runs its own
  crash/grounded detector with a ~3 s debounce and re-racks the race when it
  trips** — clips that leave the drone flying don't void the attempt. (The
  §13.7 "any clip voids the attempt" phrasing is too strong; a clean-flying
  clip survives. Clips still cost impulse-scaled risk and are the ladder's
  first failure mode.)
- **Course fragment (single-run local frame — leg VECTORS are the currency,
  the absolute datum drifts run-to-run; lengths carry the §13.8 short-range
  bias, true legs are LONGER):** g0 (10.7, 0, −0.65) → g1 (27.5, 9.0, −3.5)
  → g2 (37.3, 12.5, −3.3) → g3 (46.7, 2.6, −1.5) → g4 (62.7, −12.5, −1.0) →
  g5 (83.7, −18.3, −2.0) → g6 ≈ (98, −20, −7.5). Shape: right-climb to the
  high g1/g2 pair, ~66° right descending to g3, straight to g4, ~28° left to
  g5, then the RAMP to g6. Per-leg time budget (Δsplit): 5.75 (launch +
  10.7 m ⇒ 1.9 m/s — the fattest single item), 7.28, 3.17, 6.06, 8.03,
  7.23 s — cruise legs run 2.3–3.0 m/s against the 3.0 cap; the budget is
  takeoff first, then turn legs.
- **In-flight scale accumulator is now known-poisoned** (0.061 @ weight 22.8
  this run): mixed inner/outer populations at range (§13.8) feed it
  inconsistent ranges. Per-leg replay regression is also only trustworthy on
  long straight legs (legs 2–4 here gave 0.17/−0.25/−0.16 — short/turny
  baselines break the dead-reckoned denominator). Trust legs ≥ ~5 s and
  ~straight only.

### 13.10 Live attempts 10–11 (2026-07-31, `runs/20260731T111639Z` + `runs/20260731T111733Z`) — max-count promotion replaced by nearest-beyond-plane

Both runs crossed gates 0–1 and then promoted the SAME wrong anchor at the
gate-1→2 handover: the gate-3 area ((44.8, 4.3, −1.5) / (43.8, 1.8, −1.6))
instead of the near, high, off-axis gate 2 (~10 m past gate 1). Both flew
past the real gate 2, crossed gate 3's aperture with no increment, and
missed out (run 10 interrupted in the ensuing search; run 11 `lost_visual`
with two post-miss strikes 2.78/3.67). Gate 2's clusters were
height-admissible (ceiling 12) — they simply LOST THE SIGHTING-COUNT RACE:
gate 2 sits close behind gate 1 and off the look-through axis, so the
straight-ahead gate 3 accumulates more sightings during the gate-1 approach.

That is the third distinct failure of max-count promotion in one day (§13.8
far gate at g0→1; here g1→2 twice), and the veto saga (§13.8/§13.9) shows
counts can also be won by nothing at all. **Fix (code, `vio.py`
`_try_anchor`): promote the NEAREST admissible cluster beyond the previous
plane instead of the max-count one** — the next gate is by definition the
nearest gate down-track; readiness (≥3 frames) still gates junk, and the
retired backstop still kills back-face clusters. Validation: run-11 replay
now promotes the gate-2 direction at the g1→2 handover; the full run-9
replay promotes all six handovers correctly including the 7.5 m gate 6;
`test_vio_full_course` + `test_planner_full_course` green (two
`test_gate_detector` corpus latency-canary failures during the suite were
the documented machine-load flake — both pass standalone on a quiet
machine). Residual known risk (unchanged by this fix vs count rule): with
the height ceiling effectively gone, the E-decoy is anchorable in
scan-from-hover scenarios; neither rule protects there — watch scan-phase
anchors.

### 13.11 Live attempts 12–13 (2026-07-31, `runs/20260731T114526Z` + `runs/20260731T114621Z`) — policy patching saturates; pivot to learned corners

- **Run 12 (1 gate)**: nearest promotion picked the under-ranged smear
  fragment of gate 1 ((25.7, 9.1) — ~7 m short). The under-range bias is
  self-confirming at distance (biased fixes keep landing on the biased
  anchor), but close-range fixes go ACCURATE, differ from the anchor by
  > the 6 m association cap, and get rejected — the estimator goes "blind"
  while the detector sees the gate perfectly. The drone stalled at the
  phantom plane (no crossing, no miss), the 3.5 s re-anchor snapped to the
  true position but the planner's 4 s fix_timeout had already quit into
  search → drift → 20.9 strike → reset → `lost_visual`.
- **Run 13 (3 gates)**: gates 0–2 clean (the §13.10 nearest fix promoted the
  near gate 2 correctly). Then g2→3 promoted a phantom cluster bearing ~33°
  LEFT (real gate 3 is ~46° right, run 9) with no confirming fixes →
  throttle-down → search → 35.8 strike chain.
- **Assessment**: five consecutive DNFs (10–13 + 9's ending) all reduce to
  the same root — small-quad PnP range bias smears real gates into
  multi-cluster garbage, and every selection policy (count, veto, nearest)
  just picks a different wrong member of a corrupted set. Policy patching
  is saturating. **Owner decision (2026-07-31, VQ2 closes in 3 days): speed
  over per-run reliability — top-10 contention beats consistent slow
  completion — and the perception root cause gets the ML fix NOW** (plan3
  Phase E pulled forward): a small corner-refinement net on classical
  proposals, auto-labelled from the ~10k-frame real corpus (confident
  classical detections: reproj ≤ 0.5 px, side ≥ 40 px), heavy blur/noise
  augmentation, ONNX CPU inference inside the 33 ms budget, PnP and all
  downstream interfaces unchanged.

### 13.12 Corner net + anchor probation (2026-07-31, offline build + validation)

The §13.11 pivot, built and offline-validated the same afternoon:

- **Corner-heatmap net**: 0.56 M-param conv net (`tools/train_corner_net.py`),
  96×96 crop → 48×48 heatmap with 4 peaks; auto-labelled from 4,782
  classical-confident crops (reproj ≤ 1.0 px, side ≥ 32 px, border-padded)
  out of 17.8k corpus frames; augmentation = down/up-resize roundtrip (the
  small-quad domain), directional motion blur (the speed domain), JPEG/noise/
  brightness/affine. Trained to epoch 23 (val corner err 1.51 px; training
  was externally stopped — rerun to 60 epochs + re-export when the machine
  is idle: `uv run --group ml python tools/train_corner_net.py runs/corner_ds
  --out models/corner_net`). Deployed via ONNX CPU inside `GateDetector`
  (`refine = "net"`, eager session warmup at construction).
- **Hybrid dispatch is load-bearing**: net only below `net_max_side_px` (40).
  Full-net made synthetic pose WORSE (p50 1.7→4.6 %) because classical
  gradient refinement is already sub-0.2 px on big quads; hybrid restores
  p50 2.36 % (classical 2.41 % same seed) at p95 latency 18.7 ms. Synthetic
  p95 stays worse (6.96 vs 3.68 %) — fake_sim renders are out of the net's
  real-glow training domain; the REAL-domain replay is the deciding
  instrument, and there the net roughly doubles accepted fixes on the
  hardest legs (gate-6: 69→132) and snaps leg-1 scale to 1.02.
- **Anchor probation** (`vio_anchor_probation_s` = 2.0): the net's more
  consistent clustering made the run-13 phantom cluster ((45.8, 15) — ~9 m
  past gate 2, bearing left) READY, and nearest-promotion took it at the
  g2→3 handover in replay. A phantom's signature: detections keep arriving
  but NONE associate. Probation counts VISION-LIVE unconfirmed time (clock
  pauses in blackouts/through-gate blind windows — the flagship's 1.5 s
  injected dropout must not trip it) and applies to handover/initial
  promotions ONLY — applying it to re-anchor replacements retired
  true-gate positions during miss recovery, poisoned the retired backstop
  and deadlocked the leg (measured via the flagship miss-injection test).
  On expiry the phantom is RETIRED (cannot rebuild) and the next-nearest
  candidate promotes.
- **Validation**: run-9 bundle replay (net+probation) — phantom promoted at
  g2→3, retired ~2 s later, real gate 3 recovered, all 7 legs have fixes,
  gate-6 anchored at height 6.9; long-leg scale ratios 0.96/1.02/0.83 (the
  short/turny legs 2-4 stay untrustworthy baselines, same as classical).
  Full closed-loop suite green (flagship + end-to-end + vio course).
  Flight config flipped: `real3391.toml` now `refine = "net"`.

### 13.13 The attempt-14 "twitch" attributed (2026-07-31, offline instruments only — no knob changed)

Instruments: 90 Hz command-delta stats (`commands.jsonl`), gyro
double-difference (actual high-frequency motion), an instrumented replay
(per-fix correction steps, velocity/yaw kicks, anchor movement, 40 px
dispatch flaps of the pursued gate), static-scene detector scatter on the
pad corpus, threat-2 clip timeline vs splits, and run.log trace forensics.
Comparison baseline: attempt 9 (classical perception, "cleanest pace yet").

- **All three §2-plan3 hypotheses FAIL offline.**
  (a) *Undertrained-net corner jitter*: REFUTED — on the static pad corpus
  at the ~43 px boundary size the epoch-23 net is CLEANER than the gradient
  refiner (consecutive-frame corner step 2.79 px mean vs 3.83; range std
  0.68 m vs 0.90), and in the replayable pre-miss window its correction
  steps are smaller (net small-quad p50 0.038–0.051 m vs gradient
  0.045–0.095 in attempt 9).
  (b) *Dispatch flapping*: the mechanism exists but is minor — the two
  refiners disagree SYSTEMATICALLY by ~0.31 m range at 10.7 m (~3 %), so a
  flap is a ±0.3 m innovation step, but the pursued-gate flap rate is only
  ~1–2/s and corrections stayed small. No hysteresis applied: it would be
  a fix without a measured cost.
  (c) *Anchor churn*: REFUTED pre-miss — attempt-14 anchor movement
  0.77–1.73 m per 5 s vs attempt-9's 0.87–3.03.
- **Estimator-level, the net run is cleaner than the classical run on every
  measured axis** (velocity kicks p50 0.015–0.066 m/s vs 0.048–0.114; yaw
  kicks equal ~0.005 rad; position steps and anchor movement smaller).
- **Physical motion says the cruise legs did not twitch.** Gyro
  double-difference on clean racing legs is EQUAL between the runs
  (~0.03–0.05); every elevated bucket coincides with a crossing clip, the
  miss recovery, or the terminal phase. Attempt 14's racing-phase clips: 3
  (≤2.2 kg·m/s, similar to attempt 9's 2); its ten remaining threat-2
  strikes (incl. 8.8 and 6.7) are all post-gate-7 death throes. Command
  streams show mildly elevated sign-flip fractions (roll 0.38–0.45 vs
  0.24–0.38) at equal delta magnitude — micro-chatter with no measurable
  physical consequence.
- **Verdict: "the twitch" is not a cruise-flight perception/estimation
  regression.** The visible roughness decomposes into crossing clips, the
  ~20 s phantom recovery, and the terminal strikes. Per "attribute before
  touching", NOTHING was changed for it.
- **The measured 20 s cost driver: the g2→3 phantom promotion (§13.11
  mechanism), now survivable but slow.** run.log trace: at the g2→3
  handover the flight promoted a phantom at (46.8, 18.5) — nearest
  admissible beyond the g2 plane at 13.6 m vs the true gate-3 cluster's
  15.9 m — fix age climbed to 3.9 s with zero associations (the phantom
  signature); the phantom pursuit pointed the camera away from every gate,
  so the VISION-LIVE probation clock froze (no detections 20–30 s) and
  expiry could not fire; recovery came at ~33 s via `_try_reanchor` to the
  true gate 3 at (50.6, 9.9). After it, gates 3–6 tracking was pristine
  (fix age 0.00–0.04 s continuous, σ 0.1–0.35 m). Probation's dead spot is
  measured: it only ticks while vision is live, and a phantom pursuit
  starves it by construction.
- **Replay non-authoritativeness RE-CONFIRMED (§13.8), now with a failure
  to recover:** the replay promoted the same phantom but — unlike the
  flight — never re-anchored and accepted ZERO fixes for the remaining
  50 s while handovers kept riding race-status increments. Bundle replays
  of net-era flights are only trustworthy up to the first promotion
  divergence; cross-check the run.log trace ALWAYS.
- Misc measured: session IMU rate varies build-side (93.2 Hz attempt 9 vs
  104.6 attempt 14 — both above the "83–87" doctrine); the inter-refiner
  0.31 m offset should shrink when the 60-epoch retrain lands (the net is
  trained on classical-confident labels) — re-measure `det_scatter` then.
- **Next lever (owner-direction-consistent):** finish the 60-epoch net,
  re-run the validation battery, and re-measure the g2→3 cluster field in
  the attempt-14/run-13 replays. Only if the phantom persists under the
  finished net, consider ONE offline-validated promotion change (e.g.
  count-weighted nearest, or probation ticking on planner-time during a
  fixless pursuit) — the promotion machinery remains measured-fragile
  territory (rule 8).

### 13.14 60-epoch corner net: training complete + validation battery (2026-07-31 evening)

Training rerun (no resume support — full 60-epoch restart): **best val
corner error 1.286 px @ epoch 39** (epoch-23 checkpoint that flew attempt
14: 1.511), ONNX re-exported to `models/corner_net/corner_net.onnx`. The
flown epoch-23 model is preserved at `models/corner_net_ep23/`.

Battery results (machine at ~40–55 % background load throughout — Chrome/
Zoom/Slack; every accuracy number below is load-independent, every latency
number is NOT and needs a quiet-machine re-measure):

- **eval_perception**: pad corpus 95.6 % (gate held, 0 FP); synthetic
  seed 7 **p50 1.71 % / p95 5.72 %** vs the epoch-23 hybrid's 2.36/6.96 —
  the finished net now matches classical's best p50 while keeping the
  small-quad advantage. Latency figures from this pass are garbage (two
  evals ran concurrently on the loaded machine); re-measure standalone.
- **Run-13 bundle replay (the §13.11 phantom)**: the g2→3 handover now
  promotes the TRUE gate 3 at (45.1, 2.5, −0.6) directly — the phantom
  that killed run 13 is eliminated at the source, not just recovered from.
- **Run-9 bundle replay**: all six handovers at the correct times, 654
  accepted fixes across all 7 legs, gate 6 anchored at h ≈ 7.0; long
  straight legs 0/1 scale 0.96/1.00 (short/turny legs untrustworthy as
  ever). The g2→3 handover still briefly promoted a phantom-ish cluster
  (45.4, 14.1) — probation retired it in ~2 s (same as §13.12).
- **Attempt-14 bundle replay**: the §13.13 phantom is GONE — g2→3 promotes
  the true gate 3 at (43.9, 3.4, −1.2); **1017 accepted fixes vs 379 with
  epoch-23** (whose replay died at 20 s); continuous tracking through every
  post-recovery leg. Had this net flown attempt 14, the 20 s miss plausibly
  never happens. **New course intel (cluster estimate, tentative): a gate-7
  anchor at (110.7, 8.9, −7.0)** — the elevated section continues at ~7 m,
  ~18 m past gate 6 bearing right of the gate-6 normal.
- **Static pad-corpus scatter**: the inter-refiner range offset HALVED
  (0.31 → 0.16 m at 10.7 m — the net converged toward its classical
  teachers); consecutive-frame corner step 3.30 px (epoch-23: 2.79,
  gradient: 3.83) — a small regression vs epoch-23, negligible (~0.1 % of
  range) against the cluster-field gains above.
- **Closed-loop suite: 8/9 green** (vio full course, vq2 end-to-end, and
  the rest). **The flagship planner test (`test_planner_full_course`)
  failed 3/3** — twice loaded, once on the quiet machine (25 % load) — so
  it is NOT a load flake. Adjudicated as a **pre-existing promotion
  marginality, not a regression**: the code is bit-identical to the
  §13.12 green and to what flew attempt 14 (only model weights + docs
  changed today). Mechanism (from the test's own trace; constants are
  blackout@idx 2, miss@idx 4 — the injected miss never fired): the 1.5 s
  blackout covers the gate-2 crossing, the g2→3 handover fires during the
  dropout, and the promoted look-through cluster is a REAL gate ~14–20 m
  beyond the true gate 3 (gate-relative error from `_gate_relative_error`,
  datum-independent) — the k+2 look-through trap (§13.7). Fixes then
  ASSOCIATE with the wrong-but-real gate, so probation confirms it and
  re-anchor never goes stale; the drone crosses the non-active plane, the
  genuine miss machinery fires, and recovery goes blind (fake_sim's
  undamped world turns a blind search-hold into a runaway — §11
  by-design). Whether gate 3's own cluster is READY at the handover
  instant is a timing race — yesterday's single green pass drew the
  winner. Same failure family as the live §13.10 attempts 10/11;
  nearest-beyond-plane only helps when the true next gate has a ready
  cluster. **Owner policy applied (speed-first, DNFs free): does not block
  flying** — the risk class existed in the 7-gate attempt-14 code and the
  finished net measurably shrinks it (readier, cleaner true-gate
  clusters). Revisit with ONE offline-validated promotion change only if
  it bites live under the new net.
- **Quiet-machine gate cleared for flight**: canary 17/17 green (the
  morning's 36–47 ms p95 latency failures confirmed as load flakes);
  standalone hybrid latency with the 60-epoch net: mean 13.0 ms, p95
  18.7 ms, max 23.9 ms — inside the 26 ms bound.

### 13.15 Attempts 15–17 + the re-anchor deadlock fix (2026-07-31 late evening)

Three Training runs with the 60-epoch net (all 3 m/s): **5 gates
(`20260731T194643Z`/frames_attempt15), 3 gates (`…194849Z`/16, 15 threat-2
strike chain), 0 gates (`…194958Z`/17)** — all `lost_visual` after a 20 s
search. Within yesterday's distribution (1,1,1,6,2,2,1,3,7): NOT a
regression, the same stochastic failure class sampling.

- **The 60-epoch net is exonerated as today's variable**: like-for-like
  replays of attempts 15/16 under ep-23 vs 60-epoch weights produce
  virtually identical streams (16: 791 vs 792 dets, 362 vs 362 accepted;
  15: 2087/695 vs 2092/694). Hybrid dispatch means both nets share the
  classical proposals that drive clustering.
- **Failure anatomy (from traces, all three runs):**
  17 — gate-0 miss: healthy pursuit to the ~3 m blind zone, crossed the
  believed plane within ~1 m laterally, no increment ⇒ true lateral error
  > 3 m: the §13.5 launch-transient slide (landmine confirmed at 3 m/s);
  the ensuing search was detector-blind (replay: ~0 detections in the
  whole scan — hovering behind gate 0, oblique views only).
  16 — g2→3 promoted the (44.0, 17.4) PHANTOM (the §13.13 family, again,
  live, despite the finished net; the offline attempt-14 replay's "phantom
  gone" was the §13.8 replay-authority trap); one 9 s recovery worked,
  then a 15-strike chain ended it.
  15 — g4→5 anchored (85, −9, +0.2): floor-level z, ~9 m off run-9's
  gate 5 in a datum that matched at gate 4 to 0.3 m; fixes self-confirmed
  it for 7 s (§13.11 signature); plane-cross miss; then THE DEADLOCK
  (below). Suspected contributor to floor-level/offset clusters: **floor
  reflections of the glowing gates** — the cluster dump shows a persistent
  sighting family projecting BELOW floor level (h −1.4…−1.9, n=64, killed
  by the −0.5 floor veto) plus near-floor members that slip through and
  drag cluster means down. UNVERIFIED (needs a det_probe frame check) —
  candidate perception fix later.
- **The measured deadlock (the fix's justification):** after 15's miss,
  the estimator hovered 25 s beside READY, height-legal, un-retired
  clusters (n=173/102/59, refreshed continuously) — every one 12.7–43 m
  from the junk anchor, and `vio_reanchor_tol_max_m = 10` refused them
  all; σ pegged at 15, fix age ran to 24 s, guaranteed DNF. The cap's
  anti-hijack purpose is void in this regime: pursuit was abandoned at the
  4 s `fix_timeout_s` long before.
- **CHANGE (one, code, `vio.py _try_reanchor`): desperate re-anchor
  tier.** Past `vio_reanchor_desperate_s` (default 8 s = 2× the planner's
  fix_timeout) of fix starvation, re-anchor to the nearest admissible
  ready cluster beyond the previous plane (nearest anywhere if none
  beyond), ignoring the 10 m cap — but only among FRESH clusters (fed
  within `reanchor_s`): during a vision-dead window there are no fixes to
  regain, and the attempt-14 replay measured a stale-phantom grab without
  the freshness guard. Probation-exempt like all re-anchors (§13.12).
  Worst case is a wrong-real-gate pursuit (~10–20 s, re-enters this same
  recovery); it replaces a certain frozen DNF.
- **Validation (rule 8):** attempt-15 dump — deadlock broken, desperate
  fires at 8 s starvation onto the fresh (96.8, −13.0) cluster, σ 11.9 →
  0.24, fixes resume instantly. Run-9 and run-13 replays bit-identical to
  pre-fix. Attempt-14 replay: racing phase identical, 884 accepted fixes
  (2.3× the flown ep-23's 379), all legs tracked. Canary 17/17, ruff
  clean. Closed-loop suite 7/9: flagship FAILED (4/4 today) and the e2e
  main race FAILED twice — **both are the pre-existing idx-3 handover
  promotion race** (flagship: wrong-cluster variant; e2e: NO-cluster
  variant, `anchor=None` from the increment onward, a state in which
  `_try_reanchor` never executes) — the desperate tier is mechanically
  uninvolved in every suite failure, pre- and post-fix alike.
- **OPEN (now the #1 class): handover promotion on thin/smeared cluster
  fields** — live g2→3 phantom ×3 (runs 13/14/16), live g4→5 offset (15),
  fake_sim idx-3 both variants at high rate today (flagship 0/4, e2e main
  1/3). Policy patches are saturated (§13.11); candidate directions:
  fix the cluster field itself (reflection rejection; far-range
  inner/outer reconciliation §13.8) or promotion deferral until a
  candidate wins N cross-checked fixes. NOT attempted tonight.

### 13.16 Attempts 18–22 forensics → count floor, absolute probation cap, race-reset stop, blind-search exit (2026-07-31 night, analysed 2026-08-01)

Five Training runs at 3 m/s (`real3391.toml`, FIRST flights of the 60-epoch
net + the §13.15 desperate tier): **3 / 3 / 1 / 1 / 2 gates, all
`lost_visual`, zero successful recoveries, nobody past gate 2.** Bundles:
18 `20260731T210701Z`, 19 `…210807Z`, 20 `…211028Z`, 21 `…211148Z`,
22 `…211249Z` (+ frames_attempt18–22; `…211334Z`/frames_attempt23 exists but
did NOT run as intended — discarded, not evidence).

- **The g2→3 decoy promotion is DETERMINISTIC, and counts carry the
  signal.** Both runs that reached gate 2 promoted a ~7-sighting decoy at
  (44–46, 16, −3.3) — the §13.11/§13.13 left-bearing family — over the READY
  real gate 3 cluster (a ~66° right turn away): 7 vs **97** sightings in 18
  (decoy nearer 11.1 vs 11.4 m — a 30 cm margin), 7 vs **50** in 19 (9.9 vs
  12.8 m). §13.14's "phantom eliminated by the finished net" was the §13.8
  replay-authority trap: the net cleaned the field (the real cluster is huge
  and unambiguous) but nearest-beyond-plane still picks the decoy every
  time. Every future run reaching gate 2 dies here until the rule changes —
  this was a wall, not a lottery.
- **Probation's dead spot reproduced live (§13.13 measured again):** the
  phantom pursuit is detector-BLIND — 0 raw detections for 20+ s (attempt
  18: 0 detections in ~690 frames from 19.4 s to the end; frames show dark
  hangar, gates only edge-on at frame margins) — so the vision-live clock
  never ticks and the phantom holds forever. The desperate tier correctly
  refuses to fire (freshness guard, no live clusters) — the deadlock it
  breaks is a different one.
- **Blind searches: 0/5 recovered, and the tail is where the strikes
  live.** Every search scan produced ZERO raw detections start-to-finish
  (oblique/distant views — the known detector blind class). Meanwhile the
  σ-pegged "hold" is fiction: the drone physically drifts (18: 10.9 kg·m/s
  strike at 22.5 s of search; 22: 2 748 threat-1 ground scrapes). Attempt
  14's recovery is the outlier, not the norm.
- **Anchor error at the plane is the clip mechanism (runs 20/22):** 20's g1
  anchor was the under-ranged short fragment ((25.4, 8.8) vs the real 64x
  cluster at (28, 9, −3.6) — nearest promotion structurally PREFERS
  fragments, §13.11) → right-bar clip 3.23; 22's g2 anchor promoted ~1.4 m
  LOW ((32.8, 12, −2.0) vs the real 59x at (31, 10, −3.6) — the §13.15
  floor-reflection signature, new instance at g1→2) → bottom clip 3.87.
  Both approaches went fix-dry from ~8 m out (only 60–130 m garbage
  detections in the through-gate window), so the error never corrected.
- **Attempt 21 = the launch landmine + post-reset flail:** threat-2 clip at
  est x≈2.6 on the LAUNCH leg (§13.5 pad-slide, first live sighting at
  3 m/s), offset g1 anchor, clip, tumble → the sim's race reset (idx 1→0,
  `sim_boot_time_ms` rebooting) → 20 s of violent estimator-fiction flight
  (commanded chases at fictional 250 m/s, strikes up to 23 kg·m/s) before
  the `lost_visual` timer ended it. The mission had no reset handling.
- Minor new artifact: bursts of 60–130 m pseudo-detections ("inner" at
  60–90 m, "outer" at 110–130 m) in through-gate and scan windows. The 45 m
  cap filters them from anchoring, but they feed junk clusters near the cap
  boundary during scans and they disarm any detection-based blind test while
  present. Deferred: a side_px/conf floor on `_feed_cluster` if it bites.

**Changes (all offline-validated per plan3 rule 8 before any flight):**

1. **Count-credibility floor** (`vio.py _try_anchor` + the desperate tier;
   `vio_anchor_count_frac` = 0.2, code default): among ready+admissible
   candidates, drop any with count < max(anchor_min_frames, 0.2 × max
   count) BEFORE the beyond-plane preference; nearest still wins among
   survivors. Calibration: kills 7-vs-97 (18) and 7-vs-50 (19, ratio 0.14);
   keeps run-11's real gate 2 (14-vs-62, ratio 0.23) and run-9's gate-6
   field (23/25/42). **The boundary is real: run 13's decoy (5-vs-21,
   ratio 0.24) sits INSIDE the keep zone** — no fraction separates 0.23
   from 0.24; that case belongs to the next layer.
2. **Absolute probation cap** (`vio_anchor_probation_max_s` = 3.5,
   estimator-time): an unconfirmed promotion retires after 3.5 s regardless
   of the vision-live clock. 4.0 measurably LOST the race with the 8 s
   cluster expiry in the run-13 replay (the real cluster was last fed 4.0 s
   before the promotion; retire at +4.0 found an empty field by 0.05 s) —
   3.5 wins it with margin while keeping 2.3× the 1.5 s through-gate
   blackout. Retire (not drop) kept: replay rounds 1 vs 2 are
   timeline-identical on 9/11/14/15/18/19, i.e. no real anchor ever trips
   the cap (the drop-without-retire fallback stays documented in the knob
   comment if a live trace ever shows backstop poisoning). Re-anchors stay
   probation-exempt (§13.12).
3. **`race_reset` terminal stop** (`vq2.py`): index rewind OR
   >1 s backwards `sim_boot_time_ms` jump (BOTH detectors needed — a reset
   before gate 1 rewinds 0→0 and only the clock betrays it) stops the run
   in LAUNCH/RACE/RECOVER; in BRINGUP/HOLD it re-latches the pass-counting
   datum instead (the Training on_start reset racing a stale first status —
   also fixes a latent stale-high `_base_index` bug that silently swallowed
   every real split); FINISH is exempt (a post-finish clip re-rack must not
   overwrite `race_finished`). The split lag back-patch now ignores
   negative stamps (the "−1/−0.0 split times" symptom).
4. **Blind-search early exit** (`blind_search_budget_s` = 8.0 in
   `[mission]`, both tomls): a search whose DETECTOR saw nothing since
   entry stops at 8 s instead of 20 (`lost_visual`, detail "blind search").
   Plumbing: new `StateEstimate.detection_age_s` — age of the last RAW
   detection, accepted/clustered/rejected alike, from the existing
   `_det_seen_t_us` — the "camera sees nothing" vs "sightings rejected"
   discriminator `fix_age_s` cannot provide. One detection seen during the
   search disarms the exit for that search (its age stays below the search
   duration forever) — attempt-14-style recoveries keep the full 20 s.

**Validation (replay matrix + units, 2026-08-01):** replays with the new
`tools/replay_vio.py --clusters` audit dump (per-promotion cluster field
with count/height/age + veto/floor flags). Round 1 (P1): 18 and 19 promote
the REAL gate 3 ((44.4, 4.6, −1.2) n=99 / (44.7, 3.6, −1.8) n=50), decoy
flagged `floor`; 11 promotes the real gate 1 at g0→1 (n=64 over the n=9
short fragment — better than the flown behaviour) AND the real gate 2 at
g1→2; 9 (with `--config real3391.toml` — the bundle's own config predates
the §13.9 ceiling raise) all six handovers incl. gate 6 at h≈7.8; 14 all
seven handovers incl. the real g3; 15 handovers clean + desperate tier
still fires (51.5 s, onto a floored fresh cluster ~14.5 m out). Round 2
(P2): rounds diff-identical on 9/11/14/15/18/19; 13's decoy retires at
+3.5 s and the REAL gate 3 (45.2, 2.0, −0.7) n=21 re-promotes (the
subsequent probation retire of THAT anchor is the doomed bundle's camera
never re-seeing gate 3 — a live flight turns toward it). Units: 8 new
estimator tests (count floor ×3, probation ×3 — first probation coverage —
detection_age, plus the blind-phantom/backstop composition) + 7 new mission
tests (race_reset ×4, split guard, blind exit ×2); full mission+estimator
suites 77/77. NOTE for future probation tests: the phantom↔real separation
must exceed the 10 m normal re-anchor cap or the sigma-gated tier swaps
anchors before probation acts (all measured live fields are 11–14 m).
Closed-loop: `test_vio_full_course` GREEN (75 s); **`test_vq2_end_to_end`
7/7 GREEN — including the main race that was failing 1/3 pre-change (the
§13.15 NO-cluster idx-3 variant)**; the flagship
`test_planner_full_course` still RED but measurably FURTHER (5/8 gates
with the injected idx-4 miss recovered, dies in an idx-5 search, vs the
§13.15 baseline of 0/4 dying at the idx-3 handover) — pre-existing family,
loaded machine, does not block per the §13.15 owner adjudication; canary
16/17 with the one failure the documented load flake (passes standalone).
Full suite: 210/211 in 10:39 — the one failure (e2e main race) is the load
flake in its purest form (the race FINISHED 8/8 in the log at a
load-crippled 171 s race time; standalone it passes in 73 s wall). Net
suite state vs pre-change: e2e main race FIXED, flagship unchanged-red,
everything else green. Lint clean; blanket `ruff format` deliberately NOT
run (32 files incl. untouched ones would reformat — the tree is not
format-clean at HEAD and a format sweep would bury this change-set).

**What this buys, honestly:** the deterministic g2→3 wall is down offline;
phantom promotions that survive the floor cost ≤3.5 s instead of a DNF
*provided the alternative cluster is still alive*; a crash now costs ~0 s
of post-reset flail instead of 20; a hopeless search costs 8 s instead of
20 + a strike. What it does NOT fix: the detector's oblique/distant
blindness (searches still mostly fail — they just fail fast), the
final-approach fix drought behind the run-20/22 clips (measure per plan3
Phase B item 3 before touching aim knobs), and the launch slide (§13.5,
bit again in 21).

### 13.17 Attempts 24–33: §13.16 validated live; the idx-6→7 wrong-gate wall; the low aircraft corridor (2026-08-01 night, analysed 2026-08-01)

Ten Training runs at 3 m/s (`real3391.toml`), all on the committed §13.16
change-set (config verified per bundle: `vio_anchor_count_frac = 0.2`,
`vio_anchor_probation_max_s = 3.5`, `blind_search_budget_s = 8.0`).
Dir↔attempt mapping verified by frame-timestamp vs bundle wall-clock
(the handoff note's guess was off by one after 29): 24 `002410Z`,
25 `002511Z`, 26 `002559Z`, 27 `002641Z`, 28 `002748Z`, 29 `002917Z`,
30 `002954Z`, 31 `003035Z`, 32 `003315Z`, 33 `003613Z`.

| att | gates (idx) | stop | mechanism |
|---|---|---|---|
| 24 | 5 (0–4) | race_reset | launch clip 2.44 survived; clipped the floor-level idx-5 gate (anchor z −0.0) at 2.82 → grounded → sim re-rack |
| 25 | 4 (0–3) | race_reset | threat-2 2.57 ~3 s after split 4 on the g3→4 aircraft corridor (~est (50,0)) → grounded |
| 26 | 4 (0–3) | race_reset | same family as 25 (2.05 clip) |
| 27 | 5 (0–4) | lost_visual | 1 miss; **blind-search 8 s exit fired correctly** |
| 28 | 2 (0–1) | lost_visual | clip salad (8.27 peak, 2 292 scrapes); 20 s search WITH detections (not blind) |
| 29 | 1 (0) | race_reset | gate-0/1 clips 2.32/3.70 → tumble; **race_reset stop capped the post-crash fiction at ~6 s** (est hit 38 m/s — fiction as designed) |
| 30 | 1 (0) | lost_visual | 1 miss; **blind-search 8 s exit fired correctly** |
| 31 | **7 (0–6)** | miss_retries_exhausted | idx-6→7 wrong-gate promotion (below); 4 misses, never found real g7 |
| 32 | **8 (0–7)** | miss_retries_exhausted | same wall; splits 7+8 were FLUKES (below); 105 s endgame tour |
| 33 | 4 (0–3) | race_reset | g3→4 corridor clip 2.52 → miss → 18 s search (blind exit DISARMED by detections — the §13.16 garbage-detection residual BIT) → 10.37 strike |

**§13.16 verdict — all four changes worked live:** the g2→3 decoy wall is
DOWN (six runs crossed gate idx-3, splits 15.5–18.9 s; zero decoy
promotions at that handover in any bundle); `race_reset` fired 4× correctly
(post-crash flail ~6 s vs attempt-21's 20); the blind-search exit fired 2×
(27, 30) and saved ~12 s each. Residual confirmed: run 33's search ran 18+ s
because raw detections (the 60–130 m garbage class and/or distant real
gates) disarm the exit — the §13.16-deferred conf/range gate on
`_det_seen_t_us` is now measured-justified.

**New best penetration: 8 gates (idx 0–7), 50.45 s race time (attempt 32);
31 took 7 gates / 41.35 s.** Session-best splits: g1 6.07 s (33), full
ladder 6.07 / 12.37 / 15.50 / 20.53 / 28.6 / 36.6 / 41.3 / 50.5. Within-run
anchor table (run 32 flight datum, all crossed ON-anchor, est−anchor
< 1.5 m at every split): idx-0 (11,0,−0.6), idx-1 (26.7,10.1,−3.1),
idx-2 (35.0,13.0,−2.2), idx-3 (45.0,5.0,−0.7), idx-4 (61.2,−9.8,−0.1),
idx-5 (81.1,−17.7,−0.2), idx-6 (95.6,−16.7,−5.1), idx-7 ≈ (109,−6,−5)
(from the split-8 crossing est). **Gates idx-3/4/5 are NEAR-FLOOR (aperture
centre ~0.1–1.0 m) down a corridor of parked fighter aircraft**
(frame-confirmed) — this is the floor-scrape belt (threat-1 spam in every
run) and the clip zone that killed 25/26/33 (lateral margin to parked jets
at sub-metre altitude), plus the floor-level idx-5 gate that grounded 24.
Gates idx-6/7 are on the elevated section (z −5.1/−5.5).

**THE WALL — idx-6→7 wrong-gate promotion (both deep runs, and it is
structural, not a lottery):** replay `--clusters` at run 32's idx-6→7
handover shows the real gate idx-7 (≈15 m out, ~41° left of the crossing
axis, elevated) had **zero sightings** — the only ready cluster was
n=69 at (111.6,0.5,−5.2) (replay datum): a real-but-later gate ~26 m out
on a similar bearing, accumulated during the ramp approach. Promotion
picked the only candidate it had; no rule change at the handover fixes
this — **the real next gate is invisible until the drone turns onto the
(wrong) leg**. It then DID become visible and built n=72 (+n=27 fragment)
clusters ~8 m nearer than the anchor — but nothing in the design can
displace a healthy anchor, because the wrong-but-real gate keeps supplying
ACCEPTED fixes (fix age 0.0–0.1 s all the way down the wrong approach).
Estimated-plane crossing → no sim split → miss → tour. Run 32's splits 7
and 8 were flukes: the curved pursuit path threaded the real gate idx-6
and idx-7 planes while chasing wrong anchors (split-8 fired at est
(109.3,−6.1) while the pursued anchor sat at (109.5,**+5.2**) — 11 m off).
Frame forensics of the endgame (attempt 32, 00:34:09–00:35:54 UTC): four
serial anchors — (115.8,18.1,−4.0), (108.9,−7.8,−4.6), (144.2,5.2,−1.0),
(151.6,13.6,−0.2) — each a REAL gate (mid-crossing frames show clean
aperture passes, e.g. 00:34:17), none the sequence-active idx-8, each miss
decaying retry speed 3→1.1→0.8 m/s; the tour burned 105 s and ended with
floor scrapes under two near-floor far-course gates. Two mechanism notes:
(1) anchor #2 (108.9,−7.8) was the just-crossed REAL gate idx-7 — the
backstop could not veto it because a fluke crossing retires the WRONG
position (`_handover` retired the pursued (109.5,+5.2), not the real gate);
(2) wrong-gate misses are indistinguishable from alignment misses to the
planner, so `retry_speed_factor` punishes exactly the case where full
speed to a DIFFERENT candidate is wanted.

**Ribbon/beacon forensics:** the blue course ribbon is confirmed drawn
through the gates IN SEQUENCE, including elevated spans (the "converging
beams" in the 25/33 pre-clip frames and the "vertical column" behind the
attempt-32 beam gate are elevated ribbon segments + bloom, seen edge-on).
A control frame at a known-active gate (32 @ 00:33:35, idx-3) shows NO
beam/flare at the active gate → **no active-gate beacon exists**; the
yellow base flares are floor taxiway markings under bloom. The ribbon
remains the only in-frame course-sequence signal. Station pillar numbers
(04/09/12/13/17/22/26/27…) are legible landmarks throughout.

**Operator hypotheses adjudicated:** (a) machine load — no starvation
signature in any failure mechanism (clean-leg fix ages 0.0–0.2 s; 5 202
detections over 4 138 frames in the run-32 replay; the failures are
structural); not directly instrumented, canary discipline stands.
(b) floor collisions — real, explained by the near-floor course section
plus launch-slide scrapes; not an estimator bug. (c) camera tilt — not
implicated in any of the ten failures (approach-from-below crossed the
low gates cleanly in the deep runs).

**Changes (the "wall-breaker set", owner-approved scope 2026-08-01, all
offline-validated per plan3 rule 8 before any flight):**

1. **Anchor displacement** (`vio.py _try_displace`; knobs `vio_displace_*`,
   code defaults margin 5 m / min-plane 6 m / min-count 10 / fresh 1.0 s):
   a ready, FRESH, count-credible (≥ max(10, 0.2× anchor support, where
   support = origin cluster count + accepted fixes)), admissible,
   beyond-previous-plane cluster ≥5 m NEARER to the drone than the current
   anchor displaces it — once per index, only while the anchor plane is
   ≥6 m away. The outgoing anchor is dropped WITHOUT retiring (it is a
   real gate a later index may need). Margin sits above the §13.11
   fragment family (~2.6 m); count floor above every measured decoy
   (≤9 sightings).
2. **Wrong-gate blacklist** (`vio.py _wrong_gate_check`; `vio_wrong_gate_s`
   1.5, `vio_wrong_gate_fix_age_s` 0.5): crossing the anchored plane on
   fresh fixes with the index frozen for 1.5 s blacklists the anchor
   position for THIS index (radius = backstop's 5 m; cleared at handover)
   and drops the anchor. The fresh-fix gate keeps post-crash estimator
   fiction from qualifying. Residual risk, accepted: a max-decay retry
   (0.8 m/s) crossing a REAL gate with est bias > ~1 m at the plane could
   blacklist it prematurely — measured bias at fixed planes is
   0.25–0.66 m (margin ~1.5×).
3. **Fluke-crossing backstop fix** (`vio.py _handover`): when the index
   advances while the pursued anchor is > 5 m from the drone, the
   crossing POSITION is retired too (run 32's endgame anchor #2 was the
   just-crossed gate — the backstop held only the wrong pursued position)
   and the previous-plane datum is taken from the crossing (point = est
   position, normal = direction of travel) instead of the wrong anchor's
   plane.
4. **detection_age quality gate** (`vio_det_seen_max_range_m` 45 /
   `vio_det_seen_min_conf` 0.15): only anchorable-quality detections
   refresh `detection_age_s` — the 60–130 m garbage class no longer
   disarms the blind-search exit (run 33's 18 s search).
5. **Wrong-gate retry refund** (`gate_relative.py`, `wrong_gate_jump_m`
   5.0): the anchor position jumping >5 m after a miss means the
   estimator swapped targets — the retry is refunded (speed decay AND
   budget) and MISS_RETURN hands straight back to PURSUE. `misses` keeps
   counting (diagnostics + DSQ logic untouched).

**Validation (2026-08-01):** units — 5 new estimator tests (garbage gate,
blacklist lifecycle incl. handover clearing, displacement fire,
displacement margin/count rejections, fluke-crossing backstop) + 1 planner
refund test; estimator 66/66, mission 43/43, lint clean. Replay matrix
(all with `--clusters`): 9/11/13/14/15/18/19 reproduce their
§13.16-documented timelines EXACTLY (9 six handovers incl. h≈7.8 gate 6;
13 decoy retires at +3.5 s → real g3; 15 desperate tier at 51.48 s;
18/19 real gate 3 to 0.1 m) and run 11 diffs IDENTICAL against a
stashed-baseline replay — the new machinery is provably inert on every
bundle where current behaviour is right. On the wall bundles it fires as
designed: **31 promotes the wrong gate at the idx-6→7 handover (only
ready cluster, n=33 vs the real gate's n=3/age 0.1 s) and DISPLACES onto
the real gate 7 0.25 s later; 32 displaces at +0.7 s** — and 32's
subsequent fluke split then takes the normal handover path because the
anchor is already the crossed gate. Closed-loop: `test_vio_full_course`
GREEN (75 s); **the flagship `test_planner_full_course` is GREEN (80 s)
— it was documented-red (§13.15/§13.16, 5/8 with wrong-cluster promotion
at handover), exactly the class displacement fixes**; e2e 7/7 (main race
passes standalone in 70 s; its in-sequence failure is the documented
load flake); canary 17/17 (one load flake, passes standalone, rule 5).

**Owner rulings this session:** speed-over-reliability stands; and
**cross-attempt course memory from OUR OWN telemetry is ALLOWED** (prior
only, never blind waypoints) — the next rung after this set validates
live, unlocking turn anticipation for the Phase C ladder. Deferred/not
addressed: the ribbon-bearing discriminator (revisit only if displacement
proves insufficient live), the g3→4 aircraft-corridor clip margin, the
§13.5 launch clip (~2/10 tax), and the near-floor scrape belt.

### 13.18 Attempts 34–40: wall-breaker validated live at 8 gates/48.45 s; the parked-jet corridor; course memory v1 + the 4 m/s rung (2026-08-01)

Seven Training runs at 3 m/s on the (uncommitted) §13.17 wall-breaker set.
Mapping: 34 `20260801T110620Z` (5 gates), `110724Z` (6-s interrupted false
start, no evidence), 35 `110730Z` (**0 gates**), 36 `110817Z` (**8 gates /
48.45 s — best time yet, −2.0 s**), 37 `110931Z` (4), 38 `111035Z` (3),
39 `111144Z` (2), 40 `111232Z` (5). Owner directive received with this
data: **speed-first is absolute — no further investment in recovery once
off-track** (a completion outside the top 10 is worthless).

- **§13.17 validated live:** run 36 anchored and crossed the REAL gate
  idx-7 at (107.3,−8.3,−6.8) — the §13.17 wall — and continued to the real
  gate idx-8's plane. Every failure this session had `misses=0`: the
  wrong-gate touring pattern is gone.
- **Gate idx-8 IDENTIFIED: (111.2,3.9,−6.2)** (flight-frame). Run 36's
  approach frames show the ribbon threading it and exiting up-right toward
  the §13.17 "beam gate" (115.8,18.1,−4.0) — which is therefore almost
  certainly gate idx-9 (also retro-explains run 32's endgame: it flew
  through gate 9's aperture while the sim wanted gate 8). Run 36 died
  0.9 m low-left of gate 8's centre (threat-2 2.78 → tumble → reset) with
  fix age 0.95–2 s at the plane — the §13.15/§13.16 blind-zone alignment
  clip, ONE aperture-width from 9 gates.
- **THE PARKED JET (the single biggest loss source): a fighter's nose sits
  ON the g3→4 leg line** at gate-relative (+5,−5.5)±2 from the g3
  crossing, body parked on the −y side; frame-confirmed, with the RIBBON
  visibly bowing around it. Hit by **7 runs across two sessions** (34/36/
  37/40 + 25/26/33; impulse 1.3–6.1 — 37's 6.12 canopy strike near-fatal).
  Strike severity is a ±1 m lottery on the g3 crossing-exit spread.
- Other losses: 35 clipped gate 0's frame at launch (§13.5 slide family;
  ~1.5/10 runs die at/near launch — still open); 39 clipped gate 1; the
  post-clip 20 s searches never recover (now 0-for-12+ since §13.16) and
  grind the floor (t1 2 300–4 400) — pure waste under the owner directive.
- COLLISION message fields decoded en passant: for threat-2,
  `horizontal_minimum_delta` IS the impulse the bridge logs;
  `altitude_minimum_delta` carries no consistent meaning (0–332 across
  identical-class strikes) — no dodge-side signal there.

**Changes (course memory v1 + fail-fast + the Phase C rung):**

1. **`tools/build_course_hints.py` + `config/course_hints.toml`** (owner
   fair-play ruling 2026-08-01: self-measured from OUR OWN bundles only):
   per gate index, the median crossing-to-crossing `leg` vector (7 legs,
   n=2–14 runs) and `via_cross_m` mid-leg avoidance offsets where ≥2 runs
   recorded mid-leg threat-2 strikes — the tool independently derived
   **via +2.5 m (left of track) for the g4 leg from the 7 jet clips**,
   matching the frame analysis. Hand-seeded: g8 leg (run-36 anchored
   approach, ribbon-confirmed) and PROVISIONAL g9 (the beam gate).
2. **Estimator promotion prior** (`course_hints_legs` injected by
   run_vq2/replay_vio; `vio_hint_tol_m` 6.0): candidates within tol of
   (previous crossing + leg_k) are preferred and EXEMPT from the count
   floor (the §13.17 field had the real gate at n=3/age 0.1 s — floored —
   when the handover fired). Soft: no hint or no match → §13.16 behaviour
   byte-identical. Also applied in the desperate tier.
3. **Planner via offsets** (`course_hints_via`, `via_taper_m` 4.0): the
   approach aim shifts cross-track by the via magnitude far out, tapering
   to ZERO at the switch distance — crossing geometry untouched.
4. **Fail-fast** (`real3391.toml`, live-only): `recover_budget_s` 20→6.
5. **Phase C rung 3→4 m/s** (`real3391.toml`, live-only): cruise/crossing
   4.0, `[control] max_speed` 4.0, `miss_grace_s` 1.2→0.9 (status is 4 Hz;
   1 m/tick at 4 m/s). Criterion met per plan3 §5: run 36 was clean
   through the known 8 gates at 3.0. Physics note: blind-zone drift error
   ∝ 1/v (less time blind), clip impulse ∝ v — watch strike severity.

**Validation (2026-08-01):** units 112/112 across estimator/planner/mission
(3 new: hint promotion, hint no-op, via taper); lint clean. Hint-on
replays (`--config real3391.toml`, which now names the hints file;
replay_vio learned the same injection): **31 promotes the REAL gate 7
DIRECTLY at the fatal handover** (no wrong promotion at all); 32 had no
real-g7 cluster at its handover (nothing to hint) → the §13.17
displacement backstop still fixes it at +0.7 s — the layers compose; 36
replays all 8 handovers onto real gates and its idx-8 promotion lands
2.3 m from the hand-seeded g8 prediction; **13 (guard case): the decoy
promotion is GONE — the real gate 3 promotes instantly** instead of via
the 3.5 s probation retire. Bundle-config replays (no hints key) are
byte-identical to §13.17 behaviour by construction. Closed-loop at the
new rung (scratchpad 4.0/4.0/0.9 variant of the flagship, no hints):
**clean path GREEN** — idx-3 by 25 s with gate-relative error ~1 m and
σ 0.09 (vs ~30 s at 3.0) — but the INJECTED 3.8 m-fault miss recovery
FAILS at 4 m/s (recovers at 3.0; at 4.0 the excursion diverges → crash →
post-crash slide to the timeout). **Accepted deliberately under the
owner's no-recovery directive: a live miss at 4 m/s is a written-off run.
If the live rung shows clean-path failures (not recovery failures), drop
back to 3.0 — same-mechanism rule, plan3 §5.** Offline suites
(default.toml, no hints file): `test_vio_full_course` GREEN; the flagship
`test_planner_full_course` is measured BISTABLE on unchanged code paths —
green standalone this morning (80 s, §13.17 validation), back to the
§13.16-documented 5/8 signature twice this afternoon (injected idx-4 miss
recovers, dies in an idx-5 search; hints verified inert without config
keys — identical logic). The failing segment is the injected-fault
RECOVERY path, worthless per the owner directive; §13.15 adjudication
stands (does not block). If it matters later, the fix belongs to the
recovery machinery, not promotion.

**Open after this set:** launch hardening (35's gate-0 clip; §13.5 —
next set's top candidate with the g1 split also ~1 s fat), blind-zone
crossing accuracy (36's 0.9 m clip at g8 — speed helps, aim margins not
yet touched), the course past gate 9 (unknown), and retiring the 20 s
search entirely if 6 s still proves too generous.

### 13.19 Attempts 41–50: first 4 m/s session — pace confirmed, crossing clips are the rung's failure mode (2026-08-01 afternoon)

Ten runs on the §13.18 set (4 m/s + hints/vias + 6 s fail-fast). Mapping
41–50 = `122813Z`…`123438Z`. **Gates: 0,3,2,1,1,4,2,4,4,1 — nobody past
gate idx-3 — but the pace is transformed:** gate-3 splits 11.7–14.1 s (was
15.5–18.9 at 3 m/s), gate-4 best 16.76 s (was 20.02); run 42 did 3 gates
in 11.74 s. The 6 s fail-fast worked (every search death cost 6 s, not 20).

- **The rung's measured failure mode is gate-frame clips on the short
  early legs** — 41 clipped gate 0 (4.04), 44/45 gate 1 (4.13/3.14),
  43/47 the gate-2 area (3.34/4.36), 42 a 6.56 strike on the g3 leg:
  exactly plan3 §5's predicted first failure at a rung. Mechanism: turn
  radius at 4 m/s (v²/a ≈ 4.6 m) EQUALS the old 4.5 m switch distance —
  the lineup was still mid-turn at the plane. Response (plan3's own
  prescribed lever, live-only): `approach_offset_m` 4→6,
  `switch_distance_m` 4.5→6.5.
- **The 2.5 m jet via under-delivered**: 48/49 still grazed the jet at
  (49.5,−1.7)/(50.0,0.1) — the offset engages at the handover but path
  dynamics bend <1.5 m in the 5 m before the jet. Raised to 4.0
  (hand-edit in course_hints.toml; north side is open floor). Both
  grazes were survivable but the attitude wobble then cost the gate-4
  crossing (miss → 6 s search) — at 4 m/s a graze is no longer free.
- Hints rebuilt over all 27 bundles: legs g1–g3 now n=20/16/14 (medians
  moved <0.6 m — the datum-stability claim holds); g8/g9 hand-seeds
  re-added (still never split-confirmed).
- Offline: the 4 m/s scratchpad smoke with the new geometry flies the
  clean segment 4-gates-by-30 s, σ ≤0.35, zero clips/misses; the injected
  3.8 m-fault recovery still dies (unchanged, accepted — recovery path).

Open, ranked: launch/gate-0 quality at 4 m/s (41 again; §13.5 slide —
NEXT candidate), the g1/g2 short-leg crossings under the new geometry
(first live test pending), the jet with via 4.0, then gate 8/9.

### 13.20 Attempts 51–60: the hint exemption backfired on short legs — freshness + nearest-to-prediction + per-leg lineup geometry (2026-08-01)

Ten runs on the §13.19 geometry (approach 6 / switch 6.5, via 4.0).
Mapping 51–60 = `125404Z`…`125951Z`. **Gates 0,2,3,1,3,2,2,2,2,2 — worse
than 41–50 — with a new dominant signature: clean MISSES at gate idx-2
(several runs with ZERO threat-2 collisions).**

**Root cause (run 57 dissected, trace + `--clusters` field): MY §13.18
hint machinery introduced this failure.** At the g1→2 handover the field
held the REAL gate 2 (n=19, age 0.0 s, 0.35 m from the hint prediction)
AND a stale junk fragment (n=3, age 7.3 s, count-floor-flagged, ~3 m from
the prediction, ~1.7 m high — the §13.15 offset family). Both matched the
6 m hint window; the exemption saved the junk from the count floor; and
nearest-to-DRONE ordering picked the junk (it under-ranges, so it is
always nearer — §13.11's fragment bias re-imported inside the hint
window). Without hints this exact field promotes CORRECTLY. The g2
epidemic began precisely when hints first flew (41–50; 34–40 never died
at g2) — the geometry change (§13.19) only shrank the correction window:
on the 8.2 m leg at 4 m/s (2.05 s) probation (2 s) + grace (0.9 s) can
never fire in time, and the 6.5 m switch left 1.7 m of approach regime.

**Changes (offline-validated):**
1. **Hint matches must be FRESH** (fed within `displace_fresh_s` 1.0 s —
   reused knob): the exemption exists for a real gate that only just
   became visible (run 31: n=3, age 0.1 s); a stale thin fragment matches
   the same count shape but not the same age (run 57: age 7.3 s). This is
   THE discriminator between the two measured n=3 cases — position could
   not separate them (3.1 vs 3.4 m from prediction).
2. **Among hinted candidates, nearest-to-PREDICTION wins** (was
   nearest-to-drone), and a hint match now promotes directly.
3. `vio_hint_tol_m` 6.0 → 4.0 (excludes the flight-datum 4.9 m junk
   match; keeps run 31's widest real hit at 3.4 m).
4. **Per-leg lineup geometry** (`switch_leg_frac` 0.45, `switch_min_m`
   3.5): where course memory knows the leg, switch = 0.45×leg-length
   (floored at 3.5), approach tracks 0.5 inside it — the 8.2 m g2 leg
   gets a 3.7 m switch again while 15–19 m legs keep the §13.19 6.5 m
   lineup. Config values remain the long-leg/hint-less geometry.

**Validation:** units 114/114 (new: stale-fragment hint regression,
per-leg geometry; fresh-thin hint test updated); lint clean. Replays:
**57 now promotes the REAL gate 2 at the fatal handover** (junk excluded
by freshness); **31 promotes the real gate 7 DIRECTLY** (fresh n=3 hint
match — no displacement leg needed); 13's direct real-g3 promotion
unchanged. En-passant intel (online, per standing directive): the public
Elodin AIGP practice repo independently confirms our assumed camera
model exactly (640×360, f=320 px, centre (320,180), 20° up-tilt) — the
VQ1-spec intrinsics assumption is now double-sourced.

Open, unchanged rank: launch/gate-0 (51 died there again), the jet with
via 4.0 (first live test still pending — 51-60 never reached it
cleanly... 52's 4.18 clip context unverified), gates 8/9, course past 9.

### 13.21 Attempts 61–65: first flights of the repaired stack — the g2 wall is gone, the disease is terminal crossing precision (2026-08-01 evening, analysis only — no knob changed)

Five runs on the full §13.17–§13.20 stack. Mapping 61–65 =
`171823Z, 171859Z, 171945Z, 172007Z, 172111Z` (+ `frames_attempt61–65`).
Gates: **1, 4, 0, 2, 4.** Best splits (62): 5.66/10.32/12.56/16.12 s
through idx-4; 65 close behind (6.83/11.68/14.07/18.04) with ZERO
threat-2 collisions to that point — the cleanest 4-gate flight of the
campaign. **§13.19/§13.20 are live-validated: the 51–60 g2 miss epidemic
did not recur** (one g2 death in 5 runs, and it was detector blindness,
not the hint-junk promotion — see below). The bottleneck moved one leg
down the course, to g4.

**Per-run causes (traces + telemetry collision truth + frames):**
- **61** — crossed g0 (5.98 s), then a threat-2 strike on gate 1's frame
  at t+13.6 s (id 1001, impulse 3.07; |v| trace jumps 3.9→22 m/s =
  post-crash fiction). Crossing accuracy.
- **62** — g0–g3 clean, then hit the JET mid-leg at est (50,−3)
  **despite via 4.0** (id 1002, t+24.4/24.9 s, impulses 1.86+1.60, |v|
  4.1→1.8, survived), then missed g4 (below) → fail-fast search stop.
- **63** — gate-0 frame strike at t+10 s (id 1001, impulse 2.96) → sim
  crash-reset → `race_reset` (§13.16 stop working as designed). Same
  launch/g0 disease as 51.
- **64** — clipped gate 1 (id 1001, t+15.7 s, survived); then the ENTIRE
  8.2 m g2 leg flew with zero accepted fixes (fix_age 0.03→3.6 s
  monotone — the detector never saw g2 at all), prior-only crossing
  missed; then promotion latched a FRESH junk object at (24.8,25.5) —
  **17 m from the hint prediction** — and pursued it backwards (threat-2
  id 1002 at t+26.6 s en route). This went through the SOFT-hint
  fallback: with no candidate inside `hint_tol`, promotion behaves
  exactly as hint-less (`vio.py` §13.18 comment) — the §13.20 freshness
  and tolerance repairs never engage when the real gate is undetected.
  4 misses accumulated → `lost_visual`.
- **65** — g0–g3 immaculate, then the same g4 miss as 62.

**Taxonomy: 17 crossings attempted → 12 clean, 2 fatal frame strikes
(61@g1, 63@g0), 2 survivable clips (64@g1, 65's 0.12 threat-1 @g3), 3
plane-crossing misses (62@g4, 64@g2, 65@g4) ≈ 70 % per-gate success.
0.7^10 ≈ 3 % full-run probability — THAT is why the campaign feels
stuck: nothing is "broken", per-gate reliability is an order of
magnitude below what a 10+-gate course requires. Course memory is doing
its job (every promotion this session was on the real gate or within
~4 m of the hint prediction); memory fixes ACQUISITION, not the last
four blind metres through a 1.5 m aperture needing ±0.5 m from a
pipeline currently delivering ~±2 m at the plane.**

**The g3→g4 leg dissected (both fatal misses, frames + replay):**
1. **Multiple red gates are in view after the g3 crossing** (frames
   62/780, 65/710): a big near "AI-GP" portal (the one both runs
   chased) plus a smaller gate by the Station 17 pillar — and the blue
   ribbon visibly curves RIGHT toward the smaller one (frames 62/836,
   65/827). The hangar's station-gate clutter puts ≥2 candidates within
   a few metres on this leg.
2. **The anchor is irreproducible**: 65 flew anchor (58.7,−13.8,+0.5);
   offline replay of the same bundle promotes (57.7,−17.5,−0.1); the
   hint predicts (60.2,−11.5). Three positions spanning 6 m. The
   association tolerance (≤6 m) is wide enough to MERGE detections of
   two distinct objects into one blended anchor.
3. **Replay leg-4 long-baseline scale ratio = 1.37** (19 pairs, weight
   6.5) vs 0.9–1.0 on legs 1–2 — whatever was ranged on that leg does
   not fit the configured gate geometry. Consistent with mixed-object
   detections. (61/62's in-flight inner ratios 1.34/1.29 rhyme, for
   what the poisoned §13.9 metric is worth.)
4. **Via 4.0 destroys the lineup**: both runs arrived at the switch
   3.5–5 m off the gate normal axis (on the via side), the crossing
   lock froze the aim, and the plane was crossed ~2.4 m off-centre —
   frame 65/913 shows the real gate sliding past the RIGHT edge of
   frame 0.5 s after blindness. §13.19's own math predicted it: turn
   radius v²/a ≈ 4.6 m at 4 m/s; via 4.0 + switch 6.5 leaves ~2 m of
   travel to shed 4 m of lateral offset. It cannot converge.
5. **And the via still didn't clear the jet** — 62's realised mid-leg
   offset from the leg line was only ~1–2 m north (est track) when it
   took the hit at est (50,−3). The offset as applied delivers a
   fraction of its nominal 4 m by the jet's position.

Leaderboard re-read (owner, 2026-08-01): **10th ≈ 23 s now** (was 35 s
on 2026-07-30) — the bar is moving. Pace math: 4 gates ≈ 16–18 s at the
4 m/s rung; 23 s buys ~6 gates at this pace. Gate count still unknown
(owner: >10, close to 20). If ~20 gates is real, top-10 needs ~8+ m/s
AVERAGE and 1st (12 s) implies ~11 m/s — reliability-at-4 is a
waypoint, not the destination.

**Open (ranked): (1) terminal crossing precision at speed — the strike
+ miss epidemic (candidate directions, NOT yet implemented: crossing
speed rung-down inside the last ~8 m; refuse to lock the switch while
laterally off-axis; assoc-tol tightening at close range; known-decoy
blacklist in course memory). (2) The g4 leg: which portal is real
(slow recon run through g3–g6 with frames would settle it + seed the
hint), via placement/taper vs the jet. (3) 64's fully-blind g2
approach — unexplained detector blindness on an 8 m leg, needs frame
review. (4) Launch/gate-0 (63, and 51 before it). (5) Gate count /
course past g9 — the strategic unknown.**

### 13.22 Attempt 66 (first Claude-flown recon, 3 m/s) + external corroborations that reframe the crossing problem (2026-08-01 evening)

Owner handed the Training-attempt loop to Claude (2026-08-01). Ops note:
after ~2 h of sim idle the first `run_vq2 --reset` was silently eaten
(bringup died with `race_start_ms=-1` for 60 s); a `probe.py
--reset-check` cycle brought the sim back and the retry flew normally.
**If bringup shows `race_start_ms=-1`, reset again — don't debug.**

**Attempt 66** (`183710Z` + `frames_attempt66`, `config/recon3391.toml`
= real3391 at the 3 m/s rung, hints on): gates 0–2 clean
(5.74/12.55/15.46 s), then while approaching a CORRECT, fresh-fix gate-3
anchor (44.3,3.4,−1.6) it tracked ~2.7 m north-east of the approach
axis — the same systemic corner-cut as 61–65, now at 3 m/s — and
physically clipped a parked aircraft at est ≈ (45.2,6.0) BEFORE the
plane (threat-2 id 1002, 2.27 then 6.71 kg·m/s → tumble, post-crash
fiction, `lost_visual`). Two lessons: the off-axis approach is not a
4 m/s artefact, and around these gates an off-axis path doesn't just
miss — it hits the furniture. (Also: collision id 1001 ↔ gate frames,
id 1002 ↔ aircraft, consistent across 61–66.)

**External corroborations (2026-08-01 research sweep — hypotheses until
measured, but both independent sources agree):**
- **Elodin's public practice sim scores a gate pass only within
  ±0.75 m of centre** (`sim/course.py detect_gate_pass`: |dy|,|dz| ≤
  0.75 — the 1.5 m INNER aperture half-extent). If live 3391 matches,
  our fake_sim's ~3 m advancement bound is dangerously loose and every
  "clean miss with no collision" of 61–66 is explained: we cross the
  plane outside the aperture. Fake_sim's bound should be treated as
  measured-wrong until a live counter-example.
- **The MAVLab AIRR-winning system** (monocular + IMU + coarse map,
  9.2 m/s — the closest published analogue to our stack) crosses gates
  with: approach target 6 m out ON the gate centreline; a lateral
  control BLEND that spends ~60 % of authority killing centreline
  offset; a commit that is **conditional on alignment**, not distance;
  a slower "alignment speed" during acquisition; and
  **accelerate-never-brake once blind-committed** (braking lengthens
  blind time and pitches the up-tilted camera off the gate). Field
  consensus across Swift/AlphaPilot/MAVLab: nobody feeds back on the
  gate in the last metres — everyone locks the line while the gate is
  still visible and flies it open-loop. Full intel + ranked shortlist
  in `docs/plan3.md` §R.

### 13.23 Attempts 67–75 (Claude-flown): the crossing doctrine implemented — strikes down, anchor quality is now THE bottleneck (2026-08-01 evening)

Nine flights across an implement-fly-diagnose loop. **Change-set (all
offline-validated, 124 units green, replays 57/64/65 checked):**
1. **Alignment-gated blind commit** (planner): the through-switch fires
   only ON the gate axis (horizontal cross-track ≤ `align_lateral_m` 0.8
   AND cross-track speed ≤ `align_vlat_max` 1.2) or after
   `align_patience_s` 4 (zone-keyed clock — the first cut reset it at the
   switch boundary and attempt 70 wrestled 7 s); commit latches per index.
2. **Sliding centreline carrot** (`align_carrot_m` 3.0): pre-commit aim =
   the axis point 3 m ahead of the drone's own station (clamped to
   [approach point, plane−1.5 m]) — a static approach point measurably
   parked the drone at near-hover (70/71), corrupting the Mahony attitude
   (§13.2 mechanism) right before the blind commit.
3. **Alignment speed** (`align_speed_factor` 0.7 inside switch+
   `align_zone_m` 3) and **brake-free entries**: crossing speed capped by
   the NEXT leg (`short_leg_m` 10 → align speed) — frame-measured on 67:
   a post-crossing brake pitches the nose up ~20°, which + the 20° camera
   tilt = STARING AT THE CEILING (the recurring "blind g2 approach" of
   64/67 was self-inflicted). Gate 0 always crosses at align speed (the
   launch estimate is the measured worst — 68/70 crossed their estimated
   centre dead-on and grazed/missed true).
4. **Reset verifier** (`run_vq2` on_start): a single reset is eaten ~50 %
   of the time when the previous corpse rests against scenery (66/69/71/
   72 each burned a bringup); now re-sends until a FRESH countdown
   appears. Ops rule stands: `race_start_ms=-1` in bringup ⇒ reset again.
   Related mission fix: the race-time cap is bringup-exempt (attempt 67
   time_capped at t=0 on the PREVIOUS session's stale race status).
5. **Estimator hint machinery** (§13.21/§13.22 forensics): hint SANITY
   cap (`vio_hint_sane_m` 10 — run 64's fresh junk 17 m from the
   prediction promoted via the soft fallback and desperate re-anchor
   tier; both paths now refuse candidates far from an existing
   prediction), **continuous hint repair** (`vio_hint_repair_margin_m`
   1.5 — a fresh ready cluster beating the anchor's distance-to-
   prediction takes over, once per index; exists for the g4 portal trap
   where the wrong object gets fresh fixes forever so staleness/nearness
   triggers never fire), and the **anchor centre floor clamp**
   (`vio_anchor_min_centre_m` 0.55 — attempt 73's g4 anchor read
   z=+0.1, BELOW the pad datum, physically impossible for a 1.5 m
   aperture; the through-aim flew the bottom-bar region and brushed the
   adjacent jet).
6. **Per-leg speed caps from course memory** (`speed` key in
   course_hints.toml, hand-seeded g4=3.0; caps the leg AND the previous
   crossing): replay of 62/65 proves the real gate 4 is NEVER DETECTED
   at 4 m/s on that leg — acquisition there is camera-limited and 3 m/s
   is the only measured lever (all 7 historical g4 crossings).

**Results (gates: 71→3, 72→4, 73→4, 74→1, 75→3 vs 61–65's 1,4,0,2,4):
zero fatal crashes and zero race_resets in the last five runs — the
crossing-strike epidemic is measurably reduced (73's aligned slow g4
crossing tracked its anchor centre beautifully). What remains is ONE
disease: ANCHOR QUALITY AT HANDOVER.** Measured faces of it this
session: (a) 74's g1 anchor promoted ~3 m south of the true gate (still
within hint tolerance — run-to-run datum drift makes 2.6 m vs 3.4 m
from the prediction indistinguishable) and the drone hit the frame; (b)
73's g4 "ribbon gate" anchor with the below-floor z and a lateral bias
that walked the drone into the jet row (detector sees ONE object there
all leg — where the real g4 is, even at 3 m/s, is STILL unknown; the
73-frame detector dump shows only the tracked object + the far right-
row); (c) 75's idx-3 handover promoted NOTHING (blind search, 0
misses). The §13.21 conclusion sharpens: hint tolerances cannot
discriminate at the 2-4 m scale where the failures live — the next
lever is image-space (B1: project the predicted gate into the frame,
gate candidates on position + apparent size) and/or a PnP bias
investigation on oblique/low gates (74's y-bias, 73's z-bias are
DETECTOR-side, not clustering-side).

Open, ranked: (1) anchor bias at handover (B1 image-space gating / PnP
bias study on the failure frames — 73/74 bundles are the corpus); (2)
the real g4's position/identity (never detected in ANY 4 m/s bundle;
73's slow run saw only the biased ribbon-gate object — a hover-scan
recon AT the g3 crossing point may be needed); (3) launch datum quality
(68/70 g0 misses; z-datum offsets of 2-3 m on some runs); (4) gates
5-9 unreached since 36; (5) speed ladder resumes only after per-gate
survival >90 %.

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
