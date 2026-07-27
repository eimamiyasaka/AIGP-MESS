# Sim Findings — `AIGP_VQ1_3390` (VQ1 Phase 0)

Measured ground truth from the live simulator, captured with `tools/probe.py`. Every later
phase of `docs/plan.md` depends on these facts. The `AIGP_3379` update disabled most
telemetry the old plan assumed (attitude, position, odometry, gate poses) — this doc
confirms what actually survives. **Fill in the `> TODO` blocks from a real run; do not
leave guesses.**

> **Revision note (2026-07-25, Session 1 re-measured live on `AIGP_VQ1_3390`).**
> The 2026-07-23 assumption that §1–2 carry over from 3379 was **wrong in the most
> important way possible**: a live 60 s observe run on 3390 shows `ATTITUDE`,
> `LOCAL_POSITION_NED`, and `ODOMETRY` **are being sent again** (the reference client
> never parsed them, so its byte-identical receive path proved nothing about what the
> sim transmits). §1–2 below are now the 3390 measurements. The camera "≈500 fps"
> mystery is also resolved: the true stream is ~30 Hz unique with every frame sent
> twice (~60 Hz total decodes on 3390).
> Section **3 (control authority) still must be measured on 3390** — the send-path
> fixes (motor arg order, rad/s bit 16) stand, and no valid §3 data exists yet.

> **Revision note (2026-07-27, Session 3 — first real closed-loop flight).**
> `tools/flight_check.py` with the assumed hover constant 0.25 **diverged
> violently** (takeoff ended 98 m down / 26 m east; the drone reached 34 m/s and
> finished ~300 m below the pad with **zero collisions** — there appears to be
> no terrain far off the course). The controller **commanded a mean thrust of
> 0.8448** (min 0.00 / max 1.00, saturating both ways) while failing to hold
> altitude. This **contradicts §3's Session-2b "liftoff at the 0.30 sweep
> step"** and instead matches Session 2's thrust-0.70 → |sf| 9.34 dwell (hover
> ≈ 0.70–0.75). True hover is likely ~0.7–0.85; **re-measure with the new
> `probe.py --thrust-check`** (sweep 0.10 → 0.95 from rest + airborne
> specific-force ratio; validated to recover fake_sim's 0.250 exactly) before
> the next flight. Secondary Session-3 facts from a 17 s at-rest pad capture
> (`runs/20260727T103306Z`): the `ATTITUDE` euler pitch read a **stable +0.311**
> (no flicker this time) while the `ODOMETRY` quaternion decodes to **−0.311**
> — opposite signs; the quat agrees exactly with the IMU gravity vector
> (−3.00, 0, −9.34), so the quat remains the stack's attitude source and the
> euler stream stays untrusted. `HIGHRES_IMU` arrived at **~47 Hz** (was
> 87–101). Track data confirmed absent on a mid-session connect (0
> `DATA_TRANSMISSION_HANDSHAKE` in 17 s) — a VQ run must start from a race
> start or reset.

> **Revision note (2026-07-27, Session 3b — `probe.py --thrust-check`).**
> Sweep output (full log in the session transcript):
> `0.10/0.15` pinned (|a| 9.81) → **at `0.20` the drone SLID OFF THE PAD**
> (threat-1 impulse 0.006, z fell to +18.9 m and rested on terrain — **the pad
> is elevated ~19 m above nearby terrain**; the tilted thrust pushes the drone
> off the edge at any sub-hover setting; fake_sim's pad-level plateau does not
> model this) → climbing off terrain from `0.35`, airborne readings
> `|a| = 11.18 @ 0.40`, `10.54 @ 0.45`, dwell `9.74 @ 0.419` (refined 0.422).
> **Static hover bracket: ≈ 0.40 ± 0.05** — supersedes BOTH prior §3 numbers
> (<0.30 and ~0.70–0.75). The airborne |a| *decreasing* while the command rose
> is impossible for a static thrust map: the drone was climbing 10–14 m/s, so
> suspect **velocity-dependent (vertical) drag or a nonlinear thrust curve** —
> unresolved; a settled flight_check hover (commanded-thrust mean at v≈0) will
> pin the static constant. Together with Session 3's ~47 Hz IMU and the
> vanished euler flicker, treat every 2026-07-25 §3 constant as *suspect —
> the build has likely been updated in place*. Interim: real-sim runs use
> `config/real.toml` (hover_thrust 0.40); default.toml keeps 0.25 so the
> offline fake_sim suite stays self-consistent until the value is locked in.

> **Revision note (2026-07-27, Session 3c — divergence root cause FOUND).**
> `flight_check --config config/real.toml` (hover 0.40) still diverged
> (mean commanded thrust 0.9043, aborted at 30 m by the new guard) — but this
> time with a full log bundle (`runs/20260727T111940Z`), and the trace is
> unambiguous: **the live sim's gyro + rate-command convention has the PITCH
> axis inverted relative to its own ODOMETRY quaternion.** Commanding +pitch
> rate reads back +gyro (rates tracked, 100% sign agreement) while the
> quaternion pitch moves the *opposite* way (−0.31 → −1.56 rad in 1.5 s: the
> controller "levelled" the drone into a −90° pitch-over at full thrust).
> Least-squares over the tumble: `gyro = diag(+0.75, −0.75, +0.75) @ ω_true`
> — **only pitch is flipped; roll/yaw are upright; tracking gain now ~0.75–0.9
> on all axes** (was 1.0/1.0/0.89). The quaternion is the truthful frame
> (it matches the IMU gravity vector at rest and the observed acceleration
> direction all through the runaway); the stable **+0.311** `ATTITUDE` euler
> pitch is in the *command/gyro* convention — consistent with the flip.
> **This also re-explains §3's motor-differential anomaly: the motor labels
> were never swapped — the gyro y-axis is inverted.** Fix deployed: the
> controller now maps true body rates to the command convention at the send
> boundary (`[control].rate_signs`; `config/real.toml` = `[1, -1, 1]`,
> default identity matches fake_sim). Hover 0.40 stands (the thrust-check
> dwell was zero-rate, unaffected by the flip).

> **Revision note (2026-07-27, Session 3d — the FULL convention, supersedes
> 3c's partial fix).** The Session-3c pitch-only patch flew again
> (`runs/20260727T112915Z`): takeoff and pitch/thrust behaved (levelled the
> pad tilt, reached the 2 m target, thrust settling ~0.25–0.31), then a pure
> ROLL-axis runaway — commanded negative roll, the quat obeyed, the physics
> accelerated the *opposite* way (−E to −7.9 m/s at the tilt cap). The quat's
> roll sign is inverted too; the pad pose is roll/yaw-degenerate, which is why
> the 3c gravity check could only validate pitch. Exhaustive fit over BOTH
> divergent bundles (676 samples, predicted thrust direction vs measured
> specific force): **the ODOMETRY quaternion is a left-handed-engine export —
> negating its x and z vector components gives the true attitude (mean
> cosine 0.974; next-best transform 0.879) — and against that true frame the
> gyro/rate-command interface is negated on ALL THREE axes with gain ~0.73**
> (fitted −0.70/−0.76/−0.69; the uniform inversion also re-explains the §3
> motor-differential "swap" and the stable +0.311 euler pitch). Velocity
> telemetry is fine at macro scale (reported v matches position over 0.3 s
> windows; sample-level derivative noise is repeated-physics-frame artefact).
> Fix deployed: `[estimation].quat_signs = [1,-1,1,-1]`,
> `[estimation].gyro_signs = [-1,-1,-1]`,
> `[control].rate_signs = [-1,-1,-1]` (all identity by default for fake_sim;
> set in `config/real.toml`). Hover: the commanded thrust while briefly
> stationary at 2 m suggests the static constant may sit nearer 0.30 than
> 0.40 — the next settled flight_check hold pins it.

> **Revision note (2026-07-27, Session 3e — CONTROL LOOP VALIDATED ON THE REAL
> SIM; Phase 3 gate met).** With the Session-3d convention maps applied,
> `flight_check --config config/real.toml` flew the full manoeuvre cleanly
> (`runs/20260727T120518Z`): takeoff settled 0.28 m, 10 m translate settled
> 0.24 m, 10 s hold with **position error mean 0.124 m / max 0.237 m, speed
> mean 0.017 m/s, drift 0.157 m, zero collisions**. The convention inversion
> was the entire cause of both earlier runaways.
> - **HOVER THRUST = 0.266** (measured: commanded 0.2655–0.2665 across the
>   settled hold at v ≈ 0). This supersedes every earlier estimate. Note the
>   original "< 0.30" guess was essentially right and **the Session-3b sweep's
>   0.40 was drag-contaminated** — it was read while climbing 10+ m/s, so the
>   IMU saw thrust minus drag. That independently **confirms substantial
>   vertical drag** at speed (§3's "no damping" holds only near hover).
> - Start pose now reads `yaw = +3.140` (was −3.140): expected — the corrected
>   quaternion negates yaw, and ±π is the same heading. Everything downstream
>   wraps yaw errors, and the flight confirms it.
> - §4 advance condition still unobserved: the 10 m check manoeuvre stops well
>   short of gate 0 (x = −23.3). It will be recorded from the first full VQ run.

How this was captured:
```
uv run python tools/probe.py --duration 30      # surviving rates, num_gates, race status, collisions, camera
uv run python tools/probe.py --control-check    # which setpoint type moves the drone? does it self-stabilise?
uv run python tools/probe.py --advance-check     # how does active_gate_index advance?
```
Sim URL used: `udpin:127.0.0.1:14550`  ·  Dates: `2026-07-03` (3379), `2026-07-25` (3390)

---

## 1. Surviving telemetry — what the sim sends (3390, 60 s passive run, 2026-07-25)

```
ACTUATOR_OUTPUT_STATUS   ~94 Hz
ATTITUDE                 ~115 Hz   ** back — was absent on 3379 **
ENCAPSULATED_DATA        ~4 Hz
HEARTBEAT                ~10 Hz
HIGHRES_IMU              ~87-101 Hz (was ~116 on 3379)
LOCAL_POSITION_NED       ~94 Hz    ** back — was absent on 3379 **
ODOMETRY                 ~73 Hz    ** back — was absent on 3379 **
TIMESYNC                 ~9 Hz
```

Representative sample (steady throughout the run):

```
uptime: 59.1s
  ACTUATOR_OUTPUT_STATUS              93.8 Hz   n=5560
  ATTITUDE                           115.1 Hz   n=6810
  ENCAPSULATED_DATA                    4.0 Hz   n=236
  HEARTBEAT                            9.9 Hz   n=587
  HIGHRES_IMU                         87.5 Hz   n=5727
  LOCAL_POSITION_NED                  94.3 Hz   n=5558
  ODOMETRY                            73.1 Hz   n=4319
  TIMESYNC                             9.1 Hz   n=540
imu_accel=(-3.00, -0.00, -9.34)  imu_gyro=(0.000, 0.000, -0.000)  motor_rpms=(0.05, 0.05, 0.05, 0.05)
track header: 0 gate(s)
race_status: active_gate=0 last_gate_race_time=-1 is_active=True is_finished=False (start_ms=36339 finish_ns=-1)
```

- **`ATTITUDE` / `LOCAL_POSITION_NED` / `ODOMETRY` are PRESENT on 3390.** The 3379
  finding of absence no longer holds. The v2→v4 reference-client diff could not have
  revealed this: the client never subscribed to these messages, so an unchanged receive
  path says nothing about what the sim transmits. This collapses Phase 2 to
  near-passthrough and lets Phase 3 close on real position/velocity feedback.
  - **Values confirmed LIVE** (15 s re-run, 2026-07-25, probe started before entering
    the VQ as instructed): at rest on the pad,
    `attitude_rpy=(0.000, ±0.311, -3.140)`, `position_ned=(-0.00, 0.00, 0.02)`,
    `velocity_ned=(0.00, 0.00, -0.00)`, odometry agreeing with
    `odom_quat=(0.001, -0.155, 0.000, -0.988)`. Plausible physical values, not
    nulled placeholders.
  - **Anomaly to watch:** the `ATTITUDE` euler pitch **alternates sign**
    (+0.311 / −0.311 rad between samples) while roll and yaw stay fixed — likely an
    euler-extraction artifact near yaw = ±π. Prefer the `ODOMETRY` quaternion as the
    attitude source; re-check once the drone actually rotates.
- Track header: `0 gate(s)` when connecting mid-session — but see below: **the full
  gate map arrives at race start / after a reset.**
- **THE GATE MAP IS REAL (Session 2b, 2026-07-25).** After a sim reset, track data
  arrived with **6 gates carrying genuine poses** — positions, orientations, and
  dimensions are NOT nulled on 3390:

  | id | pos_ned (N, E, D) | quat (w,x,y,z) | w × h |
  |---|---|---|---|
  | 0 | (−23.30, −0.40, −0.03) | (0.707, 0, 0, 0.707) | 2.72 × 2.72 |
  | 1 | (−46.89, −2.50, 5.07) | (0.707, 0, 0, 0.707) | 2.72 × 2.72 |
  | 2 | (−74.59, 1.20, 13.67) | (0.707, 0, 0, 0.707) | 2.72 × 2.72 |
  | 3 | (−111.49, −5.10, 24.57) | (0.707, 0, 0, 0.707) | 2.72 × 2.72 |
  | 4 | (−135.49, −0.80, 25.36) | (0.707, 0, 0, 0.707) | 2.72 × 2.72 |
  | 5 | (−159.19, −4.40, 25.97) | (0.707, 0, 0, 0.707) | 2.72 × 2.72 |

  The course runs along −x (exactly where the nose points), ~160 m long, descending
  ~26 m (NED z-down), with small ±5 m lateral offsets. All gates share one orientation
  (90° about z → gate plane normal along the x axis) and the 2.72 m outer dimension
  matches the spec's 2.7 m outer boundary. **Combined with live pose telemetry, VQ1 is
  a known-map waypoint problem again.**
- **False starts DSQ (Session 2b).** A reset restarts a countdown:
  `race_start_boot_time_ms` lands ~3.3 s after (re)boot, and runs where we commanded
  motion around/before that instant were **disqualified as false starts** (observed in
  the sim UI). The mission must hold still until
  `sim_boot_time_ms >= race_start_boot_time_ms` (the probe's reset helper now waits
  for this). How a DSQ manifests in telemetry is still unknown — capture race_status
  during a deliberate false start if the chance arises.
- **Start pose:** yaw ≈ −π — the nose points along −x ("south" in NED), so a
  "north" (+x) velocity command flies the drone backwards, away from the course.
  Motion commands must be taken along the current yaw (probe now does this).
- Race status: `is_active` flips True and the drone **auto-arms** (armed False→True,
  `race_start_boot_time_ms` set) when the VQ session starts — we never send an arm
  command. The race clock runs while the drone sits on the pad.
- Resting `imu_accel=(-3.00, -0.00, -9.34)`: **explained.** |a| = 9.81 exactly, tilted
  17.8° — and `ATTITUDE` pitch reads 0.311 rad = 17.8° nose-up, with
  g·sin(17.8°)=3.00 and g·cos(17.8°)=9.34 matching the accel components exactly. The
  IMU is plain body-frame (FRD); the drone rests nose-up 17.8° on the start pad. No
  camera-frame confusion. (With the camera's additional 20° tilt, the lens looks
  ~38° above horizontal at rest — consistent with the gates appearing centred in the
  corpus frames.)

## 2. Camera — measured on 3390 (2026-07-25, 60 s run)

```
camera: total=3566 (59.4 fps)  unique=1785 (29.7 fps)  duplicates=1781
        resolution=(360, 640, 3)  frame_id min=485 max=2286  id_gaps=17
```

- FPV frames decoding over UDP 5600? Yes, 640x360 BGR as spec.
- **Cadence resolved: the true stream is ~30 Hz unique frames, with every frame
  transmitted twice** (duplicates ≈ unique for the whole run). Perception must
  de-duplicate by `frame_id`; design to the spec 30 Hz. The old 3379 "≈500 fps" number
  does not reproduce on 3390 (~60 Hz total decodes here) and is moot either way now
  that unique-frame counting is in place.
- Frame loss is minor: 17 id gaps out of ~1800 unique frames (~1%).
- **What a gate looks like** (from the saved corpus, start-pad view): a brightly glowing
  **red/pink square frame** on a dark desaturated grey/black city-canyon background —
  extremely high colour contrast. The **active course line is drawn in-world as a glowing
  blue/cyan ribbon** threading through the gates, and upcoming gates are visible in a
  receding line ahead (nearest gate large and centred from the pad, several more small
  behind it). The nearest gate encloses a blue/teal inner marker. Classical CV
  (red-saturation threshold → quad/contour extraction) looks very feasible; the blue
  ribbon is an additional, possibly even easier, guidance cue.
- Corpus saved: `runs/corpus_3390/` — 116 de-duplicated frames at ~2/s over 60 s,
  filenames `frame_<frame_id>_<sim_time_ns>.jpg`. All are static start-pad views
  (passive session); approach/edge/pass views still need capturing once we can fly.
- Camera intrinsics: per spec (`fx=fy=320`, `cx=320`, `cy=180`, no distortion);
  nothing observed contradicts it.

## 3. Control authority — measured on 3390 (2026-07-25)

Two runs: the first (sequential) was contaminated by a velocity-setpoint runaway; the
second (reset-isolated, "Session 2b") re-measured the starred numbers cleanly. Where
they differ, Session 2b wins.

**Session 2b clean results:**
- Rate calibration (airborne, 2 s each): commanded 0.5 rad/s → mean gyro **pitch
  0.499, roll 0.500** (exact), **yaw 0.443** — the yaw shortfall (~11%) reproduced
  across both runs (0.433/0.443), so treat yaw as having a slightly lower tracking
  gain or slew limit; closed-loop yaw control absorbs this.
- Bit-16 A/B, clean: **−2.572 ratio confirmed** (legacy mask inverted and ~2.6x).
- Thrust: **liftoff already at 0.30** (first sweep step — climbing ~1 m/s² at 0.30,
  z −11.8 m by 0.35). True hover is **below 0.30**; idle motor output at rest is 0.05.
  Re-run the sweep (now 0.10 → 0.60) to bracket it.
  **⚠ CONTRADICTED by Session 3 (2026-07-27, see revision note): closed-loop
  flight at hover=0.25 sank while commanding a mean thrust of 0.84 — hover is
  NOT below 0.30. Do not trust this bullet; re-measure with
  `probe.py --thrust-check` (0.10 → 0.95 + airborne |accel| ratio).**
- Attitude-hold dwell at 0.30: gyro exactly zero (peak 0.000) — but the hold keeps
  the **initial pad attitude (17.8° nose-up)**, so the tilted thrust vector
  accelerated the drone to ~9.5 m/s horizontally (toward −x, the course direction)
  over the dwell. Zero-rates hold ≠ level hover: the outer loop must actively level
  the drone after takeoff.
- Motors, clean from rest: collective 0.35 lifts (z −6.6 m in 2 s); rpm echo exact.
  Differential FL/FR=0.40 / BL/BR=0.30 → mean gyro pitch **−3.18 rad/s, reproducing
  the first run exactly**: commanding the "front" pair high pitches nose-DOWN, so
  actuator indices 0/1 are the REAR pair (or pitch sign is inverted) — the assumed
  FL/FR/BL/BR order is wrong in exactly one consistent way. Motors are fallback only;
  resolve the labels if we ever need them.
- Velocity probe (2 s, from rest): drove the drone into the ground — a stream of
  threat-1 environment collisions (impulse 0.005–0.114) at command rate, confirming
  both that velocity setpoints remain broken and that **ground scrapes spam threat-1
  COLLISION messages** (the bridge now rate-limits the log; the mission must not
  treat threat-1 scrapes as terminal).
- Position setpoint probe: output drowned by the collision spam — behaviour still
  unknown; low priority now that the waypoint cascade is the plan.

- **`SET_ATTITUDE_TARGET` rates + thrust: HONOURED, PRECISELY — this is our control
  path.** Commanded 0.5 rad/s read back as mean gyro **0.500** on pitch and **0.500**
  on roll (exact tracking → the sim runs an internal body-rate controller). Yaw read
  back 0.433* (re-measure clean). Zero rates → gyro ≈ 0, attitude holds, no tumble
  (gyro_peak 0.386 over a 10 s dwell mid-runaway).
- **Bit-16 A/B (yaw 0.5 rad/s): legacy mask 128 gave −1.115 vs 0.433 with mask 144 —
  ratio −2.57: the legacy scaling is inverted AND ~2.6x.** Never send rates without
  bit 16.
- **`SET_POSITION_TARGET_LOCAL_NED` velocity: BROKEN / not velocity tracking.**
  A 4 s "1 m/s nose-forward" command produced ~15 m/s horizontal and −28 m/s vertical
  velocity (position 0 → (36, −3, −97)); a following 10 s zero-velocity command did
  **not** brake it — momentum persisted undamped for the rest of the run. Direction of
  motion did not match the commanded NED vector either. Do not use for flight.
- **`SET_ACTUATOR_CONTROL_TARGET` motors: HONOURED.** Collective 0.70 echoed exactly in
  `ACTUATOR_OUTPUT_STATUS` (0.70 x4). Differential FL/FR=0.75 vs BL/BR=0.65 produced a
  strong pitch-axis response, mean gyro y = **−3.18 rad/s*** — pitch-axis mapping
  confirmed; the sign implies our assumed FL/FR/BL/BR ordering may be front/back
  swapped (re-measure clean from rest).
- **Self-stabilisation: rate-level only.** The sim holds attitude under zero rates but
  provides **no velocity damping / no drag deceleration** — momentum persists until
  countered. Outer loops (velocity, position) are ours to close, on the live pose
  telemetry.
- Hover thrust*: the sweep ran mid-runaway and is unusable; at thrust 0.70 with zero
  rates, |specific force| ≈ 9.34 (slightly below g) → true hover ≈ 0.70–0.75. The
  reworked check measures liftoff thrust from rest instead.
- Arm/mode handshake: none needed — the VQ auto-arms; no SET_MODE/offboard handshake
  was sent at any point and every honoured command worked.
- `ODOMETRY` velocity appears to be **body-frame** (child frame), while
  `LOCAL_POSITION_NED` velocity is world-NED — the two disagreed exactly as that
  convention predicts during the runaway. Use LOCAL_POSITION_NED for world velocity.
- Reset command `MAVLINK_CMD_SIM_RESET = 31000`: **works, cheap (~2 s), reliable.**
  Timer restarts (`race_start_boot_time_ms` 37845 → 3298), drone respawns on the pad
  (visually confirmed), **stays armed** (no re-arm needed), `active_gate_index` and
  `last_gate_race_time` unchanged, `is_active` stays True.
- **Track data arrives after a reset: `track data: 6 gates received`.** Session 1 saw
  0 gates only because we connected mid-session — the sim transmits track data at race
  start. **num_gates = 6.** Whether the per-gate poses are real or nulled was not
  printed by this probe version — the reworked check prints them; this is the single
  most valuable open question (real poses ⇒ waypoint flying is back on the table).

## 4. Gate clearing & finish — MEASURED (2026-07-27, Session 4: the winning VQ1 run)

Captured from the first complete VQ1 run (`runs/20260727T130252Z`, all 6 gates,
`race_finished` in 71.8 s). Position at each `active_gate_index` increment, with
the drone crossing every plane perpendicular at the planner's 1.5 m/s gate speed:

```
idx 0->1: pos=( -23.49, -0.39, -0.60)  gate0 x= -23.30  past plane 0.19 m
idx 1->2: pos=( -46.96, -2.47,  4.45)  gate1 x= -46.89  past plane 0.07 m
idx 2->3: pos=( -74.73,  1.16, 13.01)  gate2 x= -74.59  past plane 0.14 m
idx 3->4: pos=(-111.70, -5.06, 23.92)  gate3 x=-111.49  past plane 0.21 m
idx 4->5: pos=(-135.63, -0.86, 24.81)  gate4 x=-135.49  past plane 0.14 m
idx 5->6: pos=(-159.20, -4.35, 25.44)  gate5 x=-159.19  past plane 0.01 m
```

- **Advance condition: plane crossing — the working assumption was RIGHT.** Every
  increment lands 0.01–0.21 m *past* the gate plane. At 1.5 m/s with race status
  at 4 Hz the sampling granularity alone is ~0.38 m, so the observations are
  consistent with the index flipping exactly at the plane. `fake_sim`'s
  plane-crossing model needs no change. (A radius rule is not excluded by this
  data — we always flew through the centre — but nothing contradicts the plane.)
- **`last_gate_race_time` updates on every pass, in NANOSECONDS since race
  start** (13552926063 ns at the gate-0 pass, vs 13671 ms of wall clock measured
  from our own status stream — the 0.12 s gap is 4 Hz status latency). The field
  is ns, not ms; do not compare it to `sim_boot_time_ms` without scaling.
- **Index order is the fly order**: 0→1→2→3→4→5→6, strictly sequential, no skips.
- **The finish:** after the 6th pass `is_finished` goes true and
  `race_finish_time_ns = 71623794555` — **exactly equal to the final
  `last_gate_race_time`**, i.e. the race ends on the last gate crossing, with no
  separate finish line.
- Off-axis clearance at each crossing was 0.54–0.67 m from the centre, of which
  0.5 m is our deliberate `gate_aim_up_m`; residual tracking error was only
  0.05–0.17 m against a 0.75 m inner half-aperture.

## 5. Collisions

- Are `COLLISION` messages emitted? **Yes** — one observed during the Session 2 runaway:
  `id=1002 (environment) threat_level=2 impulse=34.263 kg·m/s`.
- On that environment hit: the sim did **not** reset or freeze, `active_gate_index` did
  **not** rewind (0 before and after), the race stayed active, and the drone kept
  flying (tumbled through it — gyro peak 14.3 rad/s). At minimum, a threat-2
  environment clip is survivable and non-terminal.
- Gate collisions (`id=1001`) not yet observed — deliberate gate-clip test still TODO.
  Note the winning VQ1 run (Session 4) logged **zero collisions of any kind** over
  the whole 91 s: no gate clips, and no ground scrapes either, so a clean flight
  produces a silent collision channel.
- Whether collisions incur a score/time penalty is not observable from telemetry;
  assume unknown.

---

## Message rate table

Observed over `uv run python tools/probe.py --duration 60` on `AIGP_VQ1_3390`
(2026-07-25).

| message | rate (Hz) | notes |
|---|---|---|
| HEARTBEAT | ~10 | armed state (armed=True without us arming) |
| TIMESYNC | ~9 | timesync exchange |
| HIGHRES_IMU | ~87–101 | raw IMU; rest vector tilted 17.8° (see §1); **~47 Hz in Session 3 (2026-07-27)** |
| ATTITUDE | ~115 | **back on 3390**; live values; euler pitch sign flickers near yaw=±π |
| LOCAL_POSITION_NED | ~94 | **back on 3390**; live values (pad at origin, z=0.02) |
| ODOMETRY | ~73 | **back on 3390**; live values; quat is the preferred attitude source |
| ENCAPSULATED_DATA | ~4 | race status present; gate count still 0 |
| ACTUATOR_OUTPUT_STATUS | ~94 | motor outputs (0.05 idle at rest) |
| COLLISION | 0 observed | event-driven; none during passive observe |
| FPV camera (UDP 5600) | ~30 unique (~60 total) | each frame sent twice; de-dup by frame_id |

---

## Verdict (2026-07-25)

**Green light — and the problem is easier than planned.** VQ1 on `AIGP_VQ1_3390` is a
**known-map waypoint problem with full state feedback**: live position/velocity
(`LOCAL_POSITION_NED`) and attitude (`ODOMETRY` quaternion), plus a real 6-gate map
(~160 m along −x, descending 26 m) delivered at race start. The control interface is
the sim's exact internal body-rate controller (`send_rates`, bit 16 always set);
velocity setpoints are broken and must never be used. What we build: a cascaded
position/velocity → tilt + thrust → body-rates controller, a waypoint sequencer
through the six gate centres, and a mission layer that (a) **waits for
`sim_boot_time_ms >= race_start_boot_time_ms` before moving — a false start is a
DSQ**, (b) confirms each pass via `active_gate_index`, and (c) tolerates threat-1
scrapes. The camera (30 Hz, trivially detectable gates) is demoted to an optional
cross-check. Remaining unknowns, none blocking: exact hover thrust (<0.30 — re-sweep
from 0.10), the `active_gate_index` advance condition, gate-collision behaviour, and
how a DSQ shows up in telemetry.
