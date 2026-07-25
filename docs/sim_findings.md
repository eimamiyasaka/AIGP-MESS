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
- Track header: still `0 gate(s)` for the full 60 s — no usable gate count or poses.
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

## 3. Control authority — what moves the drone, and does it self-stabilise

> TODO — paste the `--control-check` summary for each setpoint type.

- Does `SET_POSITION_TARGET_LOCAL_NED` **velocity** move the drone? `> TODO`
- Does `SET_ATTITUDE_TARGET` (rates + thrust) move it? `> TODO`
- Does `SET_ACTUATOR_CONTROL_TARGET` (motor) move it? `> TODO`
- **Does the sim self-stabilise** — does a hover/zero-velocity command hold attitude, or
  does it tumble? `> TODO — THE key finding; sizes Phases 2–3`
- Arm/mode handshake required (arm only, or SET_MODE/offboard)? `> TODO`
- Reset command `MAVLINK_CMD_SIM_RESET = 31000` — observed effect? `> TODO`

## 4. Gate clearing & finish

> TODO — paste the `active_gate_index` transitions from `--advance-check`.

- Exact condition `active_gate_index` advances (plane cross / radius / direction)? `> TODO`
- Does `last_gate_race_time` update on each pass? `> TODO`
- Is index order the fly order? `> TODO`
- What does the end of the race look like (`is_finished` true, `race_finish_time_ns >= 0`)? `> TODO`

## 5. Collisions

- Are `COLLISION` messages emitted? None observed during the passive 30 s observe run.
- Fields: `id` (1001 gate / 1002 environment), `threat_level` (1–2), impulse magnitude — observed values? `> TODO`
- On a clip/crash, does the sim reset / freeze / penalise? `> TODO`
- If it resets, does `active_gate_index` rewind (Phase 5 must detect this)? `> TODO`

---

## Message rate table

Observed over `uv run python tools/probe.py --duration 60` on `AIGP_VQ1_3390`
(2026-07-25).

| message | rate (Hz) | notes |
|---|---|---|
| HEARTBEAT | ~10 | armed state (armed=True without us arming) |
| TIMESYNC | ~9 | timesync exchange |
| HIGHRES_IMU | ~87–101 | raw IMU; rest vector tilted 17.8° (see §1) |
| ATTITUDE | ~115 | **back on 3390**; live values; euler pitch sign flickers near yaw=±π |
| LOCAL_POSITION_NED | ~94 | **back on 3390**; live values (pad at origin, z=0.02) |
| ODOMETRY | ~73 | **back on 3390**; live values; quat is the preferred attitude source |
| ENCAPSULATED_DATA | ~4 | race status present; gate count still 0 |
| ACTUATOR_OUTPUT_STATUS | ~94 | motor outputs (0.05 idle at rest) |
| COLLISION | 0 observed | event-driven; none during passive observe |
| FPV camera (UDP 5600) | ~30 unique (~60 total) | each frame sent twice; de-dup by frame_id |

---

## Verdict — can we fly vision + inertial only?

> TODO — one paragraph. Green-light Phase 1 (gate detection looks feasible on the frame
> corpus, a controllable setpoint type exists), or flag a blocker (gates not visually
> distinguishable, no honoured setpoint type / no self-stabilisation, camera too slow)
> that changes the Phase 1–3 approach.
