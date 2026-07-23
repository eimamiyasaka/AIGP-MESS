# Sim Findings — `AIGP_VQ1_3390` (VQ1 Phase 0)

Measured ground truth from the live simulator, captured with `tools/probe.py`. Every later
phase of `docs/plan.md` depends on these facts. The `AIGP_3379` update disabled most
telemetry the old plan assumed (attitude, position, odometry, gate poses) — this doc
confirms what actually survives. **Fill in the `> TODO` blocks from a real run; do not
leave guesses.**

> **Revision note (2026-07-23, `AIGP_3379` → `AIGP_VQ1_3390`).**
> Sections **1 and 2 (received telemetry, camera) carry over unchanged** — the reference
> client's receive path is byte-identical between `PyAIPilotExample-v2` and `-v4`, so
> every measurement below still stands.
> Section **3 (control authority) must be re-measured on 3390.** Two send-path bugs were
> found and fixed after these numbers were taken: `send_motors` had its arguments in the
> wrong order (motor commands were addressed to a nonexistent system, so "motors do
> nothing" was never actually tested), and `send_rates` now sets the new 3390 `type_mask`
> bit 16 for true rad/s body rates. Any §3 result predating that fix is void.
> The content pak also changed, so the Phase 1 frame corpus must be recaptured.

How this was captured:
```
uv run python tools/probe.py --duration 30      # surviving rates, num_gates, race status, collisions, camera
uv run python tools/probe.py --control-check    # which setpoint type moves the drone? does it self-stabilise?
uv run python tools/probe.py --advance-check     # how does active_gate_index advance?
```
Sim URL used: `udpin:127.0.0.1:14550`  ·  Date: `2026-07-03`

---

## 1. Surviving telemetry — what the sim still sends

Observed over a 30 s passive run:

```
ACTUATOR_OUTPUT_STATUS   ~94 Hz
ENCAPSULATED_DATA        ~4 Hz
HEARTBEAT                ~10 Hz
HIGHRES_IMU              ~116 Hz
TIMESYNC                 ~9 Hz
```

Representative final sample:

```
uptime: 29.0s
message rates (Hz) / counts:
  ACTUATOR_OUTPUT_STATUS              94.3 Hz   n=2738
  ENCAPSULATED_DATA                    4.0 Hz   n=115
  HEARTBEAT                            9.9 Hz   n=289
  HIGHRES_IMU                        115.9 Hz   n=3365
  TIMESYNC                             9.1 Hz   n=265
confirmed absent (as expected): ATTITUDE, LOCAL_POSITION_NED, ODOMETRY
imu_accel=(-3.00, -0.00, -9.34)  imu_gyro=(0.000, 0.000, -0.000)  motor_rpms=(0.05, 0.05, 0.05, 0.05)
track header: 0 gate(s)
race_status: active_gate=0 last_gate_race_time=-1 is_active=True is_finished=False (start_ms=93555 finish_ns=-1)
collisions seen: 0
camera: frames=13436 fps=497.5 resolution=(360, 640, 3)
```

- Confirm **disabled / absent** (old plan assumed these; v2 client says they're gone):
  - `ATTITUDE` absent? Yes — absent throughout the 30 s observe run.
  - `LOCAL_POSITION_NED` absent? Yes — absent throughout the 30 s observe run.
  - `ODOMETRY` absent? Yes — absent throughout the 30 s observe run.
- Confirm **present**: `HIGHRES_IMU` ~116 Hz; `HEARTBEAT` ~10 Hz;
  `ENCAPSULATED_DATA` (race status) ~4 Hz; `ACTUATOR_OUTPUT_STATUS` ~94 Hz.
- Track header: does `num_gates` still arrive (count known) even though per-gate poses are
  nulled? The bridge reported `track header: 0 gate(s)` throughout this run. That means no
  usable gate count was observed in this session, so per-gate pose nulling could not be
  evaluated from this output.

## 2. Camera — the primary nav sensor now

Camera frames decoded successfully over UDP 5600 during the observe run:

```
camera total: 15381 frames, 512.6 fps, resolution=(360, 640, 3)
```

- FPV frames decoding over UDP 5600? Yes.
- Frame rate ~480-510 decoded frames/s as measured by `tools/probe.py`; resolution
  `640x360`, BGR shape `(360, 640, 3)`. This frame rate is much higher than expected for
  a normal FPV stream, so verify whether the probe is counting every decoded frame exactly
  once before using this as a control-design assumption.
- What does a gate look like in-frame (colour, lit frame, shape)? `> TODO — the Phase 1 target`
- Save a corpus of frames (approach / centred / edge / empty) as Phase 1 fixtures: `> TODO path`
- Camera intrinsics / FoV if discoverable (else estimate from frames): `> TODO`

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

Observed over `uv run python tools/probe.py --duration 30`.

| message | rate (Hz) | notes |
|---|---|---|
| HEARTBEAT | ~10 | armed state |
| TIMESYNC | ~9 | timesync exchange |
| HIGHRES_IMU | ~116 | only proprioception → Phase 2 estimator |
| ENCAPSULATED_DATA | ~4 | race status present; no nonzero gate count observed |
| ACTUATOR_OUTPUT_STATUS | ~94 | motor outputs |
| COLLISION | 0 observed | event-driven; none during passive observe |
| FPV camera (UDP 5600) | ~480-510 measured | primary nav sensor → Phase 1; verify high measured fps |
| ~~ATTITUDE~~ | absent | disabled in `AIGP_3379` |
| ~~LOCAL_POSITION_NED~~ | absent | disabled in `AIGP_3379` |
| ~~ODOMETRY~~ | absent | disabled in `AIGP_3379` |

---

## Verdict — can we fly vision + inertial only?

> TODO — one paragraph. Green-light Phase 1 (gate detection looks feasible on the frame
> corpus, a controllable setpoint type exists), or flag a blocker (gates not visually
> distinguishable, no honoured setpoint type / no self-stabilisation, camera too slow)
> that changes the Phase 1–3 approach.
