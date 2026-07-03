# Sim Findings — `AIGP_3379` (VQ1 Phase 0)

Measured ground truth from the live simulator, captured with `tools/probe.py`. Every later
phase of `docs/plan.md` depends on these facts. The `AIGP_3379` update disabled most
telemetry the old plan assumed (attitude, position, odometry, gate poses) — this doc
confirms what actually survives. **Fill in the `> TODO` blocks from a real run; do not
leave guesses.**

How this was captured:
```
uv run python tools/probe.py --observe         # surviving rates, num_gates, race status, collisions, camera
uv run python tools/probe.py --control-check    # which setpoint type moves the drone? does it self-stabilise?
uv run python tools/probe.py --advance-check     # how does active_gate_index advance?
```
Sim URL used: `> TODO (e.g. udpin:0.0.0.0:14550)`  ·  Date: `> TODO`

---

## 1. Surviving telemetry — what the sim still sends

> TODO — paste the rates block from `--observe`.

- Confirm **disabled / absent** (old plan assumed these; v2 client says they're gone):
  - `ATTITUDE` absent? `> TODO`
  - `LOCAL_POSITION_NED` absent? `> TODO`
  - `ODOMETRY` absent? `> TODO`
- Confirm **present**: `HIGHRES_IMU` rate `> TODO`; `HEARTBEAT` `> TODO`;
  `ENCAPSULATED_DATA` (race status) `> TODO`; `ACTUATOR_OUTPUT_STATUS` `> TODO`.
- Track header: does `num_gates` still arrive (count known) even though per-gate poses are
  nulled? `> TODO` — and are the poses in fact zero/null? `> TODO`

## 2. Camera — the primary nav sensor now

> TODO — paste the camera-check summary from `--observe`.

- FPV frames decoding over UDP 5600? `> TODO`
- Frame rate `> TODO` · resolution `> TODO`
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

- Are `COLLISION` messages emitted? `> TODO`
- Fields: `id` (1001 gate / 1002 environment), `threat_level` (1–2), impulse magnitude — observed values? `> TODO`
- On a clip/crash, does the sim reset / freeze / penalise? `> TODO`
- If it resets, does `active_gate_index` rewind (Phase 5 must detect this)? `> TODO`

---

## Message rate table

> TODO — paste the rates block from `--observe`.

| message | rate (Hz) | notes |
|---|---|---|
| HEARTBEAT | `> TODO` | armed state |
| TIMESYNC | `> TODO` | |
| HIGHRES_IMU | `> TODO` | only proprioception → Phase 2 estimator |
| ENCAPSULATED_DATA | `> TODO` | race status + (poseless) track header |
| ACTUATOR_OUTPUT_STATUS | `> TODO` | motor outputs |
| COLLISION | `> TODO` | event-driven |
| FPV camera (UDP 5600) | `> TODO` | primary nav sensor → Phase 1 |
| ~~ATTITUDE~~ | absent | disabled in `AIGP_3379` |
| ~~LOCAL_POSITION_NED~~ | absent | disabled in `AIGP_3379` |
| ~~ODOMETRY~~ | absent | disabled in `AIGP_3379` |

---

## Verdict — can we fly vision + inertial only?

> TODO — one paragraph. Green-light Phase 1 (gate detection looks feasible on the frame
> corpus, a controllable setpoint type exists), or flag a blocker (gates not visually
> distinguishable, no honoured setpoint type / no self-stabilisation, camera too slow)
> that changes the Phase 1–3 approach.
