# VQ2 Handoff Brief

Context transfer for a fresh session picking up the VQ2 effort. Read this
first, then `docs/plan2.md` (the plan), then `docs/sim_findings.md` (VQ1
measured ground truth), then `CLAUDE.md` (architecture).

---

## Your mission

Take the AIGP autonomous drone racing stack from "won VQ1" to "top-10 time on
the VQ2 leaderboard". The full phased plan is in `docs/plan2.md`. Your job is
to execute it, phase by phase, adapting it as measurements come in.

**Current state:**
- VQ1 is **complete and won** — 6/6 gates, 71.8 s, `runs/20260727T130252Z`.
- We are on branch `vq2`. Nothing for VQ2 is built yet.
- `docs/plan2.md` is written and current. `docs/plan.md` is the VQ1 plan,
  kept for reference.
- The VQ2 simulator (`AIGP_3391/`) and reference client
  (`PyAIPilotExample-v4-VQ2/`) are in the repo, unpacked.
- **Nothing in the VQ2 drop has been probed yet.** Phase 0 has not run.

---

## The single most important rule

**Measure. Never infer. Never trust documentation over probe output.**

This is not generic caution — it is the specific, expensive lesson of this
project:

- The reference client contains comments stating that `ATTITUDE`,
  `LOCAL_POSITION_NED`, and `ODOMETRY` are disabled and that gate poses "will
  be nulled". Those comments were **already in the VQ1 client**, and they were
  **false** — the streams ran at 115/94/73 Hz and the gate map had real poses.
  Believing them cost an entire plan revision (plan v2).
- The VQ2 client is **byte-identical** to the VQ1 client. It carries the same
  false-on-3390 comments. It tells you nothing.
- The live sim build has changed **in place** mid-session before, silently
  invalidating three separately "measured" constants.

So: a fact enters `docs/sim_findings2.md` only when it came out of
`tools/probe.py` against the running sim. Everything else is a hypothesis.

---

## The technical spec does not exist — this changes things

VQ2 was announced with an "updated technical specification". **It was never
published / cannot be found.** The only spec in the repo is the VQ1-era
`docs/260624_Technical_Spec_0003.pdf`.

`docs/plan2.md` has several items pinned to that spec. Since it does not
exist, resolve each one as follows:

| Unknown | Resolution without a spec |
|---|---|
| **Gate dimensions** (VQ1: 2.7 m outer / 1.5 m inner) | **Critical — measure it.** The track-data struct carries per-gate `width`/`height` (`mavlink_rx.py:252`); on 3390 these read 2.72 × 2.72. If they survive on 3391, that IS the answer, even if poses are nulled. Print them in Phase 0. |
| **Camera intrinsics** (`fx=fy=320`, `cx=320`, `cy=180`) | Assume VQ1 values; verify by checking PnP range consistency against apparent-size change over a known translation. Frame size is directly observable. |
| **Run cap** (VQ1: 8 min) | Assume 480 s from race start and budget to ~470 s, as VQ1 did. Confirm opportunistically by observing whether a long Training run is terminated. |
| **Attempt limits** | **Assume Competitive attempts are scarce until proven otherwise.** This is the conservative branch: it means fly the fastest *reliably clean* rung, not the fastest ever achieved. Revisit only if the sim UI or organisers confirm unlimited attempts. |
| **How to start a Competitive vs Training flight** | Directly observable in the sim UI during Phase 0. Have the user record it. |
| **Collision time penalties** | Not observable from telemetry (this was also unresolved in VQ1). Assume contact is costly; fly clean. |
| **Command rate / heartbeat limits** | Keep the VQ1 spec constraints: command rate strictly < 100 Hz (we use 90), heartbeat ≥ 2 Hz, physics 120 Hz. These are already implemented correctly. |

**Why gate dimensions matter more than anything else on that list:** PnP range
is linear in assumed gate size. If VQ2 gates are a different size and we
assume VQ1's, *every* range estimate is wrong by that exact ratio — the drone
will consistently mis-time braking and gate entry, at speed, in a way that
looks like a control bug rather than a scale error. Nail this in Phase 0.

---

## What you cannot do yourself

**You cannot run the live simulator.** It is a Windows GUI app requiring an
authenticated VQ session. The user must launch it, log in, and enter the
qualifier before any probe or flight run.

Practical consequence: **live sim sessions are the scarce resource.** Plan them.
Before asking the user to start a session, have every script you want to run
ready and tested against `fake_sim`, and batch the measurements. A wasted
session is expensive; a session that gathers ten answers instead of one is
how this project moves.

When you need the user to run something interactively, suggest they type
`! <command>` in the prompt so output lands in the conversation.

---

## Start here: Phase 0

Phase 0 is blocking. Nothing else is safe to build. It needs one live sim
session and it must produce `docs/sim_findings2.md`.

Measure, in one session:

1. **Telemetry budget** — `probe.py --duration 60`. Which messages survive,
   at what rates. Specifically: are `ATTITUDE` / `LOCAL_POSITION_NED` /
   `ODOMETRY` actually gone this time?
2. **Track data** — `probe.py --reset-check`. Does it arrive at race
   start/reset? How many gates? **Are poses real or nulled? Are `width`/
   `height` populated?** This decides whether `WaypointPlanner` lives or dies.
3. **Control authority** — `probe.py --control-check` and `--thrust-check`.
   Does bit-16 rad/s still hold? Hover thrust (VQ1: 0.266)? Rate gains
   (~0.73)? **And re-derive the sign conventions against accelerometer
   gravity** — see the trap below.
4. **Frame corpus** — `probe.py --save-frames runs/corpus_3391/`. Approach,
   centred, edge/partial, no-gate, motion-blurred. **This is the long pole for
   the whole project** — Phase 3 perception cannot start without it, and it
   costs nothing extra to capture during the same session.
5. **Course shape** — gate count and approximate length, for the time budget.
6. **Manually, from the sim UI** — how Training vs Competitive flights are
   started, whether resets are available in each, any visible attempt limits.

**Gate:** `docs/sim_findings2.md` written from real output with an explicit
VQ1→VQ2 delta; corpus saved; the map-survives branch decided and recorded.

Only after Phase 0 may you delete VQ1 legacy (see the disposition table in
`plan2.md` §2). If the gate map survives, `WaypointPlanner` is an accelerator,
not dead weight — do not delete it on a guess.

---

## Traps that have already cost this project dearly

- **The left-handed convention trap.** The live sim exports left-handed
  attitude/rate conventions. In VQ1 this caused **two violent runaways** before
  it was found. The fix lives as identity-default sign maps
  (`[estimation].quat_signs`/`gyro_signs`, `[control].rate_signs`).
  **For VQ2, `quat_signs` becomes meaningless if `ODOMETRY` is gone** — and
  `gyro_signs`/`rate_signs` were fitted *relative to that quaternion frame*.
  They must be re-derived against **accelerometer gravity**, which becomes the
  only absolute attitude reference. Do not assume the VQ1 values carry over.
- **Velocity setpoints are broken.** `SET_POSITION_TARGET_LOCAL_NED` velocity
  produces an undamped runaway. Never send them. `send_rates` is the flight
  interface.
- **False start = DSQ.** Moving before `race_start_boot_time_ms` elapses
  disqualifies the run. The VQ1 hold logic is proven — evaluate on *received*
  status only, never extrapolate. Reuse it; do not rewrite it.
- **No horizontal velocity damping**, and significant *vertical* drag at speed.
  Momentum persists until actively countered. Braking distance grows
  quadratically with speed — this is central to Phase 8.
- **Track data only arrives at race start / after a reset.** A client
  connecting mid-session sees 0 gates. This is why VQ1's runner reset the sim
  on its own connection — and why that must be locked out in Competitive mode.
- **Camera frames are transmitted twice.** De-duplicate by `frame_id`. True
  rate is ~30 Hz unique, ~60 Hz decodes.
- **`last_gate_race_time` is nanoseconds**, not ms. Do not compare it to
  `sim_boot_time_ms` without scaling. It gives per-gate splits — the primary
  instrument for Phase 8.
- **Threat-1 collisions are ground scrapes** and spam at command rate. Not
  terminal. Threat-2 is a real impact.

---

## Known blocker in the current code

`src/aigp/pipeline.py:114` calls `estimator.update(snap, [])`, and `on_frame`
(`pipeline.py:94`) discards `perception.process_frame`'s return value.
**Detections never reach the control loop today.** A thread-safe
latest-detections holder is a prerequisite for Phase 4 — small change, but
nothing vision-based works without it.

---

## Working agreements

- **Build/test:** `uv run python -m pytest` — the bare `uv run pytest` hits a
  trampoline error on this machine. Full suite takes ~3.5–4 min (spawns
  `fake_sim` subprocesses); use targeted runs while iterating and one full run
  at the end. Lint with `uv run ruff check src tests tools`.
- **Do not commit unless asked.** The user authors their own commits — offer
  the message text instead.
- **Every phase has a hard gate** in `plan2.md`. Do not advance past a gate
  that has not actually been met; say so plainly if it has not.
- **Keep `docs/sim_findings2.md` current.** It is the ground-truth document
  everything else is built on. When a measurement overturns an earlier
  "fact", write a dated revision note rather than silently editing — VQ1's
  findings doc does this and the history was repeatedly valuable.
- **Run bundles are evidence.** Every run writes `runs/<UTC-timestamp>/` with
  full telemetry, commands, config, and summary. Keep them, especially for
  Competitive attempts — the announced audit policy makes this an asset.
- **Fair play is a design constraint.** Never hardcode a gate map. No reading
  sim memory or files. Resets are Training-only. See `plan2.md` §"Code
  integrity & fair play".

---

## The architecture in one paragraph

`run_pipeline()` wires five swappable subsystems (perception, estimation,
planning, control, mission) in a fixed-rate 90 Hz loop over a `MAVLinkBridge`
(three daemon threads: rx, heartbeat, timesync) and a `VisionBridge` (UDP
5600, chunked JPEG, background thread). For VQ2 we **keep** the bridges,
state store, logging, config system, and `CascadeRateController`; we
**replace** the estimator (→ vision-inertial, gate-anchored), the planner
(→ gate-relative velocity guidance), and the mission (→ `VQ2Mission`). The
core insight driving this: with pose telemetry gone, position/velocity are
observable *only* from the camera, so the estimator must be anchored to gates
rather than to a global frame — and the planner should command **velocity
vectors**, not position waypoints, because position error against a drifting
origin is meaningless. Full reasoning in `plan2.md` §1–2.

---

## First message you should send back

A short plan for the Phase 0 session: the exact probe invocations in order,
what each answers, and what you need the user to do in the sim UI — so the one
live session gathers everything at once.
