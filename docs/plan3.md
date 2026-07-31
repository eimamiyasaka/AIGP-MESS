# Plan 3 — the VQ2 speed campaign (top-10 = sub-35 s)

Handoff script for the working context. Read `CLAUDE.md` first; this document
assumes it. Everything here follows the house rule: **measure, never infer** —
every number below either came off the sim or is labelled as an estimate.

## 0. The bar, and what it implies

Leaderboard (read from the UI, 2026-07-30): **10th ≈ 35 s, 1st ≈ 12 s.**
Scoring is team-centric best single time; attempts are **unlimited** (spec
§9.4, `docs/sim_findings2.md` §13.4). Consequences:

- A DNF costs nothing but session time. Once the stack can finish at all, the
  optimal strategy is an aggressive speed ladder with many attempts, keeping
  the one clean run — NOT maximizing per-run reliability.
- The exception: mid-run searches and miss-recoveries cost 10–20 s each, which
  ruins that run's time anyway. So robustness *while moving* is lap time;
  robustness as "survive anything by stopping" is worthless for the board.
- Nobody has ever completed the live course (best: 3 gates, 2026-07-29; the
  2026-07-30 run was healthy but operator-interrupted at 1 gate). **The first
  completed run at ANY speed is the first milestone** — it puts a time on the
  board and maps the course.

Speed math (estimates until the course is mapped): live data gives gate 0 at
10.7 m and gate 1 at ~46 m cumulative; if the course is ~8 gates over
150–250 m, then 35 s requires a ~5–7 m/s average including takeoff and turns,
vs today's 3.0 m/s conservative rung. Physics that bounds everything
(measured): tilt cap ~20° ⇒ max horizontal accel ≈ 3.5 m/s² ⇒ **braking
distance ≈ v²/7 m** and there is NO natural velocity damping — every brake
must be commanded, early. Camera is 30 Hz with detector latency 9–18 ms ⇒ at
8 m/s the drone moves ~0.27 m per frame.

## 1. Standing rules (all learned the hard way)

1. `uv run python tools/replay_vio.py runs/<ts> --frames runs/frames_...`
   over EVERY new bundle before touching any knob. It prints the anchor
   timeline and the per-leg long-baseline scale regression — the trustworthy
   scale instrument (the in-flight `scale_check` is timing-fragile and
   INVALID below ~3 m/s, §13.1).
2. One knob per ladder rung. Keep every bundle (`runs/` is audit evidence).
3. **Never interrupt a healthy run** (the 2026-07-30 run was killed while
   tracking gate 1 perfectly — a wasted attempt).
4. Fly Training with `--reset --save-frames runs/frames_attemptN`. Remember
   Competitive locks out BOTH resets and frame capture.
5. Before believing a failing closed-loop test: run the detector-latency
   canary (`uv run python -m pytest tests/test_gate_detector.py`) on a quiet
   machine. The machine measurably degrades under sustained load (p95 was
   observed at 62–87 ms vs the normal ≤ 26 on unchanged code); when the
   canary fails, closed-loop verdicts mean nothing.
6. Hold discipline is sacred: no commands before `race_start_boot_time_ms`
   (+margin) on RECEIVED status — a false start is a DSQ.
7. Simple beats clever. Config knobs and small planner tweaks first; new
   architecture only when a measured wall demands it.

## 2. Current state (2026-07-30, branch `vq2`)

Working and live-validated: full vision-only stack via
`tools/run_vq2.py --config config/real3391.toml` (see CLAUDE.md architecture);
gate sizes confirmed (1.5 m / 5.35 m, §13.1); the estimator's anchor policy
(45 m cap + height veto etc., §13.3) — live attempt 5 promoted gate 1 at
35 m and tracked it; the planner's fix_timeout crash fix (§13.2).

Known weaknesses, ranked by expected cost to lap time:

| # | Weakness | Evidence | When it bites |
|---|---|---|---|
| 1 | Takeoff + gate-0 leg is slow | 6.46 s to cross a 10.7 m first leg | every run, ~3-4 s |
| 2 | Crossing accuracy | attempt-5 clipped gate 0 at 2.59 kg·m/s | scales with speed; clips → tumbles at ~2x current speed |
| 3 | Launch transient | pad slide up to ~8-10 m true lateral, estimator sees ~1-2 m (§13.5) | if gate-0 misses appear; worse at higher first-leg speeds |
| 4 | Turn handling | never measured live past gate 3 | the ladder's later rungs |
| 5 | Detector at speed | classical corner refinement vs motion blur | ≥ ~6-8 m/s |

Parked: the ribbon/transit layer (branch `blue-ribbon`, verdict §13.5). The
race-index 2→0 mid-flight anomaly is OPEN (§13.2) — if a run dies weirdly,
check for it in telemetry before blaming the stack.

## 3. Phase A — first completion + course map (do this before ANY tuning)

Fly repeated uninterrupted Training runs at the current 3 m/s config until one
completes. Between runs, only replay + read; change nothing unless a
systematic failure repeats twice. Deliverables:

- The first recorded race time (any number beats no number).
- The course map: gate count, per-leg lengths and turn angles, from the
  replay's anchor timeline + splits. Write it into `docs/sim_findings2.md`
  (course-shape section) — every Phase C/D decision keys off it.
- The time budget: per-leg seconds from `gate_splits` in summary.json vs leg
  lengths. Rank where the seconds actually are (expect: takeoff, then turns,
  then cruise).

If the hard-left turn after gate 3 still stalls (it should NOT, with the 45 m
cap — the attempt-4 replay proves acquisition works there): re-read §13.3/13.5
before reaching for the ribbon branch.

## 4. Phase B — free seconds (no added risk, before any speed increase)

From the measured budget, in expected order of value:

1. **Launch trim.** 6.46 s for 10.7 m says the start is fat. Look at (all in
   `[planning]`/`[mission]`): `takeoff_height_m`/`takeoff_tol_m`/settle
   criteria (the takeoff fights the datum random walk — get up and get out),
   `start_margin_ms` (200 ms of pure padding — how low is safe against the
   4 Hz status quantization?), and whether pursue can begin during the climb.
   Measure each change against the gate-0 split.
2. **Crossing accuracy.** The attempt-5 clip (2.59 kg·m/s) says the gate-0
   crossing runs low/off-centre. Check the crossing altitude in replay vs the
   gate centre; tune `approach_below_m`/`floor_margin_m`/`through_offset_m`
   aim height for the LOW gate 0 (~0.65 m centre). Clip impulse scales with
   speed — this must be clean BEFORE the ladder (the survivable band is
   2.3–3.5 kg·m/s; ~6 kg·m/s tumbles, §12).
3. Confirm the finish needs no hold (`finish_hold_s` only affects post-race).

## 5. Phase C — the speed ladder

Raise `cruise_speed` and `crossing_speed` together in
`config/real3391.toml` `[planning]`: **3 → 4 → 5 → 6 (→ 7) m/s.** One rung
per session; several attempts per rung; keep the best clean time. The
controller's `max_speed` in `[control]` must rise with them (it caps the
velocity reference).

Per-rung replay checklist: fix-rate through each approach; blind-zone duration
at crossing; clip impulses (any threat-2 = tune before next rung); miss/grace
timing; σ growth across handover gaps; per-leg splits vs the previous rung
(prove the rung actually paid).

Expected failure order, each with its SIMPLE fix:

1. **Crossing clips** → revisit Phase B aim margins; consider slightly larger
   `switch_distance_m` so the line-up finishes earlier.
2. **Miss detection timing** → race status is 4 Hz: at 6 m/s the drone covers
   1.5 m per status tick, so `miss_grace_s` (1.2) starts mis-firing/lagging —
   scale it with speed.
3. **Blind-zone overrun** → the through-gate blind window shrinks in TIME at
   speed (good) but `fix_timeout_s`/`coast_timeout_s` interplay changes;
   check the §13.2 geometry still holds at each rung.
4. **Braking/overshoot into turns** → Phase D.

Landmine: the launch-transient slide (§13.5) is speed-independent in origin
but its residual lateral error vs the sim's 3 m advancement bound is the
first-gate risk. If gate-0 misses appear at any rung: fix launch FIRST (the
live 10.7 m gate 0 keeps accumulation small, which is why it has mostly
worked — do not let a faster first leg reopen it).

## 6. Phase D — turn shaping (the last big chunk of seconds)

Only after straight-line speed saturates. Simple first:

1. **Per-leg speed caps from turn geometry.** The planner knows the current
   `gate_normal` and (after handover) the next anchor — the angle between
   them is the turn. Cap leg speed so the turn is flyable: brake EARLY
   (braking ≈ v²/7 m; start decel that far + margin before the plane).
   Implement as a small addition to `_pursue`'s speed selection, config-knobbed.
2. **Shrink the approach dogleg at speed.** `approach_offset_m` 4 +
   `through_offset_m` 5 costs path length per gate; measure whether smaller
   offsets still line up crossings at each rung (they exist to prevent
   corner-cutting into the 3 m bound — tighten empirically, not by faith).
3. Only if turns still dominate the budget: a proper racing-line pass
   (entry/exit apexes). Do not start here.

## 7. Phase E — only if the budget says sub-35 needs more

- **Detector under motion blur** is the ~6-8 m/s wall: the classical corner
  refinement degrades as the red mask smears. The analyzed unlock is a small
  learned corner-heatmap net (~1-2 M params, CPU-sized), auto-labelled by the
  classical detector's easy frames + fake_sim renders with domain
  randomization, keeping PnP and the estimator interface unchanged. Budget:
  inference well under the 33 ms frame period.
- Raising `command_rate_hz` toward the strict <100 Hz cap: last, and measure
  that it helps (the sim may not care).

## 8. Landmines index (do not rediscover these)

- Velocity setpoints are broken sim-side — never send them (§3).
- `HIGHRES_IMU` stops after a terminal crash — `link_loss` IS the crash
  detector; don't "fix" it (§12).
- In-flight `scale_check` invalid < 3 m/s; trust replay_vio (§13.1).
- Race-index 2→0 mid-flight anomaly, unexplained (§13.2 / §8 item 6).
- Threat-1 collision spam = ground scrape, not terminal (§6); threat-2
  2.3–3.5 kg·m/s survivable, ~6 tumbles (§12).
- The "E" signage decoy: height discriminates, confidence does not (§13.3).
- Post-crash estimator output is fiction by design — no post-hit recovery
  investment (owner decision, §12).
- fake_sim and the live sim diverge on gate geometry and course shape — real
  flights use `config/real3391.toml`, offline suites use `default.toml`, keep
  the rest in sync (§12).
- The full test suite is machine-load-sensitive; canary first (CLAUDE.md).

## 9. Session loop (the shape of every working session)

```
1. canary green?             uv run python -m pytest tests/test_gate_detector.py
2. fly N uninterrupted runs: uv run python tools/run_vq2.py --config config/real3391.toml \
                                 --mode training --reset --save-frames runs/frames_<label>
3. after each: read summary.json (splits, misses, collisions, stop_reason)
4. replay the interesting bundles; update sim_findings2 with anything NEW measured
5. change at most one thing; note it + the evidence in the findings doc
6. best clean time so far goes in the table below
```

| date | config (speeds) | gates | time | notes |
|---|---|---|---|---|
| 2026-07-29 | 3.0/3.0 | 3/? | DNF | attempt 4: pre-§13.3 scan stall |
| 2026-07-30 | 3.0/3.0 | 1/? | DNF | attempt 5: healthy, operator-interrupted |
| 2026-07-31 | 3.0/3.0 | 1/? | DNF | attempt 6: gate 0 clean 6.62 s; gate-1 right-bar clip (pillar-occluded blind zone) → sim race-state reset (§13.7) → terminal strike |
| 2026-07-31 | 3.0/3.0 | 1/? | DNF | attempts 7+8: gate 0 clean 8.00/6.12 s; height veto killed every gate-1 cluster at handover → promoted a far gate (§13.8). Fix: `vio_anchor_height_max_m` 3.0→4.2 (real3391 only) |
| 2026-07-31 | 3.0/3.0 | 6/? | DNF | attempt 9: gates 0–5 clean, 37.5 s at gate 5; course RAMPS to a ~7.5 m gate 6 — vetoed by the 4.2 ceiling → blind search DNF (§13.9). Fix: ceiling → 12.0 |
| 2026-07-31 | 3.0/3.0 | 2/? | DNF ×2 | attempts 10+11: both promoted gate 3 instead of the near off-axis gate 2 at the g1→2 handover (max-count race, §13.10). Fix: nearest-beyond-plane promotion (vio.py code change), validated offline on all three failure bundles |
| 2026-07-31 | 3.0/3.0 | 1+3/? | DNF ×2 | attempts 12+13: phantom short anchor (self-confirming range bias) + phantom g3 cluster (§13.11). Policy patching saturated → owner pivot: speed-first, corner-net ML build started (Phase E pulled forward) |
