# Plan 3 — the VQ2 speed campaign (top-10 = sub-35 s)

Handoff script for the working context. Read `CLAUDE.md` first; this document
assumes it. Ground truth lives in `docs/sim_findings2.md` — **§13.7–§13.12
are the 2026-07-31 campaign day and supersede several older doctrines**.
Everything here follows the house rule: **measure, never infer**.

## 0. The bar, the deadline, and what they imply

Leaderboard (UI, 2026-07-30): **10th ≈ 35 s, 1st ≈ 12 s.** **VQ2 closes
~2026-08-03** (operator, 2026-07-31: "3 days"). Scoring is best single team
time; attempts are UNLIMITED (spec §9.4). **Owner decision (2026-07-31,
§13.11): speed over per-run reliability — a fast unreliable system beats a
slow reliable one; DNFs cost session time only.**

Course knowledge (measured fragment, §13.9; full map still requires a
completion): gate 0 at 10.7 m; legs ~10–25 m; gate heights span **0.65 to
~8.8 m** including a ribbon RAMP up to an elevated section at gate 6
(~7.5 m); operator UI reports **~20 gates** (unconfirmed). Best penetration:
**7 gates (attempt 14)**. At ~20 gates the course is plausibly 300 m+; sub-35
then needs ~8–10+ m/s average — which is why the Phase E perception unlock
(the corner net) was pulled forward and built on day 1 (§13.11–§13.12).

Physics that bounds everything (measured): tilt cap ~20° ⇒ max horizontal
accel ≈ 3.5 m/s² ⇒ **braking distance ≈ v²/7 m**, NO natural velocity
damping — every brake must be commanded early. Camera 30 Hz; detector
latency budget 33 ms (currently ~11–19 ms hybrid).

## 1. Standing rules (all learned the hard way)

1. `uv run python tools/replay_vio.py runs/<ts> --frames runs/frames_...`
   over EVERY bundle — with the 2026-07-31 caveats: the replay's anchor
   timeline is *a plausible* clustering, NOT authoritative on which cluster
   the flight promoted (§13.8 — cross-check against the run.log `trace `
   lines); the per-leg scale regression is trustworthy only on long
   (~≥5 s) straight legs (§13.9); the in-flight `scale_check` accumulator
   is POISONED by mixed inner/outer detection populations — ignore it
   entirely (§13.9).
2. One knob per ladder rung. Keep every bundle (`runs/` is audit evidence).
3. **Never interrupt a healthy run.**
4. Fly Training with `--reset --save-frames runs/frames_attemptN` — a FRESH
   frames dir per run (sharing one dir muddied attempts 7/8). Competitive
   locks out both resets and frame capture.
5. Before believing a failing closed-loop test: run the canary
   (`uv run python -m pytest tests/test_gate_detector.py`) on a quiet
   machine — under load p95 was observed 62–87 ms vs the normal ≤ 26 on
   unchanged code.
6. **Never run net training or heavy offline work while flying** — same
   load mechanism as rule 5, but it degrades the LIVE detector.
7. Hold discipline is sacred: no commands before `race_start_boot_time_ms`
   (+margin) on RECEIVED status — false start = DSQ.
8. Simple beats clever — and the estimator's promotion machinery is
   measured-fragile territory (five distinct failure modes in §13.8–§13.12):
   validate ANY estimator/perception change offline against the failure
   bundles (runs 9/11/13 replays + the closed-loop suite) BEFORE flying it.

## 2. Current state (2026-07-31 end of day, branch `vq2`)

**Uncommitted work** (if the tree is clean, this was committed since):
corner net (`tools/build_corner_dataset.py`, `tools/train_corner_net.py`,
`models/corner_net/`, `runs/corner_ds/`, GateDetector `refine="net"` hybrid
+ eager ONNX init), estimator nearest-beyond-plane promotion + anchor
probation (`vio.py`), `config/real3391.toml` (ceiling 12, net on),
`pyproject.toml`/`uv.lock` (onnxruntime main; torch/onnxscript in `ml`
group), docs §13.7–§13.12. Suggested message:
`feat: corner-net perception (hybrid dispatch) + anchor probation (13.11-13.12)`.

The stack that flew attempt 14 (7 gates): `run_vq2` + `real3391.toml` →
corner-net hybrid perception (net only < 40 px apparent side, classical
gradient above), nearest-beyond-plane promotion, anchor probation 2.0 s
(vision-live time, handover promotions only), height ceiling 12 (dead as a
discriminator — §13.9), approach-from-below, §13.2 crash fix.

Live results ladder (all 3 m/s): 6 gates / 37.5 s at gate 5 (attempt 9,
classical perception, cleanest pace yet) → 7 gates (attempt 14, net
perception, incl. a ~20 s SUCCESSFUL miss recovery on the gate-3 leg and a
clean crossing of the 7.5 m elevated gate 6; visibly twitchy).

Sim behaviour model (§13.7/§13.9, revised twice — treat as current truth):
the mid-flight race-state reset (`active_gate_index`→0, `sim_boot_time_ms`
rebooting) is the sim's own **crash/grounded detector with a ~3 s
debounce** re-racking the race once the drone stops flying; clean-flying
clips (~1–3 kg·m/s) do NOT void an attempt (attempt 14 survived several).
After a reset, summary.json split race times read −1/−0.0 — run.log's
`gate split:` lines carry the real values.

Known weaknesses, ranked by expected cost to lap time:

| # | Weakness | Evidence | When it bites |
|---|---|---|---|
| 1 | **Handover promotion on thin/smeared cluster fields (THE open class, §13.15)** — phantom (g2→3 ×3: runs 13/14/16) and offset/floor-level anchors (g4→5: run 15, suspected floor REFLECTIONS); both variants reproduce in fake_sim (flagship 0/4, e2e main fails). Policy patches saturated (§13.11) — next lever is the cluster field itself (reflection rejection / far-range geometry) or promotion deferral. | §13.10–§13.15 | every handover; the dominant DNF source at 3 m/s |
| 2 | Mid-run recovery — the FREEZE half is FIXED (§13.15 desperate re-anchor, offline-validated; live pending); the ~20 s recovery COST stands; launch-slide gate-0 miss (17, §13.5 landmine) and detector-blind searches (17) remain | attempts 14–17 | any miss |
| 3 | Launch + gate-0 leg fat | best 5.75 s for 10.7 m (≈1.9 m/s) | every run, ~3–4 s |
| 4 | Course unknown past gate 7 | attempt 14 died at gate 7 | completion + everything downstream |
| 5 | Crossing clips at speed | impulse scales with v; sim crash-detector ends tumbling runs | the ladder's upper rungs |

**Twitch diagnosis DONE (2026-07-31, §13.13):** all three hypotheses failed
offline — (a) the epoch-23 net is CLEANER than gradient (static scatter +
replay corrections); (b) dispatch flap exists (systematic ~0.31 m
inter-refiner range offset at the boundary) but at ~1–2 flaps/s it is not a
measured cost — hysteresis NOT applied; (c) anchor movement pre-miss was
lower than attempt 9's. Gyro double-difference: clean-leg motion equal
between runs; roughness localizes at clips/recovery/terminal phases. Real
finding: the g2→3 phantom promotion + probation's vision-live dead spot
(fixless phantom pursuit freezes the clock) — see weakness #2. Re-measure
the cluster field once the 60-epoch net lands before touching promotion.

## 3. Phase A′ — finish the net, kill the twitch, complete the course

1. **Finish training — DONE (§13.14)**: 60 epochs, best val 1.286 px
   (ep 39, vs 1.511 at the flown ep-23 checkpoint; backup at
   `models/corner_net_ep23/`). Battery: pad 95.6 % held; synthetic seed 7
   p50 1.71 %/p95 5.72 % (better than ep-23's 2.36/6.96); run-13 replay's
   §13.11 phantom ELIMINATED (true gate 3 promoted); attempt-14 replay
   phantom gone, 1017 fixes (was 379), + tentative gate-7 anchor
   (110.7, 8.9, −7.0). OUTSTANDING before flight: latency re-measure and
   the flagship `test_planner_full_course` re-adjudication — it failed 2×
   on a ~50 %-loaded machine (wrong-cluster promotion at handover; zero
   code change since the §13.12 green) — BOTH need a quiet machine.
   Dataset rebuild with attempt-14 frames remains optional/marginal.
2. **Diagnose + fix the twitch** (§2 plan; ONE offline-validated change).
3. **Fly to completion at 3 m/s.** Deliverables unchanged: first recorded
   time; the course map (gate count, per-leg vectors/turn angles/heights
   from within-run anchors at crossing + splits — remember cross-run
   absolute positions don't compare, the datum drifts); the per-leg time
   budget. Write both into sim_findings2 — every later decision keys off it.

## 4. Phase B — free seconds (no added risk, before any speed increase)

1. **Launch trim.** 5.75 s for 10.7 m says the start is fat. Knobs:
   `takeoff_height_m`/settle criteria, `start_margin_ms` (200 ms padding vs
   the 4 Hz status quantization), pursue-during-climb. Measure against the
   gate-0 split.
2. **Recovery cost.** One miss = ~20 s (attempt 14). Look at
   `miss_grace_s` (1.2 s), `retry_speed_factor`, search→handback timing —
   the recovery worked, it was just slow. Cheaper: don't miss (crossing
   accuracy, below).
3. **Crossing accuracy.** Attempt-6's right-bar clip came from
   pillar-occlusion extending the blind zone to ~8 m (§13.7); the net may
   already have shrunk this (more small-quad fixes closer in) — measure
   blind-zone length per crossing in the replays before tuning aim knobs
   (`approach_below_m`/`floor_margin_m`/`through_offset_m`).
4. Confirm the finish needs no hold (`finish_hold_s` is post-race only).

## 5. Phase C — the speed ladder

Raise `cruise_speed` and `crossing_speed` together in `real3391.toml`
`[planning]`: **3 → 4 → 5 → 6 (→ 7) m/s**, `[control] max_speed` rising
with them. Given the deadline, one rung per *few attempts* (not per
session): move up after ONE clean-through-current-course run at the rung;
move back down only on a repeated same-mechanism failure.

Per-rung replay checklist: fix-rate through each approach; blind-zone
duration at crossing; clip impulses (any tumble-class hit = tune before the
next rung); miss/grace timing (status is 4 Hz — at 6 m/s the drone covers
1.5 m per tick, scale `miss_grace_s` down with speed); σ growth across
handover gaps; per-leg splits vs the previous rung (prove the rung paid).

Expected failure order: crossing clips (aim margins, larger
`switch_distance_m`) → miss-detection timing → blind-zone/`fix_timeout_s`
interplay (§13.2 geometry re-check per rung) → braking into turns (Phase D).
Watch at ≥5 m/s: net corner quality under real motion blur (the augmentation
was synthetic — sample fast-run frames with a det_probe-style script and
verify; if degraded, retrain with harder blur or real fast crops).

Landmine: the launch-transient slide (§13.5) is speed-independent but its
residual vs the 3 m advancement bound is the first-gate risk — if gate-0
misses appear at any rung, fix launch FIRST.

## 6. Phase D — turn shaping (the last big chunk of seconds)

Only after straight-line speed saturates:

1. **Per-leg speed caps from turn geometry** (angle between current
   `gate_normal` and the next anchor; brake early, v²/7 + margin). Small
   addition to `_pursue`'s speed selection, config-knobbed.
2. **Shrink the approach dogleg** (`approach_offset_m` 4 / `through_offset_m`
   5 cost path length per gate; tighten empirically per rung — they exist to
   prevent corner-cutting into the 3 m advancement bound).
3. **The ramp**: gate 6 is ~5.5 m above gate 5 over ~15 m —
   `vertical_speed_max`/`vertical_gain` (vertical-priority shaping) will
   throttle horizontal speed on that leg at higher rungs; check the climb
   still completes before the plane, budget the leg accordingly.
4. Racing-line pass (entry/exit apexes) only if turns still dominate.

## 7. Phase E — perception at speed (mostly DONE early)

The corner net exists, is integrated (hybrid, ONNX CPU, interfaces
unchanged) and flew attempt 14 — see §13.12. Remaining: finish training
(Phase A′ item 1); re-validate; then it's a data game — every fast bundle
is training corpus, `tools/build_corner_dataset.py` + retrain is cheap.
Raising `command_rate_hz` toward <100 Hz stays last (measure that it helps).

## 8. Landmines index (do not rediscover these)

- Velocity setpoints are broken sim-side — never send them (§3).
- `HIGHRES_IMU` stops after a terminal crash — `link_loss` IS the crash
  detector (§12). One zero-collision IMU-stop exists (run 7, §13.8),
  unexplained.
- Race-state resets are the sim's crash detector (~3 s debounce), NOT a
  clip penalty — clean-flying clips survive (§13.7 revised by §13.9).
- Post-reset, summary.json split times are −1/−0.0; run.log has the truth.
- In-flight `scale_check` POISONED (mixed populations, §13.9); replay
  per-leg regression only on long straight legs; replay anchor timeline is
  not authoritative on promotions (§13.8) — the run.log trace is.
- **Height ceilings cannot discriminate decoys** — real gates span
  0.65–8.8 m (§13.9); the ceiling sits at 12 (effectively off) and the
  "E"-decoy is anchorable again in scan scenarios; anchor probation is the
  main phantom guard now (§13.12).
- Probation counts VISION-LIVE time only and applies to handover/initial
  promotions ONLY — extending it to re-anchors deadlocked recovery
  (measured, §13.12). The retired backstop is powerful and dangerous:
  anything appended to it is un-anchorable within 5 m forever.
- Hybrid dispatch is load-bearing: full-net refinement made big-quad pose
  WORSE (§13.12); the net engages only < `net_max_side_px`.
- Threat-1 spam = ground scrape, not terminal (§6); threat-2 ~1–3 kg·m/s
  survivable in flight; ~6+ with tumble ends the run (§12/§13.7).
- Post-crash estimator output is fiction by design — no post-hit recovery
  investment (owner decision, §12).
- fake_sim diverges from live: gate geometry, LOW/HIGH gates, elevated
  section/ramp, pillar occlusion, course shape, ~20 gates — offline greens
  do NOT cover live acquisition geometry; real flights use
  `config/real3391.toml`, offline suites use `default.toml`.
- Full test suite is machine-load-sensitive; canary first; never train
  while flying (rules 5/6).
- Session-scratchpad diagnostic scripts from 2026-07-31 (cluster-dump at
  handovers; race-status/collision timeline decoder) were NOT checked in —
  recreate as needed: ~60-line scripts importing `replay_vio._load_events`
  / unpacking `<BQqqIq>` from ENCAPSULATED_DATA type 0x01 (see §13.8 for
  what they print).

## 9. Session loop (the shape of every working session)

```
1. canary green?             uv run python -m pytest tests/test_gate_detector.py
2. (idle machine only) finish/continue net training; re-export; re-validate
3. fly N uninterrupted runs: uv run python tools/run_vq2.py --config config/real3391.toml \
                                 --mode training --reset --save-frames runs/frames_attempt<N>
4. after each: read summary.json + run.log trace (splits, anchors, misses,
   stop_reason; remember post-reset split times are bogus in summary)
5. replay the interesting bundles; update sim_findings2 with anything NEW measured
6. change at most one thing; offline-validate estimator/perception changes
   against the failure bundles first (rule 8); note it + evidence in findings
7. best clean time so far goes in the table below
```

| date | config (speeds) | gates | time | notes |
|---|---|---|---|---|
| 2026-07-29 | 3.0/3.0 | 3/? | DNF | attempt 4: pre-§13.3 scan stall |
| 2026-07-30 | 3.0/3.0 | 1/? | DNF | attempt 5: healthy, operator-interrupted |
| 2026-07-31 | 3.0/3.0 | 1/? | DNF | attempt 6: gate 0 clean 6.62 s; gate-1 right-bar clip (pillar-occluded blind zone) → sim race reset (§13.7) → terminal strike |
| 2026-07-31 | 3.0/3.0 | 1/? | DNF ×2 | attempts 7+8: height veto killed every gate-1 cluster at handover → promoted a far gate (§13.8). Fix: ceiling 3.0→4.2 |
| 2026-07-31 | 3.0/3.0 | 6/? | DNF | attempt 9: gates 0–5 clean, 37.5 s at gate 5; 7.5 m gate 6 vetoed by the 4.2 ceiling → blind search (§13.9). Fix: ceiling → 12 |
| 2026-07-31 | 3.0/3.0 | 2/? | DNF ×2 | attempts 10+11: gate 3 promoted instead of near off-axis gate 2 (max-count race, §13.10). Fix: nearest-beyond-plane promotion |
| 2026-07-31 | 3.0/3.0 | 1+3/? | DNF ×2 | attempts 12+13: phantom anchors (§13.11) → owner pivot: speed-first + corner-net ML build |
| 2026-07-31 | 3.0/3.0 | **7**/? | DNF | attempt 14: FIRST net flight (§13.12); ~20 s miss recovery on gate-3 leg WORKED; crossed the 7.5 m gate 6; died at gate 7; visibly TWITCHY (open §2) |
