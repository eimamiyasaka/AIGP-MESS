# Plan 3 — the VQ2 speed campaign (top-10 = sub-23 s and falling)

Handoff script for the working context. Read `CLAUDE.md` first; this document
assumes it. Ground truth lives in `docs/sim_findings2.md` — **§13.7–§13.16
are the 2026-07-31 campaign day (+ the attempt 18–22 forensics) and
supersede several older doctrines**. Everything here follows the house rule:
**measure, never infer**.

## 0. The bar, the deadline, and what they imply

Leaderboard (UI, 2026-07-30): **10th ≈ 35 s, 1st ≈ 12 s.** Re-read
2026-08-01 (owner): **10th ≈ 23 s** — the bar is moving down fast; assume it
keeps falling until close. **VQ2 closes ~2026-08-03** (operator, 2026-07-31:
"3 days"). Scoring is best single team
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

## 2. Current state (2026-08-01 overnight, branch `vq2`)

The §13.16 change-set is committed (`681c53e`) and **live-validated by the
2026-08-01 ten-run session (attempts 24–33, §13.17)**: the g2→3 decoy wall
is down (6/10 runs crossed gate idx-3), race_reset fired 4× correctly,
the blind-search exit fired 2× and saved ~12 s each. New best penetration
**8 gates (idx 0–7) / 50.45 s (attempt 32)**. The new wall is the
idx-6→7 wrong-gate promotion + no-displacement deadlock (§13.17, weakness
#1 below).

**Uncommitted work** (if the tree is clean, this was committed since), two
stacked change-sets, both offline-validated:
1. The **§13.17 wall-breaker set** — anchor displacement
   (`vio_displace_*`), wrong-gate blacklist (`vio_wrong_gate_*`),
   fluke-crossing backstop fix, detection_age quality gate
   (`vio_det_seen_*`), planner retry refund (`wrong_gate_jump_m`) —
   **validated LIVE by attempts 34–40** (run 36: real gate 7 crossed,
   8 gates / 48.45 s best, zero wrong-gate tours). Also flipped the
   flagship `test_planner_full_course` red→green.
2. The **§13.18 set** — course memory v1
   (`tools/build_course_hints.py` + `config/course_hints.toml`; estimator
   promotion prior `vio_hint_tol_m` with count-floor exemption, planner
   `via_cross_m` mid-leg avoidance incl. the parked-jet dodge), fail-fast
   `recover_budget_s` 6, and the Phase C 3→4 m/s rung in real3391.toml.
   Hint replays: 31 promotes the real g7 DIRECTLY, 13's decoy promotion
   gone, 36 all-real handovers; 4 m/s clean path green offline (injected
   miss recovery fails at 4.0 — accepted, owner no-recovery directive).
3. The **§13.19 rung response** — hints rebuilt over all 27 bundles
   (g8/g9 re-seeded), jet via 2.5→4.0, and the 4 m/s crossing-clip fix
   `approach_offset_m` 6 / `switch_distance_m` 6.5 in real3391.toml
   (plan3 §5's own lever; clean path re-validated in the 4 m/s smoke).
4. The **§13.20 hint repair** (attempts 51–60 exposed the §13.18 hint
   exemption blessing stale junk fragments): hint matches must be FRESH
   (≤1 s), nearest-to-PREDICTION wins among matches, `vio_hint_tol_m` 4.0,
   plus per-leg lineup geometry (`switch_leg_frac` 0.45 / `switch_min_m`
   3.5 — short legs shrink the switch, long legs keep 6.5).
Suggested message:
`feat: wall-breaker (13.17) + course memory v1 (13.18-19) + fresh-hint repair / per-leg lineup (13.20)`.
5. The **§13.23 crossing-doctrine set** (2026-08-01 evening, Claude-flown
   loop, attempts 67–75): planner alignment-gated blind commit + sliding
   centreline carrot + alignment speed + brake-free entries
   (`align_*`, `short_leg_m`, gate-0 slow crossing), estimator hint
   sanity cap + continuous hint repair + anchor centre floor clamp
   (`vio_hint_sane_m`, `vio_hint_repair_margin_m`,
   `vio_anchor_min_centre_m`), per-leg speed caps from course memory
   (`speed` in course_hints.toml, g4=3.0 hand-seeded), run_vq2 reset
   verifier, bringup-exempt race-time cap. 124 units green; replays
   57/64/65 checked. Suggested message:
   `feat: alignment-gated crossings + hint sanity/repair + per-leg speed caps (13.23)`.

**Owner rulings (2026-08-01): course memory from OUR OWN attempts is
ALLOWED** (prior, never blind waypoints) — now implemented as
`config/course_hints.toml` (rebuild with `tools/build_course_hints.py`
after each session; hand-seeded g8/g9 entries need review once crossed) —
and **recovery is worthless** (a completion outside the top 10 has no
value): fail fast, refly, spend everything on clean-run speed.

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
| 1 | **Wrong-gate promotion + no-displacement deadlock (§13.17, the current wall)**: at the idx-6→7 handover the true next gate has ZERO sightings (invisible until the drone turns onto the leg) and the only ready cluster is a real-but-later gate on a similar bearing; once promoted, the wrong-but-real gate supplies accepted fixes forever — nothing can displace a healthy anchor even when the real gate later builds a bigger, nearer cluster. Both deep runs (31/32) died here; 32's splits 7/8 were flukes. Endgame wrong-gate misses then decay retry speed to 0.8 m/s (105 s tour). Candidate fixes calibrated in §13.17: nearer-cluster displacement, wrong-gate miss classification, ribbon bearing, course memory (owner ruling). The §13.16 double gate itself is live-validated — g2→3 decoy promotion is gone. | §13.17 | idx-6→7 now; every blind turn eventually |
| 2 | Mid-run recovery — searches are DETECTOR-BLIND 0/5 live (§13.16): the blind-search exit now caps the loss at 8 s + the `race_reset` stop kills the post-crash flail, but nothing yet makes a search SUCCEED (oblique/distant detector blindness); the run-20/22 clip mechanism (anchor offset + final-approach fix drought from ~8 m) needs the Phase B item-3 measurement; launch-slide gate-0 risk (§13.5) bit again in 21 | attempts 14–22 | any miss |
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
- Probation counts VISION-LIVE time only PLUS a 3.5 s absolute cap
  (§13.16 — the vision-live clock freezes during a detector-blind phantom
  pursuit; 4.0 measurably lost the race with the 8 s cluster expiry), and
  applies to handover/initial promotions ONLY — extending it to re-anchors
  deadlocked recovery (measured, §13.12). The retired backstop is powerful
  and dangerous: anything appended to it is un-anchorable within 5 m
  forever — if a live trace ever shows a REAL gate retired by the absolute
  cap, switch that path to drop-without-retire (one line, §13.16).
- Promotion is nearest-beyond-plane WITH a 0.2 count-credibility floor
  (§13.16) — pure nearest deterministically promoted a 7-sighting decoy
  over the 97-sighting real gate 3. The floor cannot go higher: run 11's
  real gate 2 survives at ratio 0.23, run 13's decoy at 0.24.
- A mid-run race reset (index rewind or sim-clock reboot) is now the
  terminal stop `race_reset` — the sim declared the crash; don't "fix" the
  stop (§13.16, attempt 21's 20 s post-reset flail). Post-reset splits are
  guarded: a `-1` `last_gate_race_time` never overwrites a recorded split.
- A search whose detector saw NOTHING since entry stops at
  `blind_search_budget_s` (8 s) — 0/5 blind searches ever recovered
  (§13.16). One raw detection during the search restores the full 20 s
  budget, and the 60–130 m garbage detections (§13.16) count as
  detections — if they measurably disarm the exit, gate `_det_seen_t_us`
  on conf/range as a separate, findings-documented change.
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
| 2026-07-31 | 3.0/3.0 | 5,3,0/? | DNF ×3 | attempts 15–17 (§13.15): g4→5 offset anchor deadlock (15, → desperate tier); g2→3 phantom again (16); launch-slide gate-0 miss (17) |
| 2026-07-31 | 3.0/3.0 | 3,3/? | DNF ×2 | attempts 18+19 (§13.16): g2→3 promoted the 7-count decoy over the 50–97-count REAL gate 3 — deterministic; blind pursuit, blind 20 s search. Fix: count floor + absolute probation cap |
| 2026-07-31 | 3.0/3.0 | 1,1,2/? | DNF ×3 | attempts 20–22 (§13.16): anchor-offset clips (short g1 fragment / 1.4 m-low g2) → miss → 0/3 blind searches; 21 add launch-leg clip (§13.5) + 20 s post-reset flail. Fix: race_reset stop + 8 s blind-search exit |
| 2026-08-01 | 3.0/3.0 | 5,4,4,5,2,1,1,**7**,**8**,4/? | DNF ×10 | attempts 24–33 (§13.17): §13.16 all validated live; NEW BEST 8 gates / 50.45 s (32). Wall: idx-6→7 wrong-gate promotion (31/32); g3→4 aircraft-corridor clips at sub-metre altitude (25/26/33); floor-level idx-5 gate grounded 24; launch clips in 24/29 (§13.5, ~2/10 tax) |
| 2026-08-01 | 3.0/3.0 | 5,0,**8**,4,3,2,5/? | DNF ×7 | attempts 34–40 (§13.18): §13.17 wall-breaker validated live — 36 crossed the REAL gate 7 and died 0.9 m off gate 8's centre at **48.45 s** (best time); zero wrong-gate tours (misses=0 everywhere). Killers: the PARKED JET on the g3→4 leg (7 runs/2 sessions), blind-zone frame clips (35 g0 / 39 g1 / 36 g8), dead searches. Fix: course memory v1 (legs+vias) + fail-fast 6 s + the 4 m/s rung |
| 2026-08-01 | **4.0/4.0** | 0,3,2,1,1,4,2,4,4,1/? | DNF ×10 | attempts 41–50 (§13.19): pace transformed (gate-3 11.7–14.1 s vs 15.5+; 42 did 3 gates in 11.74 s) but gate-frame clips on the short legs = the rung's failure mode (turn radius 4.6 m = old switch 4.5). Fix: approach/switch 6/6.5; jet via 2.5→4.0 (48/49 still grazed); 6 s fail-fast worked |
| 2026-08-01 | 4.0/4.0 | 0,2,3,1,3,2,2,2,2,2/? | DNF ×10 | attempts 51–60 (§13.20): clean g2 misses — MY §13.18 hint exemption promoted a stale junk fragment over the fresh real gate 2 (run 57 field: n=3/age 7.3 s beat n=19/age 0.0 on drone-nearness); 6.5 switch on the 8.2 m leg compounded. Fix: fresh-hint rule + nearest-to-prediction + tol 4.0 + per-leg switch geometry |
| 2026-08-01 | 4.0/4.0 | 1,4,0,2,4/? | DNF ×5 | attempts 61–65 (§13.21): §13.20 validated (g2 wall gone; 62/65 through idx-4 in 16.1/18.0 s) but 17 crossings → 12 clean / 2 fatal frame strikes / 2 clips / 3 misses ≈ 70 % per-gate. g4 leg: multi-portal clutter, 6 m anchor disagreement, via 4.0 neither cleared the jet (62) nor allowed lineup (both misses crossed ~2.4 m off-centre) |
| 2026-08-01 | 3.0/3.0 | 3/? | DNF | attempt 66 (§13.22, first Claude-flown recon): g0–g2 clean, then the systemic corner-cut (~2.7 m off-axis at 3 m/s) clipped a parked aircraft BEFORE the g3 plane. The off-axis approach is speed-independent; off-axis paths hit furniture, not just miss |

## R. Research intel (2026-08-01 sweep: elodin repo + racing literature) — the crossing doctrine

Full reports in session transcript; corroborations logged in findings §13.22.
Elodin repo = practice sim only (no perception/VIO/planning worth porting);
its value: intrinsics/camera/vision-header triple-confirmed, and its pass
check scores only |dy|,|dz| ≤ 0.75 m (inner aperture) — treat fake_sim's
~3 m bound as measured-wrong until live counter-evidence. Literature
(MAVLab AIRR winner = closest analogue: monocular + up-tilt + coarse map at
9.2 m/s; AlphaPilot; Swift; VML): **field consensus is "aim early, commit
blind" — lock the crossing line while the gate is still visible, fly it
open-loop, never feed back on dead-reckoned jitter in the last metres.**

Ranked implementation shortlist (effort → payoff):
1. **Alignment-gated commit + centreline capture + blind-line lock** (4–6 h):
   approach aim ON the gate axis with a lateral blend that spends most
   authority killing cross-track error; the through-switch fires on
   ALIGNMENT (cross-track error + cross-track velocity bounds), not
   distance alone; at the last fresh fix the crossing line freezes in the
   anchor frame and is flown feed-forward. Attacks the ±2 m scatter (=
   every miss and frame strike of 61–66).
2. **Never-brake blind commit / accelerate-through** (1–2 h): inside the
   switch allow acceleration up to crossing speed, never deceleration;
   braking lengthens blind time AND pitches the up-tilted camera off the
   gate (acceleration pitches it on).
3. **Alignment-keyed speed schedule + curvature-capped crossing speed**
   (3–5 h): v_max on aligned straights, v_align during acquisition,
   v_cross = √(a_lat·R) from course-memory turn angles (a_lat ≈ 3.5 m/s²
   at our tilt cap). This is the 4 → 7–8 m/s path once crossings hold.
4. **Image-space gate-prior association** (4–8 h): project the predicted
   gate into the image; accept detections only within position/apparent-
   size tolerance (~25 %); min-reprojection-error over mapped candidates.
   Kills the g4-leg portal confusion and run-64-style junk promotions at
   ranges where 3D gating is noise-blind.
5. **Latency audit + forward-predict the estimate at the controller input**
   (2–3 h): at 8 m/s, 50 ms uncompensated = 0.4 m systematic crossing bias.
6. Deferred: blind-entry velocity polish (VML regression), point-mass
   bang-bang velocity sampler over course memory, partial-corner bearing
   updates in the blind zone (extends vision 1–2 m deeper).
| 2026-08-01 | 4.0 + caps | 3,4,4,1,3/? | DNF ×5 (+4 burned bringups) | attempts 67–75 (§13.23, Claude-flown implement-fly-diagnose loop): alignment-gated commit + sliding carrot + brake-free entries + reset verifier + hint sanity/repair + anchor z-clamp + per-leg speed caps. Zero fatal crashes / zero race_resets in the last 5 — the strike epidemic is down. Remaining single disease: anchor position quality at handover (2–4 m biases, occasionally none) |
