# AIGP — autonomous drone racing stack

Our entry for the **AI Grand Prix Virtual Qualifier**: a Python stack that flies the
official AIGP simulator's VQ1 course autonomously — no GPS, local NED frame, MAVLink v2
over UDP, forward-facing FPV camera as the exteroceptive input, zero human interaction
during a timed run.

The current strategy (plan v3, built on live measurement of sim build `AIGP_VQ1_3390`):
fly the six measured gate centres as waypoints, closing position/velocity loops on
`LOCAL_POSITION_NED` and attitude on the `ODOMETRY` quaternion, commanding body rates +
thrust through `SET_ATTITUDE_TARGET` (the sim's only working control interface). The
camera is demoted to an optional cross-check for VQ1.

## Status — plan v3 (`docs/plan.md`, 2026-07-27)

🏁 **VQ1 is complete.** One command, zero human input, all 6 gates in **71.8 s**
(cap 480 s), zero collisions — `runs/20260727T130252Z`, `stop_reason =
"race_finished"`.

| Phase | Deliverable | Status |
|---|---|---|
| 0 | Probe answers (hover thrust, gate-advance condition) | ✅ hover 0.266, plane-crossing advance; gate-clip behaviour still unobserved |
| 1 | `fake_sim` v2 — measured-3390 mirror | ✅ done (mirrors the *pre-2026-07-27* build; re-mirror pending) |
| 2 | `PoseTelemetryEstimator` — live pose/velocity/attitude | ✅ done |
| 3 | `CascadeRateController` — pos/vel → tilt+thrust → rates | ✅ real-sim gate met (hold error 0.124 m, drift 0.157 m) |
| 4 | `WaypointPlanner` — gate sequencing + retry-on-miss | ✅ done |
| 5 | `VQ1Mission` + `tools/run_vq1.py` — **the VQ1 deliverable** | ✅ **real-sim gate met** |
| 6 | Repeatability (≥ 5 consecutive clean runs) | ⬜ next |

**Live runs use `config/real.toml`**, which carries the measured hover constant
and the attitude/rate convention maps for the current sim build (it exports
left-handed attitude); `config/default.toml` and `fake_sim` still mirror the
older build, so the offline suite stays self-consistent.

Key documents: `docs/plan.md` (the plan and phase gates), `docs/sim_findings.md`
(measured sim ground truth — the facts everything is built on), `CLAUDE.md`
(architecture reference).

## Quickstart

```
# Install dependencies (Python >= 3.14, uv)
uv sync --all-groups

# Run all tests (bare `uv run pytest` hits a trampoline error on this machine —
# always go through `python -m`)
uv run python -m pytest

# Lint
uv run ruff check src tests tools

# Start the offline simulator (terminal 1) — a faithful mirror of the measured
# AIGP_VQ1_3390: pose telemetry, real 6-gate map, rate dynamics, race protocol
uv run python tools/fake_sim.py

# Fly the Phase 3 check manoeuvre against it (terminal 2):
# wait for start, take off, translate 10 m, hold 10 s, print stats, reset
uv run python tools/flight_check.py

# THE VQ1 RUN — one command, zero input after launch. Against the REAL sim be
# in the VQ session and use config/real.toml; the run resets the sim itself so
# the gate map is transmitted on its own connection, holds through the
# countdown (false-start safe), takes off, flies all 6 gates with
# retry-on-miss, and stops on finish. Exit 0 on stop_reason "race_finished".
uv run python tools/run_vq1.py --config config/real.toml

# ...or against the offline fake_sim (terminal 2, with fake_sim in terminal 1):
uv run python tools/run_vq1.py
```

Every run writes `runs/<UTC-timestamp>/` with structured logs, full inbound telemetry
(`telemetry.jsonl`), every outbound command (`commands.jsonl`), the config used, and a
`summary.json`.

## Repository layout

```
src/aigp/           the stack: pipeline + subsystem protocols with swappable impls
  comms/            MAVLinkBridge (telemetry/commands), VisionBridge (FPV frames)
  estimation/       PoseTelemetryEstimator (live pose sources + staleness flags)
  control/          CascadeRateController (position/velocity → tilt+thrust → rates)
  planning/         WaypointPlanner (gate-map route, index-authoritative, retries)
  mission/          VQ1Mission (run lifecycle phase machine) + no-op RaceMission
  vq1.py            one-command VQ1 wiring (estimator+controller+planner+mission)
  perception/       protocol + no-op (camera optional for VQ1)
tools/
  fake_sim.py       offline stand-in for the real sim (measured-3390 mirror)
  probe.py          sim ground-truth probe (feeds docs/sim_findings.md)
  flight_check.py   first real-sim closed-loop flight check (Phase 3 gate)
  run_vq1.py        THE VQ1 entry point (CLI over aigp.vq1.run_vq1)
tests/              unit + closed-loop tests (fake_sim spawned as a subprocess)
config/default.toml all runtime knobs (link, control gains, route geometry, ...)
docs/               plan v3, sim findings, official technical spec
```

---

# Official AI-GP development kit notes (upstream)

Conceived by Anduril founder Palmer Luckey and partnered with the Drone Champions
League (DCL), Neros Technologies, and JobsOhio, AI-GP is a premier autonomous drone
racing competition. Teams of up to 8 design, build, and deploy autonomy software
piloting high-speed racing drones through professional-grade courses with zero human
intervention. Details: www.theaigrandprix.com.

- **The stakes:** a share of a $500,000 prize pool and career opportunities at Anduril.
- **The hardware:** competitive parity — identical racing drones by Neros Technologies
  with DCL's AI vector module.
- **The mission:** onboard vision sensing only — no GPS or absolute coordinate data.

**Simulator (`AIGP_X.zip`):** extract, run `FlightSim.exe` (Windows), log in with your
simulator account credentials to access the virtual qualifier.

**Code template (`PyAIPilotExample`):** the official starter template (Python 3.14.2)
for interfacing with the simulator — kept for reference; this repo replaces it.

**System requirements:** 64-bit Windows 10/11, Intel i7 4770k+, 8 GB RAM,
GTX 970+, broadband, 12 GB storage. (Tested upstream on Windows 11 + RTX 3070.)

**Timeline:**
- Virtual Qualifier Round 1: simple, high-contrast, desaturated gate environment.
- Virtual Qualifier Round 2: high-fidelity, visually complex 3D-scanned environments.
- Physical Qualifier (September 2026): live indoor testing, Southern California.
- The Finals (November 2026): live event in Ohio.

Technical specification & updates: https://www.theaigrandprix.com/previousupdates/
