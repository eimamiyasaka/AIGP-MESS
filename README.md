# AIGP — AI Grand Prix Drone Stack

Autonomous control software for the AI Grand Prix Virtual Qualifier.

See `docs/plan.md` for the overarching plan and `docs/260318_Technical_Spec_0001.pdf`
for the technical specification.

## Quickstart

```bash
# 1. Install dependencies (uses Python 3.14, fetched automatically)
uv sync

# 2. Run the test suite
uv run pytest

# 3. Run the no-op pipeline against the fake simulator (two terminals)
uv run python tools/fake_sim.py            # terminal A
uv run python examples/run_pipeline.py     # terminal B
```

Run artifacts (logs, telemetry, commands, summary) land in `runs/<timestamp>/`.

## Layout

```
src/aigp/         core package
  comms/          MAVLink link + telemetry snapshot
  perception/     gate detection (stub)
  estimation/     state estimator (stub)
  planning/       trajectory / racing line (stub)
  control/        controller (stub)
  mission/        run orchestration (stub)
  config.py       TOML config loader
  logging_setup.py per-run logging + jsonl writers
  pipeline.py     end-to-end no-op pipeline

tools/fake_sim.py standalone MAVLink UDP stub for offline development
examples/         small runnable scripts
tests/            pytest suite
config/           default configuration
```

## Subsystem ownership

Each subsystem under `src/aigp/` exposes a tiny `base.py` with a `Protocol`
plus a no-op default. To add a real implementation, subclass it and swap your
class into `src/aigp/pipeline.py`. The pipeline already runs end-to-end against
the fake sim, so you get a feedback loop on your first commit.
