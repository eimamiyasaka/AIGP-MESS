"""VQ1 entry point — one command, zero input after launch (plan v3, Phase 5).

Be in the VQ session, launch this, and do nothing else. The run resets the sim
once it has connected — the sim transmits the gate map only at race start /
after a reset, so resetting on our own connection is what makes a single
command sufficient (``--no-reset`` to join an already-counting-down race
instead). Everything after that is automatic: bring-up waits for telemetry,
race status and the 6-gate map; nothing is commanded until the start countdown
has elapsed plus a safety margin (a false start is a DSQ); the drone takes off,
flies every gate confirmed by ``active_gate_index``, retries misses, and stops
when ``race_status.is_finished`` — writing ``runs/<timestamp>/summary.json``
with the stop reason and per-gate timestamps.

Usage:
    uv run python tools/run_vq1.py --config config/real.toml
    uv run python tools/run_vq1.py --config config/real.toml --no-reset
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from aigp.vq1 import run_vq1  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="Fly the VQ1 course, one command")
    parser.add_argument("--config", type=Path, default=Path("config/default.toml"))
    parser.add_argument("--no-reset", action="store_true",
                        help="join the current race instead of resetting first "
                             "(only works if the gate map is still to be sent)")
    args = parser.parse_args()

    run_dir = run_vq1(args.config, reset_first=not args.no_reset)

    summary = json.loads((run_dir / "summary.json").read_text())
    stop_reason = summary.get("stop_reason")
    print("\n=== VQ1 run summary ===")
    print(f"  run dir:      {run_dir}")
    print(f"  stop reason:  {stop_reason}")
    print(f"  finished:     {summary.get('finished')}")
    print(f"  gates passed: {summary.get('gates_passed')}"
          f"/{summary.get('gates_total')}")
    for p in summary.get("gate_passes", []):
        print(f"    gate index -> {p['index']}  race_time_ms={p['race_time_ms']}  "
              f"last_gate_race_time={p['last_gate_race_time']}")
    detail = (summary.get("mission") or {}).get("stop_detail")
    if detail:
        print(f"  detail:       {detail}")
    return 0 if stop_reason == "race_finished" else 1


if __name__ == "__main__":
    raise SystemExit(main())
