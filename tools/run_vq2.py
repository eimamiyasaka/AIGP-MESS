"""VQ2 entry point — one command, zero input after launch (plan2, Phase 6).

Be in the sim session, launch this, and do nothing else. Bring-up waits for
telemetry, race status, and a working camera→detector→estimator chain (a gate
anchor); nothing is commanded until the start countdown has elapsed plus a
safety margin (a false start is a DSQ); the drone launches, flies every gate
confirmed by ``active_gate_index``, recovers misses and vision dropouts, and
stops when ``race_status.is_finished`` — writing ``runs/<timestamp>/``
(telemetry, commands, config, summary with per-gate splits) as the audit
bundle.

Training mode may reset the sim first (``--reset``) to restart the countdown
on this connection; Competitive locks resets out (the flag becomes an error).

Usage:
    uv run python tools/run_vq2.py --config config/default.toml
    uv run python tools/run_vq2.py --mode training --reset
    uv run python tools/run_vq2.py --mode competitive
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from aigp.vq2 import run_vq2  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="Fly the VQ2 course, one command")
    parser.add_argument("--config", type=Path, default=Path("config/default.toml"))
    parser.add_argument("--mode", choices=("training", "competitive"), default=None,
                        help="override [mission] mode (default: the config's)")
    parser.add_argument("--reset", action="store_true",
                        help="reset the sim once connected to restart the "
                             "countdown (Training only — errors in Competitive)")
    parser.add_argument("--save-frames", type=Path, default=None, metavar="DIR",
                        help="save every unique camera frame to DIR (probe "
                             "corpus format) for post-run perception diagnosis "
                             "(Training only)")
    args = parser.parse_args()

    run_dir = run_vq2(args.config, mode=args.mode, reset_first=args.reset,
                      save_frames=args.save_frames)

    summary = json.loads((run_dir / "summary.json").read_text())
    mission = summary.get("mission") or {}
    stop_reason = summary.get("stop_reason")
    print("\n=== VQ2 run summary ===")
    print(f"  run dir:      {run_dir}")
    print(f"  mode:         {mission.get('mode')}")
    print(f"  stop reason:  {stop_reason}")
    print(f"  finished:     {summary.get('finished')}")
    print(f"  gates passed: {summary.get('gates_passed')}")
    scale = summary.get("scale_check")
    if scale:
        for sq, v in scale.items():
            print(f"  scale[{sq}]:  ratio={v['ratio']}  weight={v['weight']}"
                  "   (away from 1.0 = assumed gate size wrong by that factor)")
    for s in summary.get("gate_splits", []):
        ns = s.get("last_gate_race_time_ns")
        race_s = None if ns is None or ns < 0 else round(ns / 1e9, 2)
        print(f"    gate index -> {s['index']}  race_time_s={race_s}")
    if mission.get("stop_detail"):
        print(f"  detail:       {mission['stop_detail']}")
    return 0 if stop_reason == "race_finished" else 1


if __name__ == "__main__":
    raise SystemExit(main())
