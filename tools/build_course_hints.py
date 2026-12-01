"""Build config/course_hints.toml from our OWN run bundles (course memory v1).

Fair play: this consumes nothing but our own recorded telemetry/run.log
(owner ruling 2026-08-01, sim_findings2 §13.18) — a self-measured practice
map, used by the stack as a promotion/search prior and mid-leg avoidance
offset, never as a blind waypoint source.

Extracted per gate index k:
  * ``leg``          — median vector from the gate k-1 crossing to the gate k
                       crossing (crossing = trace ``est`` nearest the
                       ``gate split: index -> k+1`` line). Leg vectors are
                       datum-stable run-to-run within a few metres (§13.17);
                       absolute positions are NOT (the datum random-walks) —
                       only differences within a run are used.
  * ``via_cross_m``  — signed cross-track avoidance offset for the leg TO
                       gate k, emitted when >= --min-clips threat-2 strikes
                       from DIFFERENT runs land mid-leg there (e.g. the
                       parked jet on the g3->4 leg, hit in 7 runs, §13.18).
                       Sign: + = left of track (the planner offsets AWAY
                       from the measured clip-mass side).

Usage:
  uv run python tools/build_course_hints.py runs/20260801T110817Z runs/... \
      [--out config/course_hints.toml] [--via-magnitude 2.5] [--min-clips 2]

Review the emitted file before flying it; provisional entries (e.g. a gate
seen but never split-confirmed) are added by hand with a comment.
"""

from __future__ import annotations

import argparse
import math
import re
import statistics
from pathlib import Path

TRACE = re.compile(
    r"trace phase=\S+ planner=(\S+) idx=(\d+) .*est=\(([^)]*)\) \|v\|")
SPLIT = re.compile(r"gate split: index -> (\d+)")
CLIP = re.compile(r"collision id=\d+ threat=([2-9]) impulse=([\d.]+)")


def parse_run(run_dir: Path):
    """Return (crossings {gate_idx: est}, clips [(pursue_idx, est, impulse)])."""
    crossings: dict[int, tuple[float, float, float]] = {}
    clips: list[tuple[int, tuple[float, float, float], float]] = []
    last_est = None
    last_idx = None
    log = run_dir / "run.log"
    for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
        m = TRACE.search(line)
        if m:
            last_idx = int(m.group(2))
            last_est = tuple(float(x) for x in m.group(3).split(","))
            continue
        m = SPLIT.search(line)
        if m and last_est is not None:
            crossings.setdefault(int(m.group(1)) - 1, last_est)
            continue
        m = CLIP.search(line)
        if m and last_est is not None and last_idx is not None:
            clips.append((last_idx, last_est, float(m.group(2))))
    return crossings, clips


def cross_track(leg, rel):
    """Signed cross-track of ``rel`` vs the horizontal leg direction
    (+ = left of track: perp = (-uy, ux))."""
    ux, uy = leg[0], leg[1]
    n = math.hypot(ux, uy)
    if n < 1e-6:
        return 0.0
    ux, uy = ux / n, uy / n
    return rel[0] * -uy + rel[1] * ux


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bundles", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, default=Path("config/course_hints.toml"))
    ap.add_argument("--via-magnitude", type=float, default=2.5)
    ap.add_argument("--min-clips", type=int, default=2)
    ap.add_argument("--mid-leg-margin", type=float, default=3.0,
                    help="clips closer than this to either gate are frame "
                         "clips, not leg obstacles")
    args = ap.parse_args()

    runs = [(b, *parse_run(b)) for b in args.bundles]

    # Per-index leg vectors (median over runs that crossed both endpoints).
    max_idx = max((max(c) for _, c, _ in runs if c), default=-1)
    legs: dict[int, tuple[float, float, float]] = {}
    counts: dict[int, int] = {}
    for k in range(1, max_idx + 1):
        vecs = [tuple(c[k][i] - c[k - 1][i] for i in range(3))
                for _, c, _ in runs if k in c and k - 1 in c]
        if vecs:
            legs[k] = tuple(statistics.median(v[i] for v in vecs) for i in range(3))
            counts[k] = len(vecs)

    # Mid-leg threat-2 clips, grouped by the pursued index, cross-track stats.
    vias: dict[int, tuple[float, int]] = {}
    for k, leg in legs.items():
        crosses = []
        for _b, c, clps in runs:
            if k - 1 not in c:
                continue
            start = c[k - 1]
            for idx, est, imp in clps:
                if idx != k or imp < 1.0:
                    continue
                rel = tuple(est[i] - start[i] for i in range(3))
                along = (rel[0] * leg[0] + rel[1] * leg[1]) / max(
                    1e-6, math.hypot(leg[0], leg[1]))
                leg_len = math.hypot(leg[0], leg[1])
                if args.mid_leg_margin < along < leg_len - args.mid_leg_margin:
                    crosses.append(cross_track(leg, rel))
                    break  # one clip per run per leg
        if len(crosses) >= args.min_clips:
            mean_cross = statistics.mean(crosses)
            side = -1.0 if mean_cross > 0 else 1.0  # away from the clip mass
            vias[k] = (side * args.via_magnitude, len(crosses))

    lines = [
        "# Self-measured course memory (tools/build_course_hints.py).",
        "# Fair play: derived from OUR OWN run bundles only (owner ruling",
        "# 2026-08-01, sim_findings2 §13.18). leg = median crossing-to-crossing",
        "# vector; via_cross_m = mid-leg avoidance offset (+ = left of track),",
        "# emitted where >=2 runs recorded mid-leg threat-2 strikes.",
        "",
    ]
    for k in sorted(legs):
        lines.append(f"[gates.g{k}]")
        v = legs[k]
        lines.append(
            f"leg = [{v[0]:.1f}, {v[1]:.1f}, {v[2]:.1f}]"
            f"  # n={counts[k]} runs")
        if k in vias:
            off, nclips = vias[k]
            lines.append(f"via_cross_m = {off:.1f}  # {nclips} runs clipped mid-leg")
        lines.append("")
    args.out.write_text("\n".join(lines), encoding="utf-8")
    print(f"wrote {args.out}: {len(legs)} legs, {len(vias)} via offsets")
    for k in sorted(legs):
        via = f"  via={vias[k][0]:+.1f} ({vias[k][1]} clips)" if k in vias else ""
        print(f"  g{k}: leg={tuple(round(x,1) for x in legs[k])} n={counts[k]}{via}")


if __name__ == "__main__":
    main()
