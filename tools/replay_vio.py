"""Offline estimator replay over a recorded run bundle (sim_findings2 §13).

Feeds a bundle's HIGHRES_IMU stream, decoded race status, and re-detected
saved camera frames through a fresh GateDetector -> VisualInertialEstimator in
strict timestamp order — the same data the flight saw — and reports what the
estimator did with it. This is the instrument that settled the §12 scale
question (the in-flight §8.4 accumulator is timing-fragile and invalid below
~3 m/s; the per-leg long-baseline regression here is the trustworthy form)
and the pre-flight go/no-go gate for anchor-policy changes: replayed against
runs/20260729T115734Z + runs/frames_attempt3, the estimator must anchor the
real gate 4 during the attempt-4 scan window, not the signage decoy.

Reports: anchor/handover/re-anchor timeline, per-leg long-baseline scale
regression (pairs gated on >= 0.5 m of dead-reckoned range change; the
flight accumulator's 0.05 m pairing threshold is below PnP range resolution
at low speed), the flight-style scale_stats(), and the final state.

Usage:
    uv run python tools/replay_vio.py runs/<ts> --frames runs/frames_attemptN
    uv run python tools/replay_vio.py runs/<ts> --frames DIR --until-s 26.5   # cut at a crash
    uv run python tools/replay_vio.py runs/<ts> --frames DIR --config config/real3391.toml

Reads only; never sends anything. The bundle's own config.toml drives both
subsystems unless --config overrides it.
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
from pathlib import Path

import cv2

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "src"))

from aigp.estimation import VisualInertialEstimator  # noqa: E402
from aigp.perception import GateDetector  # noqa: E402
from aigp.settings import load_config  # noqa: E402
from aigp.state.vehicle_state import RaceStatus, VehicleState  # noqa: E402

LONG_BASE_M = 0.5      # min dead-reckoned range change per regression pair
MAX_GAP_S = 3.0        # max pair window (dead-reckoning drift bound)


def _load_events(bundle: Path):
    events: list[tuple[int, int, str, object]] = []
    t_first = None
    with open(bundle / "telemetry.jsonl", encoding="utf-8") as f:
        for line in f:
            if '"HIGHRES_IMU"' in line:
                rec = json.loads(line)
                m = rec["msg"]
                if t_first is None:
                    t_first = rec["t_us"]
                events.append((rec["t_us"], 1, "imu",
                               ((m["xacc"], m["yacc"], m["zacc"]),
                                (m["xgyro"], m["ygyro"], m["zgyro"]))))
            elif '"ENCAPSULATED_DATA"' in line:
                rec = json.loads(line)
                raw = bytes(rec["msg"]["data"])
                if raw and raw[0] == 1:
                    try:
                        _, sim_ms, start_ms, fin_ns, gate, last = \
                            struct.unpack_from("<BQqqIq", raw)
                    except struct.error:
                        continue
                    events.append((rec["t_us"], 0, "race",
                                   RaceStatus(sim_boot_time_ms=sim_ms,
                                              race_start_boot_time_ms=start_ms,
                                              race_finish_time_ns=fin_ns,
                                              active_gate_index=gate,
                                              last_gate_race_time=last)))
    return events, t_first


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bundle", type=Path, help="run directory (runs/<timestamp>)")
    ap.add_argument("--frames", type=Path, required=True,
                    help="saved-frame corpus dir (probe format)")
    ap.add_argument("--config", type=Path, default=None,
                    help="override the bundle's config.toml")
    ap.add_argument("--until-s", type=float, default=None,
                    help="stop this many seconds after the first record")
    ap.add_argument("--clusters", action="store_true",
                    help="dump the live cluster field on every anchor/index "
                         "change (audits promotion decisions: count floor + "
                         "candidate vetoes, sim_findings2 §13.16)")
    args = ap.parse_args()

    cfg = load_config(args.config or args.bundle / "config.toml")
    estimation = dict(cfg.estimation)
    hints_file = cfg.mission_dict.get("course_hints_file")
    if hints_file and Path(hints_file).exists():
        # Same §13.18 course-memory injection as run_vq2 (soft prior; a
        # bundle config without the key replays exactly as flown).
        from aigp.vq2 import load_course_hints
        legs, _vias, _speeds = load_course_hints(Path(hints_file))
        estimation["course_hints_legs"] = legs
        print(f"course hints: {len(legs)} legs from {hints_file}")
    vio = VisualInertialEstimator(estimation)
    det = GateDetector(dict(cfg.perception), attitude=vio.attitude_view())

    # Tap the scale accumulator's raw fixes for the long-baseline regression.
    samples: list[tuple[int, str, float, float, int]] = []
    orig_scale = vio._scale_update

    def tap(square: str, pnp_rng: float) -> None:
        if vio._t_us is not None and vio._anchor0 is not None:
            dr = math.dist(vio._p_dr, vio._anchor0)
            idx = vio._anchor.index if vio._anchor else -1
            samples.append((vio._t_us, square, pnp_rng, dr, idx))
        orig_scale(square, pnp_rng)

    vio._scale_update = tap

    events, t_first = _load_events(args.bundle)
    if t_first is None:
        print("no HIGHRES_IMU records in the bundle")
        return 1
    for p in sorted(args.frames.glob("frame_*.jpg")):
        parts = p.stem.split("_")
        events.append((int(parts[2]) // 1000, 2, "frame",
                       (int(parts[1]), int(parts[2]), p)))
    events.sort(key=lambda e: (e[0], e[1]))
    hi = t_first + int(args.until_s * 1e6) if args.until_s is not None else None

    def rel_s(t_us: int) -> float:
        return (t_us - t_first) / 1e6

    def dump_clusters() -> None:
        # White-box audit of the promotion inputs (precedent: the
        # _scale_update tap above). Flags: `veto` = fails the height/backstop
        # vetoes, `floor` = fails the count-credibility floor against the
        # current admissible field.
        admissible = [
            c for c in vio._clusters
            if c.count >= vio.anchor_min_frames and vio._anchor_candidate_ok(c.mean())
        ]
        floored = vio._count_floor(admissible)
        for c in sorted(vio._clusters, key=lambda c: -c.count):
            m = c.mean()
            flags = []
            if c not in admissible:
                flags.append("veto" if c.count >= vio.anchor_min_frames else "thin")
            elif c not in floored:
                flags.append("floor")
            age = (vio._t_us - c.last_t_us) / 1e6 if vio._t_us is not None else 0.0
            print(f"    clu n={c.count:3d} ({m[0]:6.1f},{m[1]:6.1f},{m[2]:5.1f}) "
                  f"h={-m[2]:4.1f} age={age:4.1f}s {' '.join(flags)}")

    race = RaceStatus()
    pending: list = []
    n_imu = n_frames = n_dets = 0
    last_anchor = None
    last_idx = None
    last_est = None
    for t_us, _, kind, payload in events:
        if hi is not None and t_us > hi:
            break
        if kind == "race":
            race = payload
            if args.clusters and race.active_gate_index != last_idx:
                if last_idx is not None:
                    print(f"[{rel_s(t_us):7.2f}s] race index {last_idx} -> "
                          f"{race.active_gate_index}")
                    dump_clusters()
                last_idx = race.active_gate_index
        elif kind == "imu":
            accel, gyro = payload
            last_est = vio.update(
                VehicleState(imu_accel=accel, imu_gyro=gyro, imu_time_us=t_us,
                             race_status=race), pending)
            pending = []
            n_imu += 1
            anchor = (None if last_est.gate_position is None
                      else (last_est.gate_index,
                            tuple(round(v, 1) for v in last_est.gate_position)))
            if anchor != last_anchor:
                print(f"[{rel_s(t_us):7.2f}s] anchor {last_anchor} -> {anchor}")
                # Only promotion-relevant transitions get a field dump —
                # per-fix mean drift would flood the audit.
                if args.clusters and (
                    (anchor is None) != (last_anchor is None)
                    or (anchor is not None and last_anchor is not None
                        and anchor[0] != last_anchor[0])
                ):
                    dump_clusters()
                last_anchor = anchor
        else:
            fid, t_ns, path = payload
            img = cv2.imread(str(path))
            if img is None:
                continue
            snap = VehicleState(imu_time_us=t_us, race_status=race)
            dets = det.process_frame(fid, img, t_ns, snap)
            pending.extend(dets)
            n_frames += 1
            n_dets += len(dets)

    print(f"\nreplayed {n_imu} IMU ticks, {n_frames} frames, {n_dets} detections")
    if last_est is not None:
        print(f"final est: pos {tuple(round(v, 1) for v in last_est.position)}  "
              f"gate_index {last_est.gate_index}  fix_age {last_est.fix_age_s}  "
              f"sigma {last_est.position_sigma_m:.2f}")
    print(f"flight-style scale_stats: "
          f"{ {k: (round(r, 4), round(w, 1)) for k, (r, w) in vio.scale_stats().items()} }")

    for sq in ("inner", "outer"):
        sub = [s for s in samples if s[1] == sq]
        if not sub:
            continue
        print(f"\n[{sq}] {len(sub)} accepted fixes — per-leg long-baseline regression:")
        legs: dict[int, list[tuple[int, float, float]]] = {}
        for t_us, _, pnp, dr, idx in sub:
            legs.setdefault(idx, []).append((t_us, pnp, dr))
        tot_num = tot_den = 0.0
        for idx in sorted(legs):
            pts = legs[idx]
            num = den = 0.0
            n_pairs = 0
            base: tuple[int, float, float] | None = None
            for t_us, pnp, dr in pts:
                if base is None:
                    base = (t_us, pnp, dr)
                    continue
                t0, p0, d0 = base
                if (t_us - t0) / 1e6 > MAX_GAP_S:
                    base = (t_us, pnp, dr)
                    continue
                d_imu = dr - d0
                if abs(d_imu) < LONG_BASE_M:
                    continue
                num += (pnp - p0) * d_imu
                den += d_imu * d_imu
                n_pairs += 1
                base = (t_us, pnp, dr)
            r = num / den if den > 0 else float("nan")
            span = (pts[-1][0] - pts[0][0]) / 1e6
            print(f"  leg idx={idx}: {len(pts):4d} fixes / {span:5.1f} s  "
                  f"pairs {n_pairs:3d}  ratio {r:7.4f}  weight {den:6.2f}")
            tot_num += num
            tot_den += den
        if tot_den > 0:
            print(f"  TOTAL: ratio {tot_num / tot_den:.4f}  weight {tot_den:.2f}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
