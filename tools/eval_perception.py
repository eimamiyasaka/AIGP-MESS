"""Offline perception evaluation harness (VQ2 Phase 3).

Two modes, one detector, seconds per iteration:

Corpus mode — run a `Perception` over a directory of captured frames:
    uv run python tools/eval_perception.py runs/corpus_3391_pad \\
        --labels tests/data/corpus_labels_3391.json --overlays runs/eval_pad
Frames are `frame_<frame_id>_<epoch_ns>.jpg` (probe.py --save-frames output).
With labels, reports detection rate on "visible" frames and false-positive
rate on "no_gate" frames; unlabeled frames are processed but excluded from
the rates. Labels JSON is either flat {"visible": [[a,b],...], "no_gate":
[...]} (inclusive frame_id ranges) or keyed by corpus directory basename.

Synthetic mode — seeded random poses rendered by fake_sim's projective camera,
scored against the renderer's own ground truth (the <10 %-of-range gate):
    uv run python tools/eval_perception.py --synthetic 200 --seed 7 --max-range 15

Both modes report per-frame latency; the detector runs on the ~30 Hz vision
thread, so keep it well under 33 ms.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "tools"))

from aigp.perception import GateDetector  # noqa: E402
from aigp.state.vehicle_state import VehicleState  # noqa: E402

_FRAME_RE = re.compile(r"frame_(\d+)_(\d+)\.(?:jpg|jpeg|png)$")


def parse_frame_name(path: Path) -> tuple[int, int] | None:
    m = _FRAME_RE.search(path.name)
    return (int(m.group(1)), int(m.group(2))) if m else None


def load_labels(path: Path, corpus_key: str) -> dict[str, list[list[int]]]:
    raw = json.loads(path.read_text())
    if corpus_key in raw:
        raw = raw[corpus_key]
    if "visible" not in raw and "no_gate" not in raw:
        raise SystemExit(f"labels file has no entry for {corpus_key!r} "
                         f"and is not a flat visible/no_gate file")
    return {"visible": raw.get("visible", []), "no_gate": raw.get("no_gate", [])}


def in_ranges(frame_id: int, ranges: list[list[int]]) -> bool:
    return any(a <= frame_id <= b for a, b in ranges)


def draw_overlay(image: np.ndarray, detections) -> np.ndarray:
    out = image.copy()
    for d in detections:
        pts = np.array(d.corners_px, dtype=np.int32)
        cv2.polylines(out, [pts], True, (0, 255, 0), 1, cv2.LINE_AA)
        for j, (u, v) in enumerate(d.corners_px):     # tl marked to audit ordering
            col = (0, 255, 255) if j == 0 else (0, 255, 0)
            cv2.circle(out, (int(u), int(v)), 3, col, -1)
        cv2.putText(out, f"{d.range_m:.1f}m c{d.confidence:.2f}",
                    (int(d.centre_px[0]) - 30, int(d.centre_px[1])),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
    return out


def _latency_stats(lat_ms: list[float]) -> dict[str, float]:
    arr = np.array(lat_ms or [0.0])
    return {"mean_ms": float(arr.mean()), "p50_ms": float(np.percentile(arr, 50)),
            "p95_ms": float(np.percentile(arr, 95)), "max_ms": float(arr.max())}


def run_corpus(detector, frames_dir: Path, labels: dict | None = None,
               overlays: Path | None = None, stride: int = 1,
               limit: int | None = None) -> dict:
    files = sorted(p for p in frames_dir.iterdir()
                   if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
    files = files[::stride][:limit]
    if overlays:
        overlays.mkdir(parents=True, exist_ok=True)
    lat_ms: list[float] = []
    per_frame: list[dict] = []
    for idx, path in enumerate(files):
        parsed = parse_frame_name(path)
        frame_id, t_ns = parsed if parsed else (idx, 0)
        image = cv2.imread(str(path))
        if image is None:
            continue
        t0 = time.perf_counter()
        dets = detector.process_frame(frame_id, image, t_ns, VehicleState())
        lat_ms.append((time.perf_counter() - t0) * 1e3)
        per_frame.append({
            "frame_id": frame_id, "file": path.name, "n": len(dets),
            "detections": [{
                "corners_px": d.corners_px, "range_m": d.range_m,
                "confidence": d.confidence, "reproj_err_px": d.reproj_err_px,
                "side_px": d.side_px,
            } for d in dets],
        })
        if overlays:
            cv2.imwrite(str(overlays / path.name), draw_overlay(image, dets))
    summary: dict = {
        "frames": len(per_frame),
        "frames_with_detection": sum(1 for f in per_frame if f["n"] > 0),
        "latency": _latency_stats(lat_ms),
        "per_frame": per_frame,
    }
    if labels:
        vis = [f for f in per_frame if in_ranges(f["frame_id"], labels["visible"])]
        neg = [f for f in per_frame if in_ranges(f["frame_id"], labels["no_gate"])]
        misses = [f["frame_id"] for f in vis if f["n"] == 0]
        fps = [f["frame_id"] for f in neg if f["n"] > 0]
        summary["labelled"] = {
            "visible_frames": len(vis),
            "detected": len(vis) - len(misses),
            "detection_rate": (len(vis) - len(misses)) / len(vis) if vis else None,
            "missed_frame_ids": misses[:40],
            "no_gate_frames": len(neg),
            "false_positives": len(fps),
            "fp_rate": len(fps) / len(neg) if neg else None,
            "fp_frame_ids": fps[:40],
        }
    return summary


# ---- synthetic mode -------------------------------------------------------------


def _target_visible(fake_sim, pos, quat, gate, w: int, h: int,
                    margin: float = 4.0) -> bool:
    """True when the gate's full inner aperture projects inside the frame."""
    inner = fake_sim._gate_quads(gate)[1]
    cam = fake_sim.world_to_camera(pos, quat, inner)
    if (cam[:, 2] < 0.3).any():
        return False
    px = fake_sim._project(cam, w, h)
    return bool((px[:, 0] > margin).all() and (px[:, 0] < w - margin).all()
                and (px[:, 1] > margin).all() and (px[:, 1] < h - margin).all())


def run_synthetic(detector, n: int, seed: int = 0, max_range: float = 15.0,
                  overlays: Path | None = None, w: int = 640, h: int = 360) -> dict:
    import fake_sim
    rng = np.random.default_rng(seed)
    tilt = math.radians(20.0)
    if overlays:
        overlays.mkdir(parents=True, exist_ok=True)
    att = SimpleNamespace(quat=None)
    att.update = lambda _state: SimpleNamespace(quat=att.quat, converged=True)
    detector._attitude = att

    tried = valid = detected = 0
    errs_frac: list[float] = []
    unmatched = 0
    lat_ms: list[float] = []
    worst: list[tuple[float, int]] = []
    while valid < n and tried < n * 8:
        tried += 1
        gate = fake_sim.GATES[int(rng.integers(len(fake_sim.GATES)))]
        c = np.array(gate["centre"])
        nrm = np.array(gate["normal"])
        r = float(rng.uniform(3.0, max_range))
        lat = np.cross([0.0, 0.0, -1.0], nrm)
        pos = (c - nrm * r + lat * rng.uniform(-0.25, 0.25) * r
               + np.array([0.0, 0.0, rng.uniform(-1.0, 0.5)]))
        d = c - pos
        yaw = math.atan2(d[1], d[0]) + float(rng.normal(0.0, 0.10))
        elev = math.atan2(-d[2], math.hypot(d[0], d[1]))
        pitch = elev - tilt + float(rng.normal(0.0, 0.06))
        roll = float(rng.normal(0.0, 0.15))
        quat = fake_sim._euler_to_quat(roll, pitch, yaw)
        if not _target_visible(fake_sim, tuple(pos), quat, gate, w, h):
            continue
        valid += 1
        img = fake_sim.render_view(tuple(pos), quat, w, h)
        att.quat = quat
        t0 = time.perf_counter()
        dets = detector.process_frame(valid, img, 0, VehicleState())
        lat_ms.append((time.perf_counter() - t0) * 1e3)

        centres_cam = fake_sim.world_to_camera(
            tuple(pos), quat, np.array([g["centre"] for g in fake_sim.GATES]))
        truth = centres_cam[gate["id"]]
        rng_t = float(np.linalg.norm(truth))
        hit = None
        for det in dets:
            p = np.array(det.position_camera)
            d_all = np.linalg.norm(centres_cam - p, axis=1)
            j = int(np.argmin(d_all))
            if float(d_all[j]) > max(0.75, 0.15 * float(np.linalg.norm(centres_cam[j]))):
                unmatched += 1
                continue
            if j == gate["id"]:
                hit = float(np.linalg.norm(p - truth))
        if hit is not None:
            detected += 1
            errs_frac.append(hit / rng_t)
            worst.append((hit / rng_t, valid))
        if overlays:
            cv2.imwrite(str(overlays / f"syn_{valid:04d}.png"), draw_overlay(img, dets))
    errs = np.array(errs_frac or [np.nan])
    worst.sort(reverse=True)
    return {
        "poses": valid,
        "detected": detected,
        "detection_rate": detected / valid if valid else None,
        "err_over_range": {"p50": float(np.nanpercentile(errs, 50)),
                           "p95": float(np.nanpercentile(errs, 95)),
                           "max": float(np.nanmax(errs))},
        "unmatched_detections": unmatched,
        "latency": _latency_stats(lat_ms),
        "worst": worst[:5],
    }


def _load_perception_params(config_path: Path | None) -> dict:
    if config_path is None or not config_path.exists():
        return {}
    import tomllib
    with config_path.open("rb") as f:
        return tomllib.load(f).get("perception", {})


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("frames_dir", nargs="?", type=Path)
    ap.add_argument("--labels", type=Path)
    ap.add_argument("--overlays", type=Path)
    ap.add_argument("--config", type=Path, default=REPO_ROOT / "config" / "default.toml")
    ap.add_argument("--stride", type=int, default=1)
    ap.add_argument("--limit", type=int)
    ap.add_argument("--json", type=Path, help="write the full summary here")
    ap.add_argument("--synthetic", type=int, metavar="N")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-range", type=float, default=15.0)
    args = ap.parse_args()

    detector = GateDetector(_load_perception_params(args.config))
    if args.synthetic:
        summary = run_synthetic(detector, args.synthetic, seed=args.seed,
                                max_range=args.max_range, overlays=args.overlays)
        print(f"synthetic: {summary['detected']}/{summary['poses']} detected "
              f"({100 * summary['detection_rate']:.1f}%)  "
              f"err/range p50 {100 * summary['err_over_range']['p50']:.2f}%  "
              f"p95 {100 * summary['err_over_range']['p95']:.2f}%  "
              f"max {100 * summary['err_over_range']['max']:.2f}%  "
              f"unmatched {summary['unmatched_detections']}")
    else:
        if not args.frames_dir or not args.frames_dir.is_dir():
            ap.error("frames_dir missing (or pass --synthetic N)")
        labels = None
        if args.labels:
            labels = load_labels(args.labels, args.frames_dir.name)
        summary = run_corpus(detector, args.frames_dir, labels=labels,
                             overlays=args.overlays, stride=args.stride,
                             limit=args.limit)
        print(f"{args.frames_dir.name}: {summary['frames_with_detection']}"
              f"/{summary['frames']} frames with >=1 detection")
        if labels:
            lab = summary["labelled"]
            det_pc = (f"{100 * lab['detection_rate']:.1f}%"
                      if lab["detection_rate"] is not None else "n/a")
            fp_pc = f"{100 * lab['fp_rate']:.2f}%" if lab["fp_rate"] is not None else "n/a"
            print(f"  visible: {lab['detected']}/{lab['visible_frames']} ({det_pc})"
                  f"  misses: {lab['missed_frame_ids']}")
            print(f"  no-gate: {lab['false_positives']}/{lab['no_gate_frames']} FP ({fp_pc})"
                  f"  fps: {lab['fp_frame_ids']}")
    lat = summary["latency"]
    print(f"  latency mean {lat['mean_ms']:.2f} ms  p95 {lat['p95_ms']:.2f} ms  "
          f"max {lat['max_ms']:.2f} ms")
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(summary, indent=2, default=str))
        print(f"  summary -> {args.json}")


if __name__ == "__main__":
    main()
