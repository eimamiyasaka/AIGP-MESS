"""Build the corner-net training dataset from recorded frame corpora.

Auto-labelling (docs/sim_findings2.md §13.11): run the classical GateDetector
over every corpus frame and keep only CONFIDENT detections — low reprojection
error and a large apparent size — whose corners are trustworthy ground truth.
Each sample is a square crop around the detected quad plus the four corner
coordinates in crop space (canonically ordered by angle around the centroid,
image frame). Training-time augmentation (directional blur, JPEG noise,
brightness, perspective jitter) is the small-quad/motion-blur domain transfer;
none is applied here.

Output: <out>/crops/NNNNNNN.png + <out>/index.jsonl, one record per sample:
  {"crop": "crops/0000001.png", "corners": [[x,y]x4], "scale": s,
   "src": "<frames_dir>/<frame stem>", "side_px": ..., "reproj": ...,
   "conf": ..., "square": "inner"|"outer"}
Corners are in CROP pixel coordinates (crop is resized to --crop-size).

Usage:
  uv run python tools/build_corner_dataset.py runs/corpus_3391_pad \
      runs/corpus_3391_flight runs/frames_attempt9 ... --out runs/corner_ds
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from aigp.perception.gate_detector import GateDetector  # noqa: E402
from aigp.settings import load_config  # noqa: E402
from aigp.state.vehicle_state import VehicleState  # noqa: E402


def canonical_order(corners: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Sort corners by angle around the centroid, starting at the smallest
    angle from image up-left, clockwise in image coordinates (y down)."""
    cx = sum(c[0] for c in corners) / 4.0
    cy = sum(c[1] for c in corners) / 4.0
    return sorted(corners, key=lambda c: math.atan2(c[1] - cy, c[0] - cx))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("frame_dirs", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--config", type=Path, default=Path("config/real3391.toml"))
    ap.add_argument("--crop-size", type=int, default=96)
    ap.add_argument(
        "--margin", type=float, default=0.45, help="crop margin as a fraction of the quad bbox size"
    )
    ap.add_argument(
        "--min-side-px", type=float, default=40.0, help="label-trust gate: min apparent side"
    )
    ap.add_argument(
        "--max-reproj-px",
        type=float,
        default=0.5,
        help="label-trust gate: max PnP reprojection RMS",
    )
    ap.add_argument("--min-conf", type=float, default=0.30)
    args = ap.parse_args()

    cfg = load_config(args.config)
    det = GateDetector(dict(cfg.perception))  # image-up ordering; canonical re-sort below

    (args.out / "crops").mkdir(parents=True, exist_ok=True)
    index = (args.out / "index.jsonl").open("w", encoding="utf-8")
    n_frames = n_dets = n_kept = 0

    for d in args.frame_dirs:
        for p in sorted(d.glob("frame_*.jpg")):
            img = cv2.imread(str(p))
            if img is None:
                continue
            parts = p.stem.split("_")
            fid, t_ns = int(parts[1]), int(parts[2])
            dets = det.process_frame(fid, img, t_ns, VehicleState(imu_time_us=t_ns // 1000))
            n_frames += 1
            n_dets += len(dets)
            for det_i, g in enumerate(dets):
                if (
                    g.side_px < args.min_side_px
                    or g.reproj_err_px > args.max_reproj_px
                    or g.confidence < args.min_conf
                ):
                    continue
                cs = canonical_order(list(g.corners_px))
                xs = [c[0] for c in cs]
                ys = [c[1] for c in cs]
                w = max(xs) - min(xs)
                h = max(ys) - min(ys)
                half = 0.5 * max(w, h) * (1.0 + 2.0 * args.margin)
                cx = 0.5 * (max(xs) + min(xs))
                cy = 0.5 * (max(ys) + min(ys))
                x0, y0 = int(round(cx - half)), int(round(cy - half))
                x1, y1 = int(round(cx + half)), int(round(cy + half))
                # Pad out-of-frame regions with black — honest (out-of-frame
                # is unknown) and matches flight-time crops at frame edges.
                pl, pt = max(0, -x0), max(0, -y0)
                pr = max(0, x1 - img.shape[1])
                pb = max(0, y1 - img.shape[0])
                crop = img[max(0, y0) : min(y1, img.shape[0]), max(0, x0) : min(x1, img.shape[1])]
                if crop.size == 0:
                    continue
                if pl or pt or pr or pb:
                    crop = cv2.copyMakeBorder(
                        crop, pt, pb, pl, pr, cv2.BORDER_CONSTANT, value=(0, 0, 0)
                    )
                scale = args.crop_size / crop.shape[0]
                crop = cv2.resize(
                    crop, (args.crop_size, args.crop_size), interpolation=cv2.INTER_AREA
                )
                rec_corners = [[(c[0] - x0) * scale, (c[1] - y0) * scale] for c in cs]
                name = f"crops/{n_kept:07d}.png"
                cv2.imwrite(str(args.out / name), crop)
                index.write(
                    json.dumps(
                        {
                            "crop": name,
                            "corners": rec_corners,
                            "scale": scale,
                            "src": f"{d.name}/{p.stem}",
                            "det_i": det_i,
                            "side_px": round(g.side_px, 1),
                            "reproj": round(g.reproj_err_px, 3),
                            "conf": round(g.confidence, 3),
                            "square": g.square,
                        }
                    )
                    + "\n"
                )
                n_kept += 1

    index.close()
    print(f"frames {n_frames}  detections {n_dets}  kept samples {n_kept}")
    print(f"dataset at {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
