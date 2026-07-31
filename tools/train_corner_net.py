"""Train the corner-heatmap refinement net (docs/sim_findings2.md §13.11).

Input: the auto-labelled crop dataset from tools/build_corner_dataset.py.
Model: a small (~0.5 M param) conv net, 96x96 BGR crop -> 48x48 single-channel
corner heatmap (4 gaussian peaks). Peak decoding + the detector's existing
corner ordering/PnP stay downstream, so the estimator interface is unchanged.

Training-time augmentation IS the domain transfer to the regimes that break
the classical corner refinement (sim_findings2 §13.8): directional motion
blur (speed), JPEG artefacts, noise, brightness, small affine warps.

Usage:
  uv run --group ml python tools/train_corner_net.py runs/corner_ds \
      --out models/corner_net [--epochs 60] [--val-src frames_attempt11,corpus_3391_flight]

Outputs: <out>/corner_net.pt (best weights), <out>/corner_net.onnx (deploy),
<out>/train_log.txt.
"""

from __future__ import annotations

import argparse
import json
import math
import random
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, Dataset

CROP = 96
HEAT = 48
SIGMA = 1.5


def make_heatmap(corners: np.ndarray) -> np.ndarray:
    """4 gaussian peaks in HEAT-space from corners in CROP-space."""
    hm = np.zeros((HEAT, HEAT), np.float32)
    ys, xs = np.mgrid[0:HEAT, 0:HEAT]
    for cx, cy in corners:
        gx, gy = cx * HEAT / CROP, cy * HEAT / CROP
        hm = np.maximum(
            hm, np.exp(-((xs - gx) ** 2 + (ys - gy) ** 2) / (2 * SIGMA**2)).astype(np.float32)
        )
    return hm


def motion_blur(img: np.ndarray, max_len: int = 11) -> np.ndarray:
    length = random.randint(2, max_len)
    angle = random.uniform(0, 180)
    k = np.zeros((length, length), np.float32)
    k[length // 2, :] = 1.0
    rot = cv2.getRotationMatrix2D((length / 2 - 0.5, length / 2 - 0.5), angle, 1.0)
    k = cv2.warpAffine(k, rot, (length, length))
    s = k.sum()
    if s <= 0:
        return img
    return cv2.filter2D(img, -1, k / s)


class CropSet(Dataset):
    def __init__(self, root: Path, records: list[dict], train: bool):
        self.root = root
        self.recs = records
        self.train = train

    def __len__(self) -> int:
        return len(self.recs)

    def __getitem__(self, i: int):
        r = self.recs[i]
        img = cv2.imread(str(self.root / r["crop"]))
        corners = np.array(r["corners"], np.float32)

        if self.train:
            # Small affine jitter (rotation/scale/shift), corners transformed.
            if random.random() < 0.8:
                ang = random.uniform(-15, 15)
                sc = random.uniform(0.8, 1.2)
                tx, ty = random.uniform(-8, 8), random.uniform(-8, 8)
                m = cv2.getRotationMatrix2D((CROP / 2, CROP / 2), ang, sc)
                m[:, 2] += (tx, ty)
                warped = (m[:, :2] @ corners.T).T + m[:, 2]
                if warped.min() >= 2 and warped.max() <= CROP - 3:
                    img = cv2.warpAffine(img, m, (CROP, CROP))
                    corners = warped.astype(np.float32)
            if random.random() < 0.5:
                img = cv2.flip(img, 1)
                corners[:, 0] = CROP - 1 - corners[:, 0]
            # Small-quad domain transfer: the trust gate only admits >=32 px
            # quads as labels, but deployment refines 12-18 px quads whose
            # crops arrive UPSCALED — simulate with a down/up resize roundtrip
            # (a 15 px quad's crop is ~29 px source resized to 96).
            if random.random() < 0.5:
                lo = random.randint(24, 88)
                img = cv2.resize(
                    cv2.resize(img, (lo, lo), interpolation=cv2.INTER_AREA),
                    (CROP, CROP),
                    interpolation=cv2.INTER_LINEAR,
                )
            if random.random() < 0.6:
                img = motion_blur(img)
            if random.random() < 0.5:
                img = cv2.convertScaleAbs(
                    img, alpha=random.uniform(0.6, 1.4), beta=random.uniform(-25, 25)
                )
            if random.random() < 0.4:
                img = np.clip(
                    img.astype(np.float32) + np.random.normal(0, random.uniform(2, 8), img.shape),
                    0,
                    255,
                ).astype(np.uint8)
            if random.random() < 0.5:
                q = random.randint(40, 95)
                ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])
                if ok:
                    img = cv2.imdecode(enc, cv2.IMREAD_COLOR)

        x = torch.from_numpy(img.transpose(2, 0, 1).astype(np.float32) / 255.0)
        y = torch.from_numpy(make_heatmap(corners))[None]
        return x, y, torch.from_numpy(corners)


class CornerNet(nn.Module):
    """96x96x3 -> 48x48x1 heatmap logits. ~0.5 M params, CPU-friendly."""

    def __init__(self, ch: int = 24):
        super().__init__()

        def block(cin, cout, stride=1):
            return nn.Sequential(
                nn.Conv2d(cin, cout, 3, stride, 1, bias=False),
                nn.BatchNorm2d(cout),
                nn.ReLU(inplace=True),
            )

        self.stem = nn.Sequential(block(3, ch), block(ch, ch))  # 96
        self.d1 = nn.Sequential(block(ch, ch * 2, 2), block(ch * 2, ch * 2))  # 48
        self.d2 = nn.Sequential(block(ch * 2, ch * 4, 2), block(ch * 4, ch * 4))  # 24
        self.d3 = nn.Sequential(block(ch * 4, ch * 4, 2), block(ch * 4, ch * 4))  # 12
        self.u2 = block(ch * 4 + ch * 4, ch * 4)  # 24 (upsample d3 + skip d2)
        self.u1 = block(ch * 4 + ch * 2, ch * 2)  # 48 (upsample u2 + skip d1)
        self.head = nn.Conv2d(ch * 2, 1, 1)

    def forward(self, x):
        s = self.stem(x)
        d1 = self.d1(s)
        d2 = self.d2(d1)
        d3 = self.d3(d2)
        u2 = self.u2(
            torch.cat(
                [
                    nn.functional.interpolate(
                        d3, scale_factor=2, mode="bilinear", align_corners=False
                    ),
                    d2,
                ],
                1,
            )
        )
        u1 = self.u1(
            torch.cat(
                [
                    nn.functional.interpolate(
                        u2, scale_factor=2, mode="bilinear", align_corners=False
                    ),
                    d1,
                ],
                1,
            )
        )
        return self.head(u1)


def decode_corners(hm: np.ndarray, n: int = 4) -> np.ndarray:
    """Top-n 3x3-NMS peaks + weighted 3x3 sub-pixel centroid, CROP-space."""
    peaks = []
    h = hm.copy()
    for _ in range(n):
        idx = int(np.argmax(h))
        py, px = divmod(idx, h.shape[1])
        y0, y1 = max(0, py - 1), min(h.shape[0], py + 2)
        x0, x1 = max(0, px - 1), min(h.shape[1], px + 2)
        w = hm[y0:y1, x0:x1]
        ys, xs = np.mgrid[y0:y1, x0:x1]
        tot = w.sum()
        if tot > 0:
            peaks.append((float((xs * w).sum() / tot), float((ys * w).sum() / tot)))
        else:
            peaks.append((float(px), float(py)))
        h[max(0, py - 2) : py + 3, max(0, px - 2) : px + 3] = -1.0
    return np.array(peaks, np.float32) * (CROP / HEAT)


def corner_err(pred: np.ndarray, gt: np.ndarray) -> float:
    """Greedy match, mean px error in CROP space."""
    used, errs = set(), []
    for g in gt:
        best, bi = 1e9, -1
        for i, p in enumerate(pred):
            if i in used:
                continue
            d = math.dist(p, g)
            if d < best:
                best, bi = d, i
        used.add(bi)
        errs.append(best)
    return float(np.mean(errs))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("dataset", type=Path)
    ap.add_argument("--out", type=Path, default=Path("models/corner_net"))
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--batch", type=int, default=64)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument(
        "--val-src",
        default="frames_attempt11,corpus_3391_flight",
        help="comma-separated source-dir prefixes held out for validation",
    )
    args = ap.parse_args()

    recs = [json.loads(line) for line in (args.dataset / "index.jsonl").open(encoding="utf-8")]
    val_pfx = tuple(args.val_src.split(","))
    train_recs = [r for r in recs if not r["src"].startswith(val_pfx)]
    val_recs = [r for r in recs if r["src"].startswith(val_pfx)]
    print(f"samples: train {len(train_recs)}  val {len(val_recs)}")

    dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"device: {dev}")
    net = CornerNet().to(dev)
    n_par = sum(p.numel() for p in net.parameters())
    print(f"params: {n_par / 1e6:.2f} M")

    tl = DataLoader(
        CropSet(args.dataset, train_recs, True),
        batch_size=args.batch,
        shuffle=True,
        num_workers=0,
        drop_last=True,
    )
    vl = DataLoader(
        CropSet(args.dataset, val_recs, False), batch_size=args.batch, shuffle=False, num_workers=0
    )
    opt = torch.optim.Adam(net.parameters(), lr=args.lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, args.epochs)

    args.out.mkdir(parents=True, exist_ok=True)
    log = (args.out / "train_log.txt").open("w", encoding="utf-8")
    best = 1e9
    for ep in range(args.epochs):
        net.train()
        tot = n = 0
        for x, y, _ in tl:
            x, y = x.to(dev), y.to(dev)
            logits = net(x)
            w = 1.0 + 20.0 * y
            loss = (w * (torch.sigmoid(logits) - y) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            tot += float(loss) * len(x)
            n += len(x)
        sched.step()

        net.eval()
        errs = []
        with torch.no_grad():
            for x, _, gt in vl:
                hm = torch.sigmoid(net(x.to(dev))).cpu().numpy()
                for j in range(len(x)):
                    errs.append(corner_err(decode_corners(hm[j, 0]), gt[j].numpy()))
        verr = float(np.mean(errs)) if errs else float("nan")
        line = f"epoch {ep + 1:3d}  train_loss {tot / max(n, 1):.5f}  val_corner_px {verr:.3f}"
        print(line)
        log.write(line + "\n")
        log.flush()
        if verr < best:
            best = verr
            torch.save(net.state_dict(), args.out / "corner_net.pt")

    net.load_state_dict(torch.load(args.out / "corner_net.pt", map_location=dev))
    net.eval()
    torch.onnx.export(
        net.to("cpu"),
        torch.zeros(1, 3, CROP, CROP),
        str(args.out / "corner_net.onnx"),
        input_names=["crop"],
        output_names=["heatmap"],
        dynamic_axes={"crop": {0: "n"}, "heatmap": {0: "n"}},
    )
    print(f"best val corner error: {best:.3f} px  -> {args.out / 'corner_net.onnx'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
