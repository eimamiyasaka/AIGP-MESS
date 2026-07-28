"""GateDetector + PnP tests (VQ2 Phase 3 gate).

Synthetic geometry runs against fake_sim's projective renderer (pure
`render_view` calls, no subprocess); real-corpus regression tests score the
hand-labelled frame ranges in tests/data/corpus_labels_3391.json and skip
when the corpus directories are absent.
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import eval_perception as ep  # noqa: E402
import fake_sim  # noqa: E402
from aigp.perception import (  # noqa: E402
    GateDetector,
    body_vec_to_camera,
    camera_vec_to_body,
    pixel_ray,
    up_direction_in_image,
)
from aigp.state.vehicle_state import VehicleState  # noqa: E402

TILT = math.radians(20.0)
LABELS = REPO_ROOT / "tests" / "data" / "corpus_labels_3391.json"


def _truth_attitude(quat):
    """AttitudeSource stub feeding the detector a known true attitude."""
    return SimpleNamespace(update=lambda state: SimpleNamespace(quat=quat, converged=True))


def _detect(img, quat=None, params=None):
    det = GateDetector(params, attitude=_truth_attitude(quat) if quat else None)
    return det.process_frame(1, img, 0, VehicleState())


# ---- intrinsics / camera-frame helpers ------------------------------------------


def test_pixel_ray_matches_intrinsics():
    # A camera point projected through the spec intrinsics must come back as
    # the same bearing.
    pc = np.array([1.5, -0.8, 12.0])
    u = 320.0 * pc[0] / pc[2] + 320.0
    v = 320.0 * pc[1] / pc[2] + 180.0
    ray = np.array(pixel_ray(u, v))
    assert np.allclose(ray, pc / np.linalg.norm(pc), atol=1e-9)
    # Principal point is the boresight.
    assert pixel_ray(320.0, 180.0) == pytest.approx((0.0, 0.0, 1.0))


def test_camera_body_transform_is_the_20_deg_tilt():
    # Body +x maps to a camera vector 20 deg below the boresight (camera is
    # tilted up, so the nose sits low in the image).
    assert body_vec_to_camera((1.0, 0.0, 0.0)) == pytest.approx(
        (0.0, math.sin(TILT), math.cos(TILT)))
    # Round trip.
    v = (0.3, -0.5, 0.9)
    assert camera_vec_to_body(body_vec_to_camera(v)) == pytest.approx(v)


def test_up_direction_in_image():
    # Level flight: world up is screen up regardless of the camera tilt.
    assert up_direction_in_image(fake_sim._euler_to_quat(0.0, 0.0, 0.0)) == \
        pytest.approx((0.0, -1.0), abs=1e-9)
    # Rolled right 90 deg: world up points to the image left.
    assert up_direction_in_image(fake_sim._euler_to_quat(math.pi / 2, 0.0, 0.0)) == \
        pytest.approx((-1.0, 0.0), abs=1e-9)
    # Camera looking straight down gravity is degenerate.
    assert up_direction_in_image(
        fake_sim._euler_to_quat(0.0, math.pi / 2 - TILT + 0.01, 0.0)) is None


# ---- synthetic pose recovery ----------------------------------------------------


CASES = [
    # (drone pos, rpy, gate centre) — off-axis, yawed, rolled, near and far.
    ((0.0, 1.0, -2.5), (0.0, -TILT + 0.03, 0.28), (11.0, 4.0, -2.0)),
    ((0.0, 0.0, -2.0), (0.0, -TILT, 0.0), (14.5, 0.5, -2.0)),
    ((0.0, 0.0, -2.0), (0.3, -TILT, 0.0), (8.0, 0.0, -2.0)),
    ((0.0, -1.0, -3.0), (-0.2, -TILT + 0.1, -0.1), (6.0, -1.5, -2.5)),
]


@pytest.mark.parametrize("pos,rpy,centre", CASES)
def test_synthetic_pose_recovery(pos, rpy, centre):
    quat = fake_sim._euler_to_quat(*rpy)
    gate = {"id": 0, "centre": centre, "normal": (-1.0, 0.0, 0.0)}
    img = fake_sim.render_view(pos, quat, 640, 360, gates=(gate,))
    dets = _detect(img, quat=quat)
    assert dets, "gate not detected"
    truth = fake_sim.world_to_camera(pos, quat, np.array([centre]))[0]
    rng = float(np.linalg.norm(truth))
    err = float(np.linalg.norm(np.array(dets[0].position_camera) - truth))
    assert err < 0.10 * rng, f"pose error {err:.2f} m at {rng:.1f} m range"
    assert dets[0].gravity_aligned


def test_look_through_next_gate_still_detected():
    # The racing view: the next gate dead-centre through the current aperture.
    pos = (0.0, 0.0, -2.0)
    quat = fake_sim._euler_to_quat(0.0, -TILT, 0.0)
    gates = (
        {"id": 0, "centre": (8.0, 0.0, -2.0), "normal": (-1.0, 0.0, 0.0)},
        {"id": 1, "centre": (28.0, 0.5, -2.0), "normal": (-1.0, 0.0, 0.0)},
    )
    img = fake_sim.render_view(pos, quat, 640, 360, gates=gates)
    dets = _detect(img, quat=quat)
    truth = fake_sim.world_to_camera(pos, quat, np.array([gates[0]["centre"]]))[0]
    rng = float(np.linalg.norm(truth))
    best = min((float(np.linalg.norm(np.array(d.position_camera) - truth))
                for d in dets), default=math.inf)
    assert best < 0.10 * rng, f"near gate lost to look-through (best err {best:.2f} m)"


def test_multiple_gates_reported():
    pos = (0.0, 0.0, -2.0)
    quat = fake_sim._euler_to_quat(0.0, -TILT, 0.0)
    gates = (
        {"id": 0, "centre": (10.0, -3.5, -2.0), "normal": (-1.0, 0.0, 0.0)},
        {"id": 1, "centre": (12.0, 4.0, -2.5), "normal": (-1.0, 0.0, 0.0)},
    )
    img = fake_sim.render_view(pos, quat, 640, 360, gates=gates)
    dets = _detect(img, quat=quat)
    assert len(dets) >= 2
    ranges = sorted(d.range_m for d in dets[:2])
    truths = fake_sim.world_to_camera(pos, quat, np.array([g["centre"] for g in gates]))
    expect = sorted(float(np.linalg.norm(t)) for t in truths)
    for got, want in zip(ranges, expect, strict=True):
        assert abs(got - want) < 0.10 * want


# ---- upright disambiguation -----------------------------------------------------


def test_corner_order_follows_gravity_under_roll():
    roll = 0.45
    pos = (0.0, 0.0, -3.0)
    quat = fake_sim._euler_to_quat(roll, -TILT, 0.0)
    gate = {"id": 0, "centre": (9.0, 0.0, -3.0), "normal": (-1.0, 0.0, 0.0)}
    img = fake_sim.render_view(pos, quat, 640, 360, gates=(gate,))
    dets = _detect(img, quat=quat)
    assert dets and dets[0].gravity_aligned
    det = dets[0]
    # The detected quad (inner or outer) must put its tl corner nearest the
    # projected world-top-left corner of the matching square.
    idx = 1 if det.square == "inner" else 0
    world_quad = fake_sim._gate_quads(gate)[idx]     # [up-left, up-right, down-right, down-left]
    px = fake_sim._project(fake_sim.world_to_camera(pos, quat, world_quad), 640, 360)
    # Viewed against the +x normal from -x, world "lat" flips: up-left in
    # world-lat terms appears image-RIGHT here, so match by distance instead
    # of assuming: tl must be nearer the true top corners than bottom ones.
    tl = np.array(det.corners_px[0])
    d_top = min(np.linalg.norm(tl - px[0]), np.linalg.norm(tl - px[1]))
    d_bot = min(np.linalg.norm(tl - px[2]), np.linalg.norm(tl - px[3]))
    assert d_top < d_bot, "tl corner not on the gravity-up side"
    # And tl must be the LEFT of the two top corners in gravity terms.
    up = up_direction_in_image(quat)
    right = np.array([-up[1], up[0]])
    tr = np.array(det.corners_px[1])
    assert np.dot(tl, right) < np.dot(tr, right)


def test_detects_without_attitude_and_flags_it():
    pos = (0.0, 0.0, -2.0)
    quat = fake_sim._euler_to_quat(0.0, -TILT, 0.0)
    gate = {"id": 0, "centre": (10.0, 0.0, -2.0), "normal": (-1.0, 0.0, 0.0)}
    img = fake_sim.render_view(pos, quat, 640, 360, gates=(gate,))
    dets = _detect(img, quat=None)
    assert dets and not dets[0].gravity_aligned


# ---- clutter rejection ----------------------------------------------------------


def test_rejects_red_clutter():
    """Solid blobs, an open 'E' shape, and a pink sphere: no quad hole, no
    detection."""
    img = np.full((360, 640, 3), 18, dtype=np.uint8)
    red = (30, 30, 235)
    cv2.rectangle(img, (60, 80), (150, 170), red, -1)            # solid square
    cv2.rectangle(img, (400, 60), (420, 200), red, -1)           # E: spine
    for y in (60, 120, 180):
        cv2.rectangle(img, (400, y), (490, y + 20), red, -1)     # E: arms
    cv2.circle(img, (300, 280), 30, (180, 105, 255), -1)         # pink sphere
    dets = _detect(img)
    assert dets == [], f"clutter produced detections: {dets}"


def test_rejects_border_clipped_gate():
    # A gate partially out of frame must not produce corners.
    pos = (0.0, 0.0, -2.0)
    quat = fake_sim._euler_to_quat(0.0, -TILT, 0.55)   # yawed hard: gate at edge
    gate = {"id": 0, "centre": (6.0, 4.5, -2.0), "normal": (-1.0, 0.0, 0.0)}
    img = fake_sim.render_view(pos, quat, 640, 360, gates=(gate,))
    red = ((img[:, :, 2] > 180) & (img[:, :, 0] < 120)).sum()
    if red == 0:
        pytest.skip("gate fully out of frame in this geometry")
    for det in _detect(img, quat=quat):
        for u, v in det.corners_px:
            assert 2 <= u <= 637 and 2 <= v <= 357


# ---- latency --------------------------------------------------------------------


def test_latency_within_frame_budget():
    pos = (0.0, 0.0, -2.0)
    quat = fake_sim._euler_to_quat(0.0, -TILT, 0.0)
    img = fake_sim.render_view(pos, quat, 640, 360)   # full course in view
    det = GateDetector()
    state = VehicleState()
    times = []
    for i in range(30):
        t0 = time.perf_counter()
        det.process_frame(i, img, 0, state)
        times.append(time.perf_counter() - t0)
    median_ms = sorted(times)[len(times) // 2] * 1e3
    # The vision thread has a 33 ms frame period; stay well under it.
    assert median_ms < 25.0, f"median latency {median_ms:.1f} ms"


# ---- real-corpus regression (Phase 3 hard gate) ---------------------------------


def _corpus_case(corpus: str, stride: int):
    frames_dir = REPO_ROOT / "runs" / corpus
    if not frames_dir.is_dir():
        pytest.skip(f"{corpus} not present")
    labels = json.loads(LABELS.read_text())[corpus]
    det = GateDetector()
    summary = ep.run_corpus(det, frames_dir, stride=stride)
    vis = [f for f in summary["per_frame"]
           if ep.in_ranges(f["frame_id"], labels["visible"])]
    neg = [f for f in summary["per_frame"]
           if ep.in_ranges(f["frame_id"], labels["no_gate"])]
    return summary, vis, neg


def _strict_rate(vis):
    """Detected = a detection at the labelled gate's range (all labelled
    visible segments view gate 0 at ~10.8 m), so far-clutter detections
    cannot carry the metric."""
    hits = [f for f in vis if any(6.5 < d["range_m"] < 16.0 for d in f["detections"])]
    return len(hits) / len(vis) if vis else 0.0


@pytest.mark.parametrize("corpus,stride", [
    ("corpus_3391_pad", 1),
    ("corpus_3391_flight", 2),
    ("corpus_3391_pulses", 3),
])
def test_corpus_regression(corpus, stride):
    summary, vis, neg = _corpus_case(corpus, stride)
    assert len(vis) > 30, "labelled sample unexpectedly small"
    rate = _strict_rate(vis)
    assert rate >= 0.95, f"{corpus}: detection rate {rate:.3f} < 0.95"
    if neg:
        fp = sum(1 for f in neg if f["n"] > 0)
        assert fp / len(neg) < 0.01, f"{corpus}: FP rate {fp}/{len(neg)}"
    lat = summary["latency"]
    assert lat["p95_ms"] < 33.0, f"{corpus}: latency p95 {lat['p95_ms']:.1f} ms"
