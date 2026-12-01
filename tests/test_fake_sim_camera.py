"""fake_sim v3 projective camera (VQ2 Phase 1 gate).

The renderer's one job is to be geometrically exact, because it is the ground
truth every detector/PnP/estimator test scores against. Verified here:

  * analytic projection — a fronto-parallel gate at a known camera-frame pose
    lands on analytically computed pixels (validates intrinsics, the 20-deg
    camera tilt, and the world->body->camera chain in one shot);
  * the aperture is a real hole (even-odd fill);
  * render -> detect -> solvePnP round-trip recovers the gate's camera-frame
    position within a few percent of range from actual rendered pixels;
  * integration: the camera stream (frames sent twice) and the per-frame truth
    channel stay in sync by frame_id.
"""

from __future__ import annotations

import math
import socket
import struct
import subprocess
import sys
import time
from contextlib import closing
from pathlib import Path

import cv2
import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import fake_sim  # noqa: E402  (tools/fake_sim.py — imports its own deps)
from truthlink import TruthReceiver  # noqa: E402

W, H = 640, 360
FX, CX, CY = 320.0, 320.0, 180.0
TILT = math.radians(20.0)
OUTER_HALF = fake_sim.GATE_OUTER_M / 2.0


def _is_red(px) -> bool:
    b, g, r = int(px[0]), int(px[1]), int(px[2])
    return r > 180 and b < 120 and g < 120


# ---- analytic projection ---------------------------------------------------


def _level_camera_pose():
    """Body pitched 20 deg nose-DOWN cancels the camera's 20-deg up-tilt, so the
    camera boresight runs level along world +x (yaw 0)."""
    quat = fake_sim._euler_to_quat(0.0, -TILT, 0.0)
    pos = (0.0, 0.0, -5.0)
    return pos, quat


def test_world_to_camera_boresight():
    pos, quat = _level_camera_pose()
    pc = fake_sim.world_to_camera(pos, quat, np.array([[10.0, 0.0, -5.0]]))[0]
    assert pc == pytest.approx((0.0, 0.0, 10.0), abs=1e-6), \
        f"point on the level boresight must be (0,0,10) in camera frame: {pc}"


def test_gate_projects_to_analytic_pixels():
    pos, quat = _level_camera_pose()
    dist = 10.0
    gate = {"id": 0, "centre": (dist, 0.0, -5.0), "normal": (1.0, 0.0, 0.0)}
    img = fake_sim.render_view(pos, quat, W, H, gates=(gate,))

    # Fronto-parallel square at z=10: outer corners at +-1.36 m project to
    # +-(320 * 1.36 / 10) = +-43.52 px around the principal point.
    half_px = FX * OUTER_HALF / dist
    ring_px = FX * (fake_sim.GATE_INNER_M / 2.0 + OUTER_HALF) / 2.0 / dist

    # Mid-ring pixels on all four sides must be red.
    for du, dv in ((ring_px, 0), (-ring_px, 0), (0, ring_px), (0, -ring_px)):
        px = img[int(round(CY + dv)), int(round(CX + du))]
        assert _is_red(px), f"expected red ring at offset ({du:.0f},{dv:.0f}): {px}"
    # The aperture centre must NOT be red (it is a hole, not a fill).
    assert not _is_red(img[int(CY), int(CX)]), "aperture centre must be see-through"
    # Just outside the outer edge must not be red.
    out_px = int(round(CX + half_px + 8))
    assert not _is_red(img[int(CY), out_px]), "red outside the outer boundary"
    # The outer edge must sit where the analytic projection says: red just
    # inside, not red just outside (1.5 px tolerance band skipped for AA).
    inside = img[int(CY), int(round(CX + half_px - 3))]
    assert _is_red(inside), f"outer edge misplaced (no red just inside): {inside}"


def test_gate_behind_camera_not_drawn():
    pos, quat = _level_camera_pose()
    gate = {"id": 0, "centre": (-10.0, 0.0, -5.0), "normal": (1.0, 0.0, 0.0)}
    img = fake_sim.render_view(pos, quat, W, H, gates=(gate,))
    red = ((img[:, :, 2] > 180) & (img[:, :, 0] < 120)).sum()
    assert red == 0, f"gate behind the camera must not be drawn ({red} red px)"


# ---- render -> detect -> PnP round-trip ------------------------------------


def _detect_outer_quad(img: np.ndarray) -> np.ndarray:
    """Minimal test-local detector: red mask -> largest external contour ->
    quad corners refined to sub-pixel. Returns 4x2 float32, ordered
    tl, tr, br, bl in image space."""
    mask = ((img[:, :, 2] > 180) & (img[:, :, 0] < 120) & (img[:, :, 1] < 120)) \
        .astype(np.uint8) * 255
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    assert contours, "no red contour found"
    contour = max(contours, key=cv2.contourArea)
    hull = cv2.convexHull(contour)
    quad = None
    for eps_frac in (0.01, 0.02, 0.04, 0.08):
        approx = cv2.approxPolyDP(hull, eps_frac * cv2.arcLength(hull, True), True)
        if len(approx) == 4:
            quad = approx.reshape(4, 2).astype(np.float32)
            break
    assert quad is not None, f"outer boundary did not fit a quad: {len(hull)} pts"
    gray = img[:, :, 2].astype(np.float32)
    quad = cv2.cornerSubPix(
        gray.astype(np.uint8), quad.copy(), (5, 5), (-1, -1),
        (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01),
    )
    # Order tl, tr, br, bl.
    s = quad.sum(axis=1)
    d = np.diff(quad, axis=1).ravel()  # v - u
    return np.array([
        quad[np.argmin(s)], quad[np.argmin(d)], quad[np.argmax(s)], quad[np.argmax(d)],
    ], dtype=np.float32)


def test_render_detect_pnp_round_trip():
    """The Phase 1 gate: pose -> render -> corner detection -> solvePnP must
    close on the renderer's own ground truth within a few percent of range."""
    # Off-axis, yawed viewing geometry (nothing fronto-parallel about it).
    pos = (0.0, 1.0, -2.5)
    quat = fake_sim._euler_to_quat(0.0, -TILT + 0.03, 0.28)
    gate = {"id": 0, "centre": (11.0, 4.0, -2.0), "normal": (-1.0, 0.0, 0.0)}
    img = fake_sim.render_view(pos, quat, W, H, gates=(gate,))

    corners_px = _detect_outer_quad(img)

    h = OUTER_HALF
    # Gate-local frame: X = +e (image right at this geometry), Y = +d (down),
    # origin at the centre; ordered tl, tr, br, bl to match the detector.
    obj = np.array([
        [-h, -h, 0.0], [h, -h, 0.0], [h, h, 0.0], [-h, h, 0.0],
    ], dtype=np.float32)
    k = np.array([[FX, 0, CX], [0, FX, CY], [0, 0, 1]], dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, corners_px, k, None,
                                  flags=cv2.SOLVEPNP_IPPE)
    assert ok, "solvePnP failed"

    truth_cam = fake_sim.world_to_camera(pos, quat, np.array([gate["centre"]]))[0]
    rng = float(np.linalg.norm(truth_cam))
    err = float(np.linalg.norm(tvec.ravel() - truth_cam))
    assert rng > 8.0, f"test geometry degenerate: range {rng:.2f}"
    assert err < 0.04 * rng, (
        f"PnP did not close: recovered {tvec.ravel()}, truth {truth_cam}, "
        f"error {err:.3f} m at {rng:.1f} m range"
    )


# ---- camera stream + frame truth integration --------------------------------


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_camera_stream_and_frame_truth_sync():
    """fake_sim --camera streams 640x360 JPEG chunks, every frame twice, and
    publishes per-frame ground truth keyed by frame_id on the truth channel."""
    mav_port = _free_port()
    cam_port = _free_port()
    truth_port = _free_port()

    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as cam_sock:
        cam_sock.bind(("127.0.0.1", cam_port))
        cam_sock.settimeout(1.0)
        proc = subprocess.Popen(
            [sys.executable, str(REPO_ROOT / "tools" / "fake_sim.py"), "--quiet",
             "--camera",
             "--udp-url", f"udpout:127.0.0.1:{mav_port}",
             "--camera-port", str(cam_port),
             "--truth-port", str(truth_port)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=str(REPO_ROOT),
        )
        try:
            with TruthReceiver(truth_port) as truth:
                seen: dict[int, int] = {}
                deadline = time.monotonic() + 6.0
                while time.monotonic() < deadline and len(seen) < 8:
                    try:
                        data, _ = cam_sock.recvfrom(65535)
                    except (TimeoutError, OSError):
                        continue
                    frame_id, _idx, _total, _flen, _plen, _tns = struct.unpack(
                        "<IHHIIQ", data[:24])
                    seen[frame_id] = seen.get(frame_id, 0) + 1
                assert seen, "no camera packets received"
                # Every frame transmitted twice (chunk counts are per-packet;
                # single-chunk frames arrive exactly 2x).
                full = [c for c in seen.values() if c >= 2]
                assert len(full) >= len(seen) // 2, f"duplicate transmission missing: {seen}"
                # Per-frame truth exists for received frame ids.
                matched = 0
                for fid in list(seen)[:8]:
                    if truth.frame(fid) is not None:
                        matched += 1
                assert matched >= 1, "no frame truth matched received frame_ids"
                gates_msg = truth.wait_gates()
                assert len(gates_msg["gates"]) == 8
                assert gates_msg["outer_m"] == pytest.approx(2.72)
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=1.0)
