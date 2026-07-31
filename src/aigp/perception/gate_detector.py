"""Classical gate detection + PnP (VQ2 Phase 3).

Pipeline per frame: red HSV mask -> morphological close -> contour hierarchy ->
HOLE contours only -> convex quad fit -> sub-pixel corner refinement -> gravity-
ordered corners -> solvePnP (IPPE) against the known inner square -> relative
pose + confidence.

Two complementary quad sources per red connected component, each with its own
blind spot, deduplicated by centre proximity (higher confidence wins):

  * INNER path — the aperture as a *hole* in the red mask, fit against the
    assumed 1.5 m inner square. Immune to anything glued onto the outside of
    the frame (gate 0 carries an "AI-GP" banner attached to its top, which
    merges with the outer contour), and rejects the corpus red clutter (the
    "E" signage, station markers, pink spheres) for free because none of it
    encloses a quad-shaped hole. Its blind spot is LOOK-THROUGH: on a course
    the next gate is visible through the current aperture and its ring bites
    into (or carves up) the hole — the nominal racing view.
  * OUTER path — the ring's external boundary against the assumed 2.72 m
    outer square. Immune to look-through (the far gate lies strictly inside
    the aperture in image space); poisoned by red attached outside, which the
    ring-consistency check (aperture concentric at ~0.55 scale) rejects.

Every detection is tagged with the `square` it used so the Phase 4 estimator
can treat the two range scales separately if the assumed inner/outer sizes
turn out inconsistent. Absolute scale is UNVERIFIED on 3391
(docs/sim_findings2.md §8.4); Phase 4's dead-reckoned scale check owns it.

Frames and conventions:
  * camera frame: x right, y down, z forward (boresight); the camera is tilted
    20 deg UP from the body x axis, same origin as the body.
  * intrinsics are the ASSUMED VQ1-spec values (fx=fy=320, cx=320, cy=180 at
    640x360, no distortion), scaled by the actual frame size.
  * gate frame (object points): origin at the aperture centre, X gravity-right,
    Y gravity-down, Z = X x Y pointing *through* the gate away from the camera.
    Corners are ordered tl, tr, br, bl relative to GRAVITY-up (projected into
    the image via the attitude estimate), which resolves the square's 4-fold
    rotational ambiguity; without a converged attitude the image-up fallback is
    used and the detection is flagged `gravity_aligned=False` (fine within
    +-45 deg of camera roll).

Runs on the vision thread (~30 Hz); budget is well under the 33 ms frame
period and measured by tools/eval_perception.py.
"""

from __future__ import annotations

import logging
import math
from dataclasses import dataclass
from typing import Any, Protocol

import cv2
import numpy as np

from aigp.state.vehicle_state import VehicleState

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]  # w, x, y, z

# Assumed VQ1-spec intrinsics at the native 640x360 (unverified on 3391).
BASE_W, BASE_H = 640, 360
FX = FY = 320.0
CX, CY = 320.0, 180.0
CAM_TILT_RAD = math.radians(20.0)


def _cam_from_body() -> np.ndarray:
    t = CAM_TILT_RAD
    return np.array(
        [
            [0.0, 1.0, 0.0],  # cam x = body y (right)
            [math.sin(t), 0.0, math.cos(t)],  # cam y = "down", tilted with camera
            [math.cos(t), 0.0, -math.sin(t)],  # cam z = boresight, 20 deg up
        ]
    )


R_CAMERA_FROM_BODY = _cam_from_body()


def camera_vec_to_body(v: Vec3) -> Vec3:
    x, y, z = R_CAMERA_FROM_BODY.T @ np.asarray(v, dtype=float)
    return (float(x), float(y), float(z))


def body_vec_to_camera(v: Vec3) -> Vec3:
    x, y, z = R_CAMERA_FROM_BODY @ np.asarray(v, dtype=float)
    return (float(x), float(y), float(z))


def pixel_ray(u: float, v: float, w: int = BASE_W, h: int = BASE_H) -> Vec3:
    """Unit bearing ray in the camera frame through pixel (u, v)."""
    sx, sy = w / BASE_W, h / BASE_H
    r = np.array([(u - CX * sx) / (FX * sx), (v - CY * sy) / (FY * sy), 1.0])
    r /= np.linalg.norm(r)
    return (float(r[0]), float(r[1]), float(r[2]))


def _rot_matrix(q: Quat) -> np.ndarray:
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _rot_to_quat(r: np.ndarray) -> Quat:
    t = float(np.trace(r))
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return (0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s)
    i = int(np.argmax(np.diag(r)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(max(1e-12, 1.0 + r[i, i] - r[j, j] - r[k, k])) * 2
    q = [0.0, 0.0, 0.0, 0.0]
    q[0] = (r[k, j] - r[j, k]) / s
    q[i + 1] = 0.25 * s
    q[j + 1] = (r[j, i] + r[i, j]) / s
    q[k + 1] = (r[k, i] + r[i, k]) / s
    return (q[0], q[1], q[2], q[3])


def up_direction_in_image(quat: Quat) -> tuple[float, float] | None:
    """World-up projected into image coords (u, v) as a unit direction, or None
    when the camera looks nearly straight along gravity (degenerate)."""
    up_body = _rot_matrix(quat).T @ np.array([0.0, 0.0, -1.0])  # NED up -> body
    up_cam = R_CAMERA_FROM_BODY @ up_body
    n = math.hypot(float(up_cam[0]), float(up_cam[1]))
    if n < 0.2:
        return None
    return (float(up_cam[0]) / n, float(up_cam[1]) / n)


@dataclass(frozen=True)
class GateDetection:
    """One detected gate aperture in one frame.

    All geometry is in the CAMERA frame (x right, y down, z forward); use
    `camera_vec_to_body` / `R_CAMERA_FROM_BODY` to move into the body frame.
    `position_camera` is the aperture centre; `normal_camera` points through
    the gate away from the camera; `quat_gate_camera` rotates gate-frame
    vectors into the camera frame. Range scale is only as true as the assumed
    `gate_side_m` (1.5 m inner aperture, unverified on 3391).
    """

    corners_px: tuple[
        tuple[float, float], tuple[float, float], tuple[float, float], tuple[float, float]
    ]  # tl, tr, br, bl
    centre_px: tuple[float, float]
    position_camera: Vec3  # aperture centre [m]
    quat_gate_camera: Quat  # gate frame -> camera frame (w, x, y, z)
    normal_camera: Vec3  # unit, through the gate (away from camera)
    side_px: float  # mean apparent side length of the fitted square
    range_m: float  # |position_camera|
    reproj_err_px: float  # RMS reprojection error of the chosen solution
    confidence: float  # heuristic 0-1 ranking (not a probability)
    square: str  # "inner" (1.5 m aperture) or "outer" (2.72 m)
    gravity_aligned: bool  # corner order used the attitude estimate
    frame_id: int
    sim_time_ns: int


class AttitudeSource(Protocol):
    """Anything providing attitude from VehicleState snapshots (duck-typed to
    `aigp.estimation.AttitudeFilter`; kept structural so perception does not
    import estimation)."""

    def update(self, vehicle_state: VehicleState) -> Any | None: ...


class GateDetector:
    """Classical inner-aperture gate detector. Constructor takes the
    `[perception]` dict; every knob has a code default so an empty section
    works (house style). Pass the pipeline's `AttitudeFilter` (or any
    `AttitudeSource`) to enable gravity-aligned corner ordering — there is no
    internal default because building one silently would need `[estimation]`'s
    measured gyro_signs, and a wrongly-signed filter is worse than none."""

    def __init__(
        self, params: dict | None = None, *, attitude: AttitudeSource | None = None
    ) -> None:
        p = dict(params or {})
        self.gate_side_m = float(p.get("gate_side_m", 1.5))  # inner aperture
        self.gate_outer_m = float(p.get("gate_outer_m", 2.72))  # outer boundary
        # Outer-path ring consistency: aperture-to-outer apparent-side ratio
        # window around the assumed 1.5/2.72 = 0.55, and max concentricity
        # offset as a fraction of the outer side.
        self.ring_ratio_lo = float(p.get("ring_ratio_lo", 0.30))
        self.ring_ratio_hi = float(p.get("ring_ratio_hi", 0.75))
        self.ring_centre_tol = float(p.get("ring_centre_tol", 0.20))
        # Segmentation is red-DOMINANCE based (R - max(G, B)), not HSV: the
        # real gates' glow core washes toward pink/white where saturation
        # collapses and an HSV mask shatters the ring (measured on the pad
        # corpus). red_min keeps dark-red floor reflections out.
        self.dom_min = int(p.get("dom_min", 30))
        self.red_min = int(p.get("red_min", 100))
        self.min_area_px = float(p.get("min_area_px", 60.0))
        self.min_side_px = float(p.get("min_side_px", 8.0))
        self.max_aspect = float(p.get("max_aspect", 2.8))
        # Hole area / fitted quad area. Not too tight: a look-through gate
        # bites area out of the hole (see _fit_quad) without invalidating it.
        self.min_fill = float(p.get("min_fill", 0.70))
        self.min_ring_ratio = float(p.get("min_ring_ratio", 1.2))  # ring area / hole area
        self.refine = str(p.get("refine", "gradient"))  # gradient | subpix | net | none
        # refine = "net": learned corner-heatmap refinement (sim_findings2
        # §13.11) — ONNX model trained by tools/train_corner_net.py on
        # classical-confident crops. onnxruntime is imported lazily on first
        # use; if the model file or runtime is missing, refinement falls back
        # to "gradient" with a one-time warning.
        self.corner_net_path = str(p.get("corner_net_path", "models/corner_net/corner_net.onnx"))
        self.net_crop_margin = float(p.get("net_crop_margin", 0.45))  # match dataset builder
        self.net_fallback_frac = float(p.get("net_fallback_frac", 0.30))
        # Hybrid dispatch: the net engages ONLY below this apparent side —
        # measured (2026-07-31 eval): on large quads the classical gradient
        # refinement is already sub-0.2 px and the net made synthetic pose
        # error WORSE (p50 1.7 % → 4.6 %); the net's win is the small-quad
        # regime where the gradient refiner's window collapses.
        self.net_max_side_px = float(p.get("net_max_side_px", 40.0))
        self._net_session = None
        self._net_failed = False
        if self.refine == "net":
            self._net_init()  # eager: the ~2 s session+first-inference warmup
            # must land at construction (bringup), never on the vision thread.
        self.grad_min = float(p.get("grad_min", 15.0))  # min edge gradient (dominance units)
        # Reprojection quality is judged relative to apparent size: a 3 px
        # residual on a 130 px aperture is better corner accuracy than 1 px
        # on a 12 px one. Scale is the fraction-of-side at which confidence
        # drops by 1/e; ~2 px residuals are normal on the real JPEG/glow
        # corpus, so this is looser than synthetic accuracy would suggest.
        self.reproj_frac_scale = float(p.get("reproj_frac_scale", 0.04))
        # Inner-path structural check: outward rays from the aperture quad
        # must hit red mask — overall, and on EVERY edge. A real aperture
        # leaks through localized decoration gaps (letters, checkers), which
        # dents one edge's score but rarely empties it; an open clutter
        # concavity (the "E" signage notches, hull-chord phantom holes) has
        # an entire side with nothing outside it.
        self.min_ring_coverage = float(p.get("min_ring_coverage", 0.70))
        self.min_edge_coverage = float(p.get("min_edge_coverage", 0.15))
        self.side_full_px = float(p.get("side_full_px", 32.0))
        self.min_confidence = float(p.get("min_confidence", 0.10))
        self.max_detections = int(p.get("max_detections", 4))
        self.border_margin_px = float(p.get("border_margin_px", 2.0))
        # Latency guard: only the largest components are examined (cluttered
        # aisle overviews contain dozens of tiny red blobs).
        self.max_components = int(p.get("max_components", 8))
        self._attitude = attitude

    # ---- Perception protocol -------------------------------------------------

    def process_frame(
        self, frame_id: int, image: np.ndarray, sim_time_ns: int, state: VehicleState
    ) -> list[GateDetection]:
        if image is None or image.ndim != 3 or image.shape[2] != 3:
            return []
        up = None
        if self._attitude is not None:
            est = self._attitude.update(state)
            if est is not None and getattr(est, "converged", False):
                up = up_direction_in_image(est.quat)
        return self._detect(image, up, frame_id, sim_time_ns)

    # ---- detection core ------------------------------------------------------

    def _red_mask(self, image: np.ndarray) -> np.ndarray:
        bgr = image.astype(np.int16)
        dom = bgr[:, :, 2] - np.maximum(bgr[:, :, 0], bgr[:, :, 1])
        mask = ((dom > self.dom_min) & (bgr[:, :, 2] >= self.red_min)).astype(np.uint8) * 255
        # Close AA/JPEG pinholes in the ring without eroding thin distant rings
        # (no opening: a far gate's ring is only a few px wide).
        return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

    def _interior_holes(self, mask: np.ndarray, ext: np.ndarray) -> list[np.ndarray]:
        """Aperture candidates of one red component: dark regions inside the
        component's convex hull.

        Deliberately NOT the topological holes of the mask — the real gates'
        bars carry dark decorations ("AI-GP" lettering, checker bands) that
        flicker open under JPEG noise, and the ribbon can occlude part of the
        ring, so strict enclosure comes and goes frame to frame (measured on
        the pad corpus: ~40 % of frames lost the hole). The hull bounds the
        dark region even when the ring leaks; thin leak strips and appendages
        are stripped by a scale-adaptive opening."""
        x, y, w, h = cv2.boundingRect(ext)
        if w < 6 or h < 6:
            return []
        hull = (cv2.convexHull(ext).reshape(-1, 2) - np.array([x, y])).astype(np.int32)
        canvas = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(canvas, hull, 255)
        interior = canvas & ~mask[y : y + h, x : x + w]
        # 4-connectivity: a 1-px diagonal channel must not merge regions.
        n, labels, stats, _ = cv2.connectedComponentsWithStats(interior, connectivity=4)
        out = []
        for lab in range(1, n):
            area = float(stats[lab, cv2.CC_STAT_AREA])
            if area < self.min_area_px:
                continue
            blob = (labels == lab).astype(np.uint8) * 255
            # Multi-scale opening variants, least-processed first: the raw
            # region when the aperture is clean, heavier openings to shear
            # off leak strips/appendages of increasing thickness. _detect
            # stops at the first variant that yields a valid candidate.
            variants: list[np.ndarray] = []
            seen_areas: list[float] = []
            for scale in (0.0, 0.15, 0.30):
                k = int(round(scale * math.sqrt(area)))
                b = (
                    blob
                    if k < 3
                    else cv2.morphologyEx(blob, cv2.MORPH_OPEN, np.ones((k, k), np.uint8))
                )
                cs, _ = cv2.findContours(b, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                if not cs:
                    continue
                c = max(cs, key=cv2.contourArea)
                a = cv2.contourArea(c)
                if a < self.min_area_px or any(abs(a - s) < 1e-6 for s in seen_areas):
                    continue
                seen_areas.append(a)
                variants.append(c + np.array([x, y]))
            if variants:
                out.append(variants)
        # Largest few regions only — cluttered views spawn many small ones.
        out.sort(key=lambda vs: -cv2.contourArea(vs[0]))
        return out[:4]

    def _detect(
        self, image: np.ndarray, up: tuple[float, float] | None, frame_id: int, sim_time_ns: int
    ) -> list[GateDetection]:
        h, w = image.shape[:2]
        mask = self._red_mask(image)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        # Red-dominance map for gradient-based edge refinement: robust to the
        # glow bloom, which shifts any threshold-based edge inward.
        dom = None
        if self.refine != "none":
            bgr = image.astype(np.int16)
            dom = np.clip(bgr[:, :, 2] - np.maximum(bgr[:, :, 0], bgr[:, :, 1]), 0, 255).astype(
                np.float32
            )

        by_area = sorted(contours, key=cv2.contourArea, reverse=True)
        candidates: list[GateDetection] = []
        for ext in by_area[: self.max_components]:
            ring_area = cv2.contourArea(ext)
            if ring_area < self.min_ring_ratio * self.min_area_px:
                break
            hole_variant_lists = self._interior_holes(mask, ext)
            holes = [vs[0] for vs in hole_variant_lists]
            # Inner path: each hull-interior dark region against the known
            # aperture square (first variant that fits wins). Clean unless a
            # look-through gate bites the hole (see _fit_quad / the outer
            # path below).
            for variants in hole_variant_lists:
                for hole in variants:
                    area = cv2.contourArea(hole)
                    if area < self.min_area_px or ring_area < self.min_ring_ratio * area:
                        continue
                    det = self._candidate(
                        hole,
                        area,
                        dom,
                        image,
                        mask,
                        up,
                        "inner",
                        +1.0,
                        (w, h),
                        frame_id,
                        sim_time_ns,
                    )
                    if det is not None:
                        candidates.append(det)
                        break
            # Outer path: the ring's external boundary against the outer
            # square. Immune to look-through (the far gate lies strictly
            # inside the aperture in image space), poisoned by anything red
            # attached outside (gate 0's banner) — the ring-consistency check
            # rejects those merged shapes.
            outer_quad = self._fit_quad(ext)
            if outer_quad is not None and self._ring_consistent(outer_quad, holes):
                det = self._candidate(
                    ext,
                    ring_area,
                    dom,
                    image,
                    mask,
                    up,
                    "outer",
                    -1.0,
                    (w, h),
                    frame_id,
                    sim_time_ns,
                    quad=outer_quad,
                )
                if det is not None:
                    candidates.append(det)

        # De-duplicate inner/outer views of the same gate: keep the more
        # confident detection among candidates whose centres nearly coincide.
        candidates.sort(key=lambda d: -d.confidence)
        out: list[GateDetection] = []
        for det in candidates:
            if any(
                math.hypot(det.centre_px[0] - k.centre_px[0], det.centre_px[1] - k.centre_px[1])
                < 0.5 * max(det.side_px, k.side_px)
                for k in out
            ):
                continue
            out.append(det)
        return out[: self.max_detections]

    def _candidate(
        self,
        contour: np.ndarray,
        area: float,
        dom: np.ndarray | None,
        image: np.ndarray,
        mask: np.ndarray,
        up: tuple[float, float] | None,
        square: str,
        outward_sign: float,
        size: tuple[int, int],
        frame_id: int,
        sim_time_ns: int,
        quad: np.ndarray | None = None,
    ) -> GateDetection | None:
        w, h = size
        if quad is None:
            quad = self._fit_quad(contour)
        if quad is None:
            return None
        fill = area / max(cv2.contourArea(quad.astype(np.int32)), 1.0)
        if fill < self.min_fill:
            return None
        sides = np.linalg.norm(quad - np.roll(quad, -1, axis=0), axis=1)
        if sides.min() < 1e-6 or sides.max() / sides.min() > self.max_aspect:
            return None
        side_px = float(sides.mean())
        if side_px < self.min_side_px:
            return None
        m = self.border_margin_px
        if (
            quad[:, 0].min() < m
            or quad[:, 1].min() < m
            or quad[:, 0].max() > w - 1 - m
            or quad[:, 1].max() > h - 1 - m
        ):
            return None  # clipped: corners are not the true square
        raw_quad = quad
        if dom is not None:
            quad = self._refine_corners(dom, image, quad, outward_sign)
        if square == "inner":
            cov, cov_min_edge = self._ring_coverage(mask, quad)
            if cov < self.min_ring_coverage or cov_min_edge < self.min_edge_coverage:
                return None
        det = self._solve_pose(quad, up, side_px, fill, square, (w, h), frame_id, sim_time_ns)
        # Refinement occasionally lands an edge on clutter; if the refined
        # corners reproject poorly, the raw fit may be the better square.
        if quad is not raw_quad and (det is None or det.reproj_err_px > 0.02 * max(side_px, 1.0)):
            alt = self._solve_pose(
                raw_quad, up, side_px, fill, square, (w, h), frame_id, sim_time_ns
            )
            if alt is not None and (det is None or alt.reproj_err_px < det.reproj_err_px):
                det = alt
        if det is None or det.confidence < self.min_confidence:
            return None
        return det

    @staticmethod
    def _ring_coverage(mask: np.ndarray, quad: np.ndarray) -> tuple[float, float]:
        """(overall, weakest-edge) fraction of outward rays hitting red mask.

        Rays step from just outside each edge to ~a quarter side out, so dark
        decoration bands on the ring's face (checkers, lettering) are looked
        past; a ray over an open side (clutter concavity, hull-chord phantom
        hole) finds nothing at any depth."""
        h, w = mask.shape
        centre = quad.mean(axis=0)
        side = float(np.linalg.norm(quad - np.roll(quad, -1, axis=0), axis=1).mean())
        # Reach past the ring (thickness ~0.4 side beyond the aperture): a
        # fully dark bar face still has red beyond it (banner, glow), while
        # an open clutter side has background at every depth.
        depths = np.linspace(max(2.0, 0.04 * side), max(5.0, 0.50 * side), 5)
        ts = np.linspace(0.15, 0.85, 5)
        per_edge = []
        for e in range(4):
            c0, c1 = quad[e], quad[(e + 1) % 4]
            d = c1 - c0
            n = np.array([-d[1], d[0]])
            n_len = np.linalg.norm(n)
            if n_len < 1e-6:
                continue
            n = n / n_len
            if np.dot(n, (c0 + c1) / 2 - centre) < 0:
                n = -n
            base = c0[None, :] + ts[:, None] * d[None, :]
            p = base[:, None, :] + depths[None, :, None] * n[None, None, :]
            x = np.clip(np.rint(p[..., 0]).astype(int), 0, w - 1)
            y = np.clip(np.rint(p[..., 1]).astype(int), 0, h - 1)
            per_edge.append(float((mask[y, x] > 0).any(axis=1).mean()))
        if not per_edge:
            return 0.0, 0.0
        return float(np.mean(per_edge)), float(min(per_edge))

    def _ring_consistent(self, outer_quad: np.ndarray, holes: list[np.ndarray]) -> bool:
        """A true gate ring has its aperture roughly concentric with the outer
        boundary at ~inner/outer scale; a banner-merged shape does not."""
        if not holes:
            return False
        hole = max(holes, key=cv2.contourArea)
        hull = cv2.convexHull(hole).reshape(-1, 2).astype(np.float64)
        if cv2.contourArea(hull.astype(np.float32)) < self.min_area_px:
            return False
        outer_side = float(
            np.linalg.norm(outer_quad - np.roll(outer_quad, -1, axis=0), axis=1).mean()
        )
        hole_side = math.sqrt(max(cv2.contourArea(hull.astype(np.float32)), 1.0))
        ratio = hole_side / max(outer_side, 1.0)
        if not (self.ring_ratio_lo <= ratio <= self.ring_ratio_hi):
            return False
        offset = np.linalg.norm(hull.mean(axis=0) - outer_quad.mean(axis=0))
        return offset <= self.ring_centre_tol * outer_side

    @staticmethod
    def _fit_quad(contour: np.ndarray) -> np.ndarray | None:
        """Convex quad fit that survives a bitten corner.

        On a course, the NEXT gate is often visible through the current
        aperture; where its ring overlaps the hole boundary it eats a chunk
        out of the hole (painter's order), and a plain 4-vertex polygon fit
        lands a corner on the bite. The hull polygon then has >4 vertices:
        take its 4 longest edges (the true aperture edges) and re-intersect
        them, which extrapolates the eaten corner back."""
        hull = cv2.convexHull(contour)
        peri = cv2.arcLength(hull, True)
        for eps_frac in (0.02, 0.04):
            approx = cv2.approxPolyDP(hull, eps_frac * peri, True)
            if len(approx) == 4 and cv2.isContourConvex(approx):
                return approx.reshape(4, 2).astype(np.float64)
        poly = cv2.approxPolyDP(hull, 0.01 * peri, True).reshape(-1, 2).astype(np.float64)
        n = len(poly)
        if not 5 <= n <= 10:
            return None
        lengths = np.linalg.norm(np.roll(poly, -1, axis=0) - poly, axis=1)
        keep = sorted(np.argsort(lengths)[-4:])  # cyclic order preserved
        corners = []
        for a, b in zip(keep, keep[1:] + [keep[0]], strict=False):
            p1, d1 = poly[a], poly[(a + 1) % n] - poly[a]
            p2, d2 = poly[b], poly[(b + 1) % n] - poly[b]
            cross = d1[0] * d2[1] - d1[1] * d2[0]
            if abs(cross) < 1e-9:
                return None
            t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / cross
            corners.append(p1 + t * d1)
        quad = np.array(corners)
        v = np.roll(quad, -1, axis=0) - quad
        crosses = v[:, 0] * np.roll(v, -1, axis=0)[:, 1] - v[:, 1] * np.roll(v, -1, axis=0)[:, 0]
        if not ((crosses > 0).all() or (crosses < 0).all()):
            return None
        # Bound the extrapolation: a wild intersection means the 4 kept edges
        # were not the aperture's sides.
        if cv2.contourArea(quad.astype(np.float32)) > 1.6 * cv2.contourArea(hull):
            return None
        return quad

    def _refine_corners(
        self, dom: np.ndarray, image: np.ndarray, quad: np.ndarray, outward_sign: float
    ) -> np.ndarray:
        if self.refine == "subpix":
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            pts = quad.astype(np.float32).reshape(-1, 1, 2)
            cv2.cornerSubPix(
                gray,
                pts,
                (4, 4),
                (-1, -1),
                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.03),
            )
            return pts.reshape(4, 2).astype(np.float64)
        if self.refine == "net" and not self._net_failed:
            side = float(np.linalg.norm(quad - np.roll(quad, -1, axis=0), axis=1).mean())
            if side < self.net_max_side_px:
                out = self._refine_net(image, quad)
                if out is not None:
                    return out
        return self._refine_gradient(dom, quad, outward_sign)

    def _net_init(self) -> None:
        try:
            import onnxruntime  # noqa: PLC0415 — optional flight dep

            self._net_session = onnxruntime.InferenceSession(
                self.corner_net_path, providers=["CPUExecutionProvider"]
            )
            self._net_session.run(
                None, {"crop": np.zeros((1, 3, 96, 96), np.float32)}
            )  # warmup inference
        except Exception as exc:  # missing wheel or model file
            self._net_failed = True
            self._net_session = None
            logging.getLogger(__name__).warning(
                "corner net unavailable (%s) — falling back to gradient", exc
            )

    def _refine_net(self, image: np.ndarray, quad: np.ndarray) -> np.ndarray | None:
        """Learned corner refinement: crop around the raw quad exactly like
        tools/build_corner_dataset.py, run the ONNX heatmap net, decode the 4
        peaks, greedy-match them back to the raw quad's vertex order. Returns
        None (→ gradient fallback) when the runtime/model is unavailable or
        the peaks disagree with the raw fit by more than net_fallback_frac of
        the apparent side — the downstream reprojection check (process path)
        additionally guards against a confidently wrong refinement."""
        if self._net_session is None:
            self._net_init()
            if self._net_session is None:
                return None
        crop_n = 96
        xs, ys = quad[:, 0], quad[:, 1]
        w_box, h_box = xs.max() - xs.min(), ys.max() - ys.min()
        half = 0.5 * max(w_box, h_box) * (1.0 + 2.0 * self.net_crop_margin)
        if half < 4.0:
            return None
        cx, cy = 0.5 * (xs.max() + xs.min()), 0.5 * (ys.max() + ys.min())
        x0, y0 = int(round(cx - half)), int(round(cy - half))
        x1, y1 = int(round(cx + half)), int(round(cy + half))
        pl, pt = max(0, -x0), max(0, -y0)
        pr = max(0, x1 - image.shape[1])
        pb = max(0, y1 - image.shape[0])
        crop = image[max(0, y0) : min(y1, image.shape[0]), max(0, x0) : min(x1, image.shape[1])]
        if crop.size == 0:
            return None
        if pl or pt or pr or pb:
            crop = cv2.copyMakeBorder(crop, pt, pb, pl, pr, cv2.BORDER_CONSTANT, value=(0, 0, 0))
        scale = crop_n / crop.shape[0]
        crop = cv2.resize(crop, (crop_n, crop_n), interpolation=cv2.INTER_AREA)
        x = (crop.transpose(2, 0, 1)[None].astype(np.float32)) / 255.0
        hm = self._net_session.run(None, {"crop": x})[0][0, 0]
        hm = 1.0 / (1.0 + np.exp(-hm))
        # Top-4 peaks with 5x5 suppression + 3x3 weighted sub-pixel centroid.
        peaks = []
        h = hm.copy()
        for _ in range(4):
            idx = int(np.argmax(h))
            py, px = divmod(idx, h.shape[1])
            yy0, yy1 = max(0, py - 1), min(h.shape[0], py + 2)
            xx0, xx1 = max(0, px - 1), min(h.shape[1], px + 2)
            win = hm[yy0:yy1, xx0:xx1]
            gy, gx = np.mgrid[yy0:yy1, xx0:xx1]
            tot = win.sum()
            if tot <= 0:
                return None
            peaks.append(((gx * win).sum() / tot, (gy * win).sum() / tot))
            h[max(0, py - 2) : py + 3, max(0, px - 2) : px + 3] = -1.0
        pts = np.array(peaks, np.float64) * (2.0 / scale)  # heat(48)→crop(96)→image px
        pts[:, 0] += x0
        pts[:, 1] += y0
        # Greedy-match to the raw quad's vertex order; reject wild peaks.
        side = float(np.linalg.norm(quad - np.roll(quad, -1, axis=0), axis=1).mean())
        tol = self.net_fallback_frac * max(side, 8.0)
        out = np.empty_like(quad)
        used: set[int] = set()
        for k in range(4):
            best, bi = 1e18, -1
            for i in range(4):
                if i in used:
                    continue
                d = float(np.hypot(*(pts[i] - quad[k])))
                if d < best:
                    best, bi = d, i
            if best > tol:
                return None
            used.add(bi)
            out[k] = pts[bi]
        return out

    def _refine_gradient(
        self, dom: np.ndarray, quad: np.ndarray, outward_sign: float
    ) -> np.ndarray:
        """Snap each quad edge to the steepest red-dominance crossing of the
        expected sign (+1: hole edge, dominance RISES outward; -1: outer ring
        edge, dominance FALLS outward), then re-intersect adjacent edges.
        Signed (not |grad|): a thin far ring has an opposite-sign far edge
        inside the search window that absolute gradients would lock onto."""
        h, w = dom.shape
        centre = quad.mean(axis=0)
        # Perpendicular search window scales with apparent size: a coarse
        # initial quad on a big aperture can sit several px off the true edge.
        reach = float(
            np.clip(
                0.12 * np.linalg.norm(quad - np.roll(quad, -1, axis=0), axis=1).mean(), 3.0, 8.0
            )
        )
        offsets = np.arange(-reach, reach + 0.5, 1.0)
        lines: list[tuple[np.ndarray, np.ndarray]] = []
        for e in range(4):
            c0, c1 = quad[e], quad[(e + 1) % 4]
            d = c1 - c0
            length = np.linalg.norm(d)
            if length < 4.0:
                lines.append((c0, d))
                continue
            d = d / length
            n = np.array([-d[1], d[0]])
            if np.dot(n, (c0 + c1) / 2 - centre) < 0:
                n = -n  # outward: hole -> ring
            ts = np.linspace(0.15, 0.85, 10)
            base = c0[None, :] + (ts * length)[:, None] * d[None, :]
            pts = base[:, None, :] + offsets[None, :, None] * n[None, None, :]
            uv = pts.reshape(-1, 2)
            x = np.clip(uv[:, 0], 0, w - 2)
            y = np.clip(uv[:, 1], 0, h - 2)
            x0, y0 = x.astype(int), y.astype(int)
            wx, wy = x - x0, y - y0
            vals = (
                dom[y0, x0] * (1 - wx) * (1 - wy)
                + dom[y0, x0 + 1] * wx * (1 - wy)
                + dom[y0 + 1, x0] * (1 - wx) * wy
                + dom[y0 + 1, x0 + 1] * wx * wy
            )
            vals = vals.reshape(len(ts), len(offsets))
            grad = (vals[:, 2:] - vals[:, :-2]) * outward_sign  # centred at offsets[1:-1]
            j = np.argmax(grad, axis=1)
            rows = np.arange(len(ts))
            g0 = grad[rows, j]
            keep = g0 >= self.grad_min
            ji = np.clip(j, 1, grad.shape[1] - 2)
            gm, gc, gp = grad[rows, ji - 1], grad[rows, ji], grad[rows, ji + 1]
            denom = gm - 2 * gc + gp
            interior = (j > 0) & (j < grad.shape[1] - 1) & (np.abs(denom) > 1e-9)
            delta = np.where(
                interior, np.clip(0.5 * (gm - gp) / np.where(denom == 0, 1, denom), -1, 1), 0.0
            )
            s = offsets[j + 1] + delta
            edge_pts = base[keep] + s[keep, None] * n[None, :]
            if len(edge_pts) >= 6:
                pts_a = np.asarray(edge_pts, dtype=np.float32)
                vx, vy, x0f, y0f = cv2.fitLine(pts_a, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
                lines.append((np.array([x0f, y0f]), np.array([vx, vy])))
            else:
                lines.append((c0, d))
        refined = quad.copy()
        for k in range(4):
            p1, d1 = lines[(k - 1) % 4]  # edge ending at corner k
            p2, d2 = lines[k]  # edge starting at corner k
            cross = d1[0] * d2[1] - d1[1] * d2[0]
            if abs(cross) < 1e-6:
                continue
            t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / cross
            cand = p1 + t * d1
            if np.linalg.norm(cand - quad[k]) <= 4.0:
                refined[k] = cand
        return refined

    @staticmethod
    def _order_corners(quad: np.ndarray, up: tuple[float, float] | None) -> np.ndarray:
        """Order tl, tr, br, bl relative to gravity-up (image-up fallback)."""
        u = np.array(up if up is not None else (0.0, -1.0))
        r = np.array([-u[1], u[0]])  # screen-right when u is up
        rel = quad - quad.mean(axis=0)
        upness = rel @ u
        top = np.argsort(-upness)[:2]
        bottom = np.array([i for i in range(4) if i not in top])
        tl, tr = top[np.argsort(rel[top] @ r)]
        bl, br = bottom[np.argsort(rel[bottom] @ r)]
        return quad[[tl, tr, br, bl]]

    def _solve_pose(
        self,
        quad: np.ndarray,
        up: tuple[float, float] | None,
        side_px: float,
        fill: float,
        square: str,
        size: tuple[int, int],
        frame_id: int,
        sim_time_ns: int,
    ) -> GateDetection | None:
        w, h = size
        ordered = self._order_corners(quad, up)
        half = (self.gate_side_m if square == "inner" else self.gate_outer_m) / 2.0
        # Object-point ordering matches tests/test_fake_sim_camera.py: X right,
        # Y down in the gate plane, tl, tr, br, bl.
        obj = np.array(
            [[-half, -half, 0.0], [half, -half, 0.0], [half, half, 0.0], [-half, half, 0.0]],
            dtype=np.float64,
        )
        sx, sy = w / BASE_W, h / BASE_H
        k = np.array([[FX * sx, 0.0, CX * sx], [0.0, FY * sy, CY * sy], [0.0, 0.0, 1.0]])
        img_pts = np.ascontiguousarray(ordered, dtype=np.float64)
        try:
            n_sol, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                obj, img_pts, k, None, flags=cv2.SOLVEPNP_IPPE
            )
        except cv2.error:
            return None
        if n_sol < 1:
            return None
        # Rank solutions by our own RMS reprojection (version-stable) and use
        # the best/second-best margin as the planar-ambiguity signal.
        scored = []
        for rvec, tvec in zip(rvecs, tvecs, strict=True):
            if float(tvec.ravel()[2]) <= 0.1:
                continue
            proj, _ = cv2.projectPoints(obj, rvec, tvec, k, None)
            rms = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - ordered) ** 2, axis=1))))
            scored.append((rms, rvec, tvec))
        if not scored:
            return None
        scored.sort(key=lambda s: s[0])
        rms, rvec, tvec = scored[0]
        ambiguity = 1.0
        if len(scored) > 1 and scored[1][0] > 1e-9:
            ambiguity = float(np.clip(1.0 - rms / scored[1][0], 0.0, 1.0))
        r_mat, _ = cv2.Rodrigues(rvec)
        pos = tuple(float(v) for v in tvec.ravel())
        normal = r_mat[:, 2]
        conf = (
            float(np.exp(-(rms / max(side_px, 1.0)) / self.reproj_frac_scale))
            * (0.5 + 0.5 * ambiguity)
            * (0.5 + 0.5 * min(1.0, side_px / self.side_full_px))
            * (0.5 + 0.5 * min(1.0, fill))
        )
        centre = quad.mean(axis=0)
        return GateDetection(
            corners_px=tuple((float(p[0]), float(p[1])) for p in ordered),
            centre_px=(float(centre[0]), float(centre[1])),
            position_camera=pos,
            quat_gate_camera=_rot_to_quat(r_mat),
            normal_camera=(float(normal[0]), float(normal[1]), float(normal[2])),
            side_px=side_px,
            range_m=float(np.linalg.norm(tvec)),
            reproj_err_px=rms,
            confidence=float(conf),
            square=square,
            gravity_aligned=up is not None,
            frame_id=frame_id,
            sim_time_ns=sim_time_ns,
        )
