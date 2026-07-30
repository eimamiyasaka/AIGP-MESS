"""Course-ribbon tracker (VQ2 ribbon-primary transit, sim_findings2 §13).

The blue floor ribbon traces the racing line through every gate — it is the
one world feature that tells the planner where the course goes NEXT, which no
gate detection can (the attempt-4 stall: the post-turn gate is outside the
look-through cone for the whole approach). This module segments the ribbon
and publishes a world-frame course direction for the planner's transit
guidance, the search seeding, and the estimator's anchor-selection hint.

Geometry is scale-free and homography-free on purpose. A mask pixel's camera
ray, rotated into world axes with the capture attitude, hits the floor at
`c + (h/r_d)·r` — unknown camera height `h` scales every hit by the same
factor, so the NORMALIZED ground coordinates `g = (r_n/r_d, r_e/r_d)` are the
true floor polyline up to that one scale: direction, connectivity and
ordering are exact, and nothing here depends on the estimator's drifting z
datum. The fit is a LOCAL ball at the nearest visible ribbon point (the
pure-pursuit foot point — the up-tilt hides everything inside ~9-12 m, so
"nearest visible" is a natural look-ahead): a PCA principal axis over the
ball gives the current leg's tangent, its near-quartile median the
look-ahead bearing. Locality is load-bearing — any fit that reaches other
course legs reads a CHORD of the polyline and corner-cuts (measured ~26 deg
tangent bias on the hard course), and neither distance shells nor count
quantiles separate legs, because a post-bend leg can curve back closer to
the drone than the bend itself.

Threading: `process()` runs on the vision thread (composed ahead of the gate
detector by `RibbonPerception`); consumers read `heading_view()`, a lock-
protected latest-estimate snapshot — the same pattern as the estimator's
`attitude_view()`. The attitude source must be the estimator's
`corrected_attitude_view()` (L-frame): azimuths are flown against L-frame
velocities, and the raw filter datum is off by the accumulated gate-yaw
correction.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Any

import numpy as np

from aigp.perception.gate_detector import (
    BASE_H,
    BASE_W,
    CX,
    CY,
    FX,
    FY,
    R_CAMERA_FROM_BODY,
    AttitudeSource,
    _rot_matrix,
)
from aigp.state.vehicle_state import VehicleState


@dataclass(frozen=True)
class RibbonEstimate:
    """One frame's ribbon fit. Azimuths are world-NED yaw angles; the
    normalized-ground scale never leaves this module."""
    tangent_azimuth: float                 # course direction, far segment [rad]
    lookahead_azimuth: float               # bearing to the look-ahead point [rad]
    lookahead_px: tuple[float, float]      # image-space look-ahead (diagnosis)
    support_px: int                        # full-resolution mask pixel count
    frame_id: int
    sim_time_ns: int
    t_mono: float                          # time.monotonic() at publish
    valid: bool


_INVALID = RibbonEstimate(0.0, 0.0, (0.0, 0.0), 0, -1, 0, 0.0, False)


class _RibbonView:
    """Read-only heading source (duck-types the planner's RibbonSource and the
    estimator's HeadingSource). Returns whatever the vision thread last
    published."""

    def __init__(self, tracker: RibbonTracker) -> None:
        self._tracker = tracker

    def latest(self) -> RibbonEstimate | None:
        return self._tracker.latest()


class RibbonTracker:
    """Constructor takes the `[perception]` dict; every knob has a code
    default so an empty section works (house style). Needs an attitude source
    — pass the pipeline's `vio.corrected_attitude_view()` (L-frame; the raw
    `attitude_view()` is off by the vio's yaw-datum correction and flies the
    ribbon beside itself). Without a converged attitude a world tangent is
    meaningless and only invalid estimates are published."""

    def __init__(self, params: dict | None = None, *,
                 attitude: AttitudeSource | None = None) -> None:
        p = dict(params or {})
        # Segmentation: cyan dominance. min(B,G)-R rejects the red gates, the
        # grid and the dark floor in one predicate (measured live: 89 % of
        # flying-leg frames); the blue floor absorbs JPEG edge blending.
        self.thresh = int(p.get("ribbon_thresh", 40))
        self.blue_min = int(p.get("ribbon_blue_min", 80))
        # Support floor sized for a thin rendered line partly hidden by a gate
        # (~74 px measured in the occlusion unit test); the live ribbon is a
        # wide band (~1400 px median) so this floor only screens noise —
        # the span/band checks below are the structural validity guards.
        self.min_px = int(p.get("ribbon_min_px", 50))        # full-res support
        # Stride 2, not 4: the ribbon is a ~5 px line, and a distant segment
        # at stride 4 leaves too few samples for the percentile band.
        self.stride = int(p.get("ribbon_stride", 2))         # ray subsampling
        self.min_elev = float(p.get("ribbon_min_elev", 0.05))  # world down-comp
        # Fit window: a BALL around the nearest visible ribbon point, radius
        # this fraction of its distance (see _fit — any fit that reaches
        # other course legs reads a chord and corner-cuts; neither distance
        # shells nor count quantiles separate legs, because a post-bend leg
        # can curve back CLOSER to the drone than the bend itself. A ball at
        # the pure-pursuit foot point is genuinely local to the current leg).
        self.local_radius_frac = float(p.get("ribbon_local_radius_frac", 0.25))
        # Span floor 0.3: a gate dead-ahead can hide all but a ~2 m strip of
        # ribbon (normalized span ~0.47, occlusion unit test) and that strip
        # still carries a good tangent; below 0.3 a fit is a blob, not a line.
        self.min_span = float(p.get("ribbon_min_span", 0.3))  # normalized units
        self._attitude = attitude

        self._lock = threading.Lock()
        self._latest: RibbonEstimate | None = None

    # ---- consumers --------------------------------------------------------------

    def bind_attitude(self, source: AttitudeSource) -> None:
        """Late-bind the attitude source. Exists for the wiring cycle: the
        estimator wants `heading_view()` at construction while this tracker
        wants the estimator's `attitude_view()` — one of the two binds late."""
        self._attitude = source

    def heading_view(self) -> _RibbonView:
        return _RibbonView(self)

    def latest(self) -> RibbonEstimate | None:
        with self._lock:
            return self._latest

    # ---- vision thread ----------------------------------------------------------

    def process(self, frame_id: int, image: np.ndarray, sim_time_ns: int,
                state: VehicleState) -> None:
        est = self._fit(frame_id, image, sim_time_ns, state)
        with self._lock:
            self._latest = est

    def _fit(self, frame_id: int, image: np.ndarray, sim_time_ns: int,
             state: VehicleState) -> RibbonEstimate:
        if image is None or image.ndim != 3 or image.shape[2] != 3:
            return _INVALID
        quat = None
        if self._attitude is not None:
            att = self._attitude.update(state)
            if att is not None and getattr(att, "converged", False):
                quat = att.quat
        if quat is None:
            return _INVALID

        bgr = image.astype(np.int16)
        mask = ((np.minimum(bgr[:, :, 0], bgr[:, :, 1]) - bgr[:, :, 2]
                 > self.thresh)
                & (bgr[:, :, 0] >= self.blue_min))
        support = int(mask.sum())
        if support < self.min_px:
            return self._invalid_at(frame_id, sim_time_ns, support)

        h, w = mask.shape
        vs, us = np.nonzero(mask[::self.stride, ::self.stride])
        if len(us) < 8:
            return self._invalid_at(frame_id, sim_time_ns, support)
        us = us.astype(np.float64) * self.stride
        vs = vs.astype(np.float64) * self.stride

        # Camera rays for every sampled pixel, rotated straight to world axes.
        sx, sy = w / BASE_W, h / BASE_H
        rays_cam = np.stack([(us - CX * sx) / (FX * sx),
                             (vs - CY * sy) / (FY * sy),
                             np.ones_like(us)])
        r_wb = _rot_matrix(quat)
        rays_world = r_wb @ (R_CAMERA_FROM_BODY.T @ rays_cam)

        down = rays_world[2]
        floor = down > self.min_elev
        if int(floor.sum()) < 8:
            return self._invalid_at(frame_id, sim_time_ns, support)
        g = (rays_world[:2, floor] / down[floor]).T        # Nx2 (north, east)

        proxy = np.linalg.norm(g, axis=1)
        # Fit only a LOCAL ball at the nearest visible ribbon point: the
        # polyline bends at every gate, and any fit reaching other legs reads
        # a CHORD of the course — measured on the hard course as a ~26 deg
        # tangent bias that corner-cut the drone off the first leg. The
        # up-tilt already hides everything inside ~9-12 m, so the nearest
        # visible ribbon IS a natural pure-pursuit foot point; following its
        # local direction turns at bends as they arrive. A starved ball
        # falls back to everything visible (thin view behind a gate).
        p0 = g[int(np.argmin(proxy))]
        band = np.linalg.norm(g - p0, axis=1) <= \
            self.local_radius_frac * float(proxy.min())
        if int(band.sum()) < 8:
            band = np.ones(len(g), dtype=bool)
        pts = g[band]
        if len(pts) < 8:
            return self._invalid_at(frame_id, sim_time_ns, support)

        centred = pts - pts.mean(axis=0)
        cov = centred.T @ centred
        _, vecs = np.linalg.eigh(cov)
        tangent = vecs[:, -1]                              # principal axis
        along = centred @ tangent
        # Point the tangent down-course: along-axis position must grow with
        # distance from the camera.
        if float(np.dot(along, proxy[band] - proxy[band].mean())) < 0.0:
            tangent = -tangent
            along = -along
        if float(along.max() - along.min()) < self.min_span:
            return self._invalid_at(frame_id, sim_time_ns, support)
        tangent_az = math.atan2(float(tangent[1]), float(tangent[0]))

        # Look-ahead = the NEAREST visible ribbon (pure-pursuit target):
        # aiming any farther along a curved course cuts the corner.
        near = proxy[band] <= np.quantile(proxy[band], 0.25)
        look = np.median(pts[near], axis=0)
        look_az = math.atan2(float(look[1]), float(look[0]))
        look_px = self._to_pixel(look, r_wb, w, h)

        return RibbonEstimate(
            tangent_azimuth=tangent_az, lookahead_azimuth=look_az,
            lookahead_px=look_px, support_px=support, frame_id=frame_id,
            sim_time_ns=sim_time_ns, t_mono=time.monotonic(), valid=True,
        )

    def _invalid_at(self, frame_id: int, sim_time_ns: int,
                    support: int) -> RibbonEstimate:
        return RibbonEstimate(0.0, 0.0, (0.0, 0.0), support, frame_id,
                              sim_time_ns, time.monotonic(), False)

    @staticmethod
    def _to_pixel(g: np.ndarray, r_wb: np.ndarray, w: int, h: int
                  ) -> tuple[float, float]:
        r_world = np.array([g[0], g[1], 1.0])
        r_cam = R_CAMERA_FROM_BODY @ (r_wb.T @ r_world)
        if r_cam[2] <= 1e-6:
            return (0.0, 0.0)
        sx, sy = w / BASE_W, h / BASE_H
        return (float(CX * sx + FX * sx * r_cam[0] / r_cam[2]),
                float(CY * sy + FY * sy * r_cam[1] / r_cam[2]))


class RibbonPerception:
    """Composes the ribbon tracker ahead of the gate detector on the vision
    thread (the `_FrameSavingPerception` wrapper pattern): runs the tracker
    for its published side effect, then delegates the detection contract."""

    def __init__(self, tracker: RibbonTracker, inner: Any) -> None:
        self._tracker = tracker
        self._inner = inner

    def process_frame(self, frame_id: int, image: np.ndarray,
                      sim_time_ns: int, state: VehicleState):
        self._tracker.process(frame_id, image, sim_time_ns, state)
        return self._inner.process_frame(frame_id, image, sim_time_ns, state)
