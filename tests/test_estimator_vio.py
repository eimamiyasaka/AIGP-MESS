"""VisualInertialEstimator (VQ2 Phase 4) — unit tests on synthetic streams.

Black-box through the Estimator protocol: hand-built VehicleState snapshots
(IMU at 100 Hz) and hand-built GateDetection objects computed from a known
true pose, so every scenario has exact ground truth without a sim process.
The full-course hard gate (0.75 m at every gate plane on fake_sim --camera)
lives in test_vio_full_course.py; this file proves the mechanisms:

  * IMU-only propagation: near-zero drift on clean hover, sigma/fix-age
    exposure growing without fixes, vision gaps never flag `stale`;
  * anchoring needs consistent sightings (never a single frame);
  * a vision blackout with an IMU bias drifts the estimate and the next
    fixes close the error (position AND velocity);
  * yaw drift is corrected from gate sightings (gyro-only yaw is relative);
  * the E-decoy (far, low-confidence, off the predicted gate) is rejected by
    the innovation gate and can never yank the estimate or become an anchor;
  * look-through detections of the NEXT gate accumulate while anchored and
    promote instantly on the active_gate_index handover;
  * the §8.4 scale check recovers a deliberately wrong assumed gate size;
  * DetectionRelay: doubled frames run the detector once, drain() hands every
    detection to the loop exactly once, buffer stays bounded.
"""

from __future__ import annotations

import math

import pytest

from aigp.estimation import VisualInertialEstimator
from aigp.estimation.vio import _rot_body_to_world
from aigp.perception import GateDetection, body_vec_to_camera
from aigp.pipeline import DetectionRelay
from aigp.state.vehicle_state import RaceStatus, VehicleState

G = 9.81
IMU_DT_US = 10_000              # 100 Hz
LEVEL_ACCEL = (0.0, 0.0, -G)    # specific force at level hover


def _quat_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def _rot_world_to_body(q, v):
    return _rot_body_to_world(_quat_conj(q), v)


def _snap(t_us, accel=LEVEL_ACCEL, gyro=(0.0, 0.0, 0.0), gate_index=0):
    return VehicleState(
        imu_accel=accel, imu_gyro=gyro, imu_time_us=t_us,
        race_status=RaceStatus(active_gate_index=gate_index),
    )


def _detection(p_true, q_true, gate_c, gate_n, frame_id, t_us, *,
               conf=0.8, square="inner", scale=1.0):
    """A GateDetection consistent with the TRUE pose (optionally range-scaled,
    emulating a wrong assumed gate size)."""
    rel_w = tuple(g - p for g, p in zip(gate_c, p_true, strict=True))
    rel_b = _rot_world_to_body(q_true, rel_w)
    rel_c = tuple(scale * c for c in body_vec_to_camera(rel_b))
    n_c = body_vec_to_camera(_rot_world_to_body(q_true, gate_n))
    return GateDetection(
        corners_px=((0, 0), (1, 0), (1, 1), (0, 1)), centre_px=(320.0, 180.0),
        position_camera=rel_c, quat_gate_camera=(1.0, 0.0, 0.0, 0.0),
        normal_camera=n_c, side_px=48.0,
        range_m=math.sqrt(sum(c * c for c in rel_c)),
        reproj_err_px=0.5, confidence=conf, square=square, gravity_aligned=True,
        frame_id=frame_id, sim_time_ns=t_us * 1000,
    )


class _Feeder:
    """Drives a VIO with synthetic IMU (100 Hz) and optional detections."""

    def __init__(self, params=None):
        # The synthetic world puts gate centres at z=0 (floor level) for
        # arithmetic convenience; the physical centre-height clamp (§13.23)
        # is exercised by its own dedicated test.
        merged = {"vio_anchor_min_centre_m": 0.0, **dict(params or {})}
        self.vio = VisualInertialEstimator(merged)
        self.t_us = 1_000_000
        self.frame_id = 0
        self.est = None

    def run(self, seconds, *, accel=LEVEL_ACCEL, gyro=(0.0, 0.0, 0.0),
            gate_index=0, detect=None, det_every=3):
        """detect: callable(p_true_placeholder...) -> list[GateDetection] built
        by the caller per step, or None. Returns the last estimate."""
        steps = int(round(seconds * 1e6 / IMU_DT_US))
        for i in range(steps):
            self.t_us += IMU_DT_US
            dets = []
            if detect is not None and i % det_every == 0:
                self.frame_id += 1
                dets = detect(self.frame_id, self.t_us)
            self.est = self.vio.update(_snap(self.t_us, accel, gyro, gate_index), dets)
        return self.est


GATE0_C = (10.0, 0.0, 0.0)
GATE0_N = (1.0, 0.0, 0.0)
Q_LEVEL = (1.0, 0.0, 0.0, 0.0)


def _gate0_detect(p_true=(0.0, 0.0, 0.0), q_true=Q_LEVEL, gate_n=GATE0_N, **kw):
    def detect(fid, t_us):
        return [_detection(p_true, q_true, GATE0_C, gate_n, fid, t_us, **kw)]
    return detect


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# ---- propagation / staleness exposure -------------------------------------------


def test_converges_then_holds_clean_hover():
    f = _Feeder()
    est = f.run(1.5)
    assert not est.stale, "converged level hover must not be stale"
    assert est.fix_age_s is None, "no fix ever accepted -> fix_age None"
    est = f.run(4.0)
    assert math.dist(est.position, (0, 0, 0)) < 0.02, \
        f"clean hover IMU must not drift: {est.position}"
    assert est.gate_position is None and est.gate_index is None


def test_sigma_grows_without_fixes_and_vision_gap_is_not_stale():
    f = _Feeder()
    e1 = f.run(1.5)
    e2 = f.run(3.0)
    assert e2.position_sigma_m > e1.position_sigma_m > 0.0, \
        "drift uncertainty must grow while vision-blind"
    assert not e2.stale and e2.stale_sources == (), \
        "a vision gap must NEVER set stale (controller would zero-rate mid-gate)"


def test_pre_convergence_is_stale():
    f = _Feeder()
    est = f.run(0.3)
    assert est.stale and est.stale_sources in (("imu",), ("attitude",))


def test_dead_imu_stream_goes_stale(monkeypatch):
    """A dead IMU stream must trip `stale` (controller zero-rates at hover).
    The snapshot's imu_time_us cannot detect it — it freezes together with the
    filter — so staleness is wall-clock since the last NEW sample."""
    import time as time_mod
    f = _Feeder()
    f.run(1.5)
    frozen = _snap(f.t_us)               # imu_time_us stops advancing
    assert not f.vio.update(frozen, []).stale
    fake_t = [time_mod.monotonic() + 1.0]
    monkeypatch.setattr(time_mod, "monotonic", lambda: fake_t[0])
    est = f.vio.update(frozen, [])
    assert est.stale and est.stale_sources == ("imu",)


# ---- anchoring ------------------------------------------------------------------


def test_single_sighting_does_not_anchor_but_consistent_ones_do():
    f = _Feeder()
    f.run(1.5)
    # One frame only: must not anchor.
    det = _gate0_detect()
    f.frame_id += 1
    est = f.vio.update(_snap(f.t_us + IMU_DT_US, LEVEL_ACCEL),
                       det(f.frame_id, f.t_us + IMU_DT_US))
    assert est.gate_position is None, "a single sighting must never anchor"
    # A few consistent frames: anchors on the true gate.
    est = f.run(0.5, detect=det)
    assert est.gate_position is not None
    assert math.dist(est.gate_position, GATE0_C) < 0.3, est.gate_position
    assert est.gate_index == 0
    assert est.fix_age_s is not None and est.fix_age_s < 0.2


def test_fix_shrinks_sigma_and_resets_fix_age():
    f = _Feeder()
    f.run(1.5)
    blind = f.run(2.0).position_sigma_m
    est = f.run(1.0, detect=_gate0_detect())
    assert est.position_sigma_m < blind * 0.5, "fixes must shrink sigma"
    assert est.fix_age_s < 0.2


# ---- blackout -> drift -> re-fix closes the error -------------------------------


def test_blackout_drift_closed_by_refix():
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchored, tight
    # 2 s blackout with a small vertical accel bias (inside the trust gate, so
    # the attitude filter keeps trusting it): pure-IMU drift accumulates.
    est = f.run(2.0, accel=(0.0, 0.0, -G + 0.15))
    assert abs(est.position[2]) > 0.15, f"bias must drift the estimate: {est.position}"
    assert est.fix_age_s > 1.5
    drifted_sigma = est.position_sigma_m
    # Fixes resume: position AND velocity error must close.
    est = f.run(2.0, detect=_gate0_detect())
    assert math.dist(est.position, (0, 0, 0)) < 0.12, \
        f"re-fix did not close position error: {est.position}"
    assert math.sqrt(sum(v * v for v in est.velocity)) < 0.12, \
        f"re-fix did not arrest velocity drift: {est.velocity}"
    assert est.position_sigma_m < drifted_sigma
    assert est.fix_age_s < 0.2


# ---- yaw correction -------------------------------------------------------------


def test_yaw_drift_corrected_by_gate_sightings():
    drift = 0.02  # rad/s of uncorrectable yaw gyro drift (no magnetometer)
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchor with yaw still good
    est = f.run(10.0, gyro=(0.0, 0.0, drift), detect=_gate0_detect())
    # Raw gyro yaw integrated ~0.2 rad; the sightings must hold it well under.
    assert abs(est.attitude_rpy[2]) < 0.08, \
        f"yaw error not bounded by gate fixes: {est.attitude_rpy[2]:.3f} rad"


def test_yaw_uncorrected_drifts_for_contrast():
    drift = 0.02
    f = _Feeder()
    f.run(1.5)
    est = f.run(10.0, gyro=(0.0, 0.0, drift))
    assert abs(est.attitude_rpy[2]) > 0.15, \
        "sanity: without sightings the same drift must show up in yaw"


def test_wide_sigma_never_associates_the_next_gate():
    """After a long blind window the sigma term alone would open the
    association gate past the gate spacing; a sighting of the NEXT gate must
    feed a cluster, not correct the current anchor — one such misassociated
    fix confidently drags the whole estimate a gate forward (measured in the
    Phase 5 course test: rel error 2.8 m -> 20 m in one burst)."""
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchor gate0 at 10 m
    anchor0 = f.est.gate_position
    f.run(6.0)                                    # blackout: sigma grows large
    assert f.est.position_sigma_m > 2.0
    next_c = (24.0, 0.0, 0.0)                     # ~14 m beyond gate0

    def next_gate(fid, t_us):
        return [_detection((0.0, 0.0, 0.0), Q_LEVEL, next_c, GATE0_N, fid, t_us)]

    est = f.run(1.0, detect=next_gate)
    assert math.dist(est.gate_position, anchor0) < 2.0, (
        f"next-gate sighting moved the anchor: {anchor0} -> {est.gate_position}"
    )
    assert math.dist(est.position, (0.0, 0.0, 0.0)) < 2.0, (
        f"next-gate sighting yanked the drone estimate: {est.position}"
    )
    # The same sightings of the RIGHT gate still associate and re-fix.
    est = f.run(1.0, detect=_gate0_detect())
    assert est.fix_age_s < 0.2, "true-gate sightings must still correct"


def test_stale_anchor_reanchors_within_sigma_gate():
    """The association cap needs re-anchoring as its counterpart: after a
    datum jump beyond the cap, genuine sightings are rejected into clusters —
    a stale anchor plus a ready cluster within the (uncapped) sigma gate must
    re-anchor the same index, or the wrong anchor holds forever and the
    planner searches blind."""
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchor at (10, 0, 0)
    f.run(4.0)                                    # blackout: fix goes stale
    shifted_c = (10.0, 8.0, 0.0)                  # datum jumped ~8 m (> 6 m cap)

    def shifted(fid, t_us):
        return [_detection((0.0, 0.0, 0.0), Q_LEVEL, shifted_c, GATE0_N, fid, t_us)]

    est = f.run(1.5, detect=shifted)
    assert math.dist(est.gate_position, shifted_c) < 1.5, (
        f"stale anchor never re-anchored: {est.gate_position}"
    )
    assert est.fix_age_s < 0.2, "the re-anchored gate must accept fixes again"
    assert est.gate_index == 0, "re-anchoring must keep the same gate index"


def test_lookthrough_cluster_never_hijacks_a_stale_anchor():
    """Re-anchoring must reject clusters beyond the sigma gate: a full gate
    spacing exceeds any drift the current uncertainty can explain, and
    promoting the next gate's look-through cluster desyncs sequencing (on a
    turning course a plane-side test cannot make this distinction — measured
    as a phantom-gate pursuit in the Phase 5 course test)."""
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())
    anchor0 = f.est.gate_position
    f.run(4.0)                                    # stale
    next_c = (24.0, 0.0, 0.0)                     # a full spacing beyond

    def next_gate(fid, t_us):
        return [_detection((0.0, 0.0, 0.0), Q_LEVEL, next_c, GATE0_N, fid, t_us)]

    est = f.run(1.5, detect=next_gate)
    assert math.dist(est.gate_position, anchor0) < 2.0, (
        f"look-through cluster hijacked the anchor: {anchor0} -> {est.gate_position}"
    )


def test_backface_sighting_never_grinds_the_yaw_datum():
    """During a miss recovery the camera sees the anchored gate from BEHIND
    the plane: the PnP normal points the other way, so the yaw innovation
    lands near +-pi. The position is still a valid sighting of the same gate;
    the flipped normal must be disambiguated or every fix rotates the yaw
    datum by the full step cap (~2.6 rad/s at 30 Hz — measured fatal)."""
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchor front-side
    yaw0 = f.est.attitude_rpy[2]
    assert f.est.gate_position is not None
    back_n = tuple(-x for x in GATE0_N)
    f.run(2.0, detect=_gate0_detect(gate_n=back_n))
    assert abs(_wrap(f.est.attitude_rpy[2] - yaw0)) < 0.08, (
        f"back-face sightings ground the yaw datum: "
        f"{yaw0:.3f} -> {f.est.attitude_rpy[2]:.3f} rad"
    )
    assert f.est.gate_position is not None, "anchor must survive back-face fixes"


# ---- the E-decoy ----------------------------------------------------------------

DECOY_C = (30.0, 8.0, 0.0)
DECOY_N = (1.0, 0.0, 0.0)


def _decoy_detect(fid, t_us):
    return [_detection((0.0, 0.0, 0.0), Q_LEVEL, DECOY_C, DECOY_N, fid, t_us,
                       conf=0.10)]


def test_decoy_never_anchors_and_never_yanks_the_estimate():
    f = _Feeder()
    f.run(1.5)
    # Decoy-only world: it must never become the anchor (confidence floor —
    # the 45 m range cap no longer rejects a 30 m sighting by design).
    est = f.run(1.5, detect=_decoy_detect)
    assert est.gate_position is None, "the 30 m low-confidence decoy anchored"
    # Anchor on the real gate, then feed the decoy alongside: the innovation
    # gate must reject it — position cannot move toward the decoy.
    f.run(1.0, detect=_gate0_detect())

    def mixed(fid, t_us):
        return _gate0_detect()(fid, t_us) + _decoy_detect(fid, t_us)

    est = f.run(2.0, detect=mixed)
    assert math.dist(est.position, (0, 0, 0)) < 0.1, \
        f"decoy yanked the estimate: {est.position}"
    assert math.dist(est.gate_position, GATE0_C) < 0.4, \
        f"decoy corrupted the anchor: {est.gate_position}"
    # Decoy-only after anchoring: no accepted fixes, so fix age must grow —
    # proof it was rejected rather than silently absorbed.
    est = f.run(1.0, detect=_decoy_detect)
    assert est.fix_age_s > 0.8


# ---- anchor-selection vetoes (sim_findings2 §13) --------------------------------


def _sighting(gate_c, gate_n=GATE0_N, **kw):
    def detect(fid, t_us):
        return [_detection((0.0, 0.0, 0.0), Q_LEVEL, gate_c, gate_n, fid, t_us, **kw)]
    return detect


def test_attempt4_far_gate_beats_the_high_decoy():
    """The measured attempt-4 stall, reproduced: the signage decoy is seen
    FIRST, with more sightings and higher confidence, but sits ~3.5 m above
    the floor; the real next gate appears later at ~33 m (past the OLD 25 m
    cap). The height veto must hold the decoy off and the raised range cap
    must let the far gate anchor."""
    decoy_c = (25.0, 12.0, -3.5)
    real_c = (30.0, -15.0, -1.2)          # range ~33.6 m > old 25 m cap
    f = _Feeder()
    f.run(1.5)
    est = f.run(1.0, detect=_sighting(decoy_c, conf=0.44))
    assert est.gate_position is None, "the high decoy anchored"

    def both(fid, t_us):
        return (_sighting(decoy_c, conf=0.44)(fid, t_us)
                + _sighting(real_c, conf=0.41)(fid, t_us))

    est = f.run(0.5, detect=both)
    assert est.gate_position is not None, "the far real gate never anchored"
    assert math.dist(est.gate_position, real_c) < 3.0, est.gate_position


def test_height_veto_isolated():
    f = _Feeder()
    f.run(1.5)
    est = f.run(0.5, detect=_sighting((12.0, 6.0, -3.5), conf=0.5))
    assert est.gate_position is None, "cluster above the gate band anchored"
    # A gate-height cluster elsewhere anchors fine (far enough not to merge).
    est = f.run(0.5, detect=_sighting((12.0, -2.0, -1.7), conf=0.5))
    assert est.gate_position is not None
    assert math.dist(est.gate_position, (12.0, -2.0, -1.7)) < 1.0


def test_retired_anchor_region_is_vetoed():
    """After a handover the just-passed gate's back face re-clusters at its
    old position; anchoring there re-pursues a crossed gate. Within the
    retired radius: vetoed. At the 7.7 m minimum gate spacing: allowed."""
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchor gate0 at (10, 0, 0)
    f.run(0.1, gate_index=1)                      # handover retires it
    assert f.est.gate_position is None
    est = f.run(0.6, detect=_sighting((14.0, 0.0, -1.0), conf=0.5))
    assert est.gate_position is None, "cluster 4.1 m from a retired anchor anchored"
    est = f.run(0.6, detect=_sighting((17.7, 0.0, -1.0), conf=0.5))
    assert est.gate_position is not None
    assert math.dist(est.gate_position, (17.7, 0.0, -1.0)) < 1.0


def test_cluster_merge_tolerance_scales_with_range():
    """PnP depth scatter grows with range (measured ~2 m at 32 m): two
    sightings 2.5 m apart must merge into ONE cluster at 32 m (8 % tol) but
    stay separate at 10 m (flat 2 m tol)."""
    far_a, far_b = (32.0, 0.0, -1.0), (32.0, 2.5, -1.0)
    near_a, near_b = (10.0, 3.0, -1.0), (10.0, 5.5, -1.0)

    def alternating(a, b):
        def detect(fid, t_us):
            c = a if fid % 2 else b
            return _sighting(c, conf=0.5)(fid, t_us)
        return detect

    # 0.10 s -> exactly 4 detections (2 per position): the merged far cluster
    # reaches min_frames, the split near clusters (2 + 2) do not.
    f = _Feeder()
    f.run(1.5)
    est = f.run(0.10, detect=alternating(far_a, far_b))
    assert est.gate_position is not None, "far sightings never merged"

    f2 = _Feeder()
    f2.run(1.5)
    est = f2.run(0.10, detect=alternating(near_a, near_b))
    assert est.gate_position is None, "near sightings merged across 2.5 m"


def test_eviction_spares_the_well_supported_cluster():
    """The cluster cap must evict the weakest (fewest sightings), never a
    well-supported gate candidate, or scan clutter churns out the real gate."""
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # hold an anchor: clusters accrue

    strong_c = (20.0, 10.0, -1.5)
    f.run(0.5, detect=_sighting(strong_c, conf=0.5))       # ~16 sightings

    def clutter(fid, t_us):
        # A parade of distinct single-sighting positions: 5 m apart (past any
        # range-scaled merge tolerance), all inside the 45 m range cap.
        k = fid % 12
        return _sighting((25.0, -20.0 + 5.0 * k, -1.0), conf=0.5)(fid, t_us)

    f.run(0.5, detect=clutter)
    means = [c.mean() for c in f.vio._clusters]
    assert any(math.dist(m, strong_c) < 1.0 for m in means), (
        "clutter churned out the well-supported cluster"
    )


def test_cluster_survives_a_scan_revolution_gap():
    """A gate is visible ~2.4 s per scan revolution; the old 3 s expiry killed
    its cluster before the next pass. Two sightings, a 7 s blind gap, then a
    third must still anchor."""
    c = (15.0, 8.0, -1.5)
    f = _Feeder()
    f.run(1.5)

    def two_only(fid, t_us):
        return _sighting(c, conf=0.5)(fid, t_us) if fid <= 2 else []

    f.run(0.1, detect=two_only, det_every=1)      # exactly 2 sightings
    assert f.est.gate_position is None
    f.run(7.0)                                    # blind gap > old 3 s expiry
    est = f.run(0.1, detect=_sighting(c, conf=0.5))
    assert est.gate_position is not None, "cluster expired across the scan gap"
    assert math.dist(est.gate_position, c) < 1.0


def test_beyond_plane_preference_survives_count_disadvantage():
    """At a handover the retiring gate's plane is stashed; a candidate beyond
    it must win over a better-supported candidate behind it (the soft filter
    at work in isolation)."""
    behind_c = (5.0, 3.0, -1.0)                   # behind gate0's plane
    beyond_c = (16.0, 0.5, -1.0)
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchor gate0, plane at x=10

    def both(fid, t_us):
        return (_sighting(behind_c, conf=0.5)(fid, t_us) * 2
                + _sighting(beyond_c, conf=0.5)(fid, t_us))

    f.run(0.5, detect=both)                       # behind gets 2x the count
    est = f.run(0.1, gate_index=1)                # handover -> immediate try
    assert est.gate_position is not None
    assert math.dist(est.gate_position, beyond_c) < 1.0, (
        f"count outvoted the beyond-plane preference: {est.gate_position}"
    )


def test_count_floor_drops_thin_nearer_cluster_at_handover():
    """§13.16 (runs 18/19): a ~7-sighting decoy marginally nearer than the
    50-97-sighting real gate won nearest-beyond-plane at the g2->3 handover.
    A thin cluster must not out-promote a heavily-supported one just by
    being nearer."""
    thin_c = (14.5, -4.5, -1.0)                   # nearer to the drone at origin
    heavy_c = (17.0, 5.0, -1.0)                   # farther, 8x the support
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchor gate0, plane at x=10

    thin_left = [4]

    def both(fid, t_us):
        dets = _sighting(heavy_c, conf=0.5)(fid, t_us)
        if thin_left[0] > 0:
            thin_left[0] -= 1
            dets += _sighting(thin_c, conf=0.5)(fid, t_us)
        return dets

    f.run(1.0, detect=both)                       # heavy ~33 sightings, thin 4
    est = f.run(0.1, gate_index=1)                # handover -> promotion
    assert est.gate_position is not None
    assert math.dist(est.gate_position, heavy_c) < 1.0, (
        f"thin nearer cluster out-promoted the real gate: {est.gate_position}"
    )


def test_count_floor_keeps_comparable_counts_nearest_wins():
    """The floor must not degenerate into max-count promotion (§13.10 measured
    that failing): with comparable support the NEAREST candidate still wins."""
    near_c = (14.5, -4.5, -1.0)
    far_c = (17.0, 5.0, -1.0)
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())

    near_left = [6]

    def both(fid, t_us):
        dets = _sighting(far_c, conf=0.5)(fid, t_us)
        if near_left[0] > 0:
            near_left[0] -= 1
            dets += _sighting(near_c, conf=0.5)(fid, t_us)
        return dets

    f.run(0.6, detect=both)                       # far ~20 sightings, near 6
    est = f.run(0.1, gate_index=1)
    assert est.gate_position is not None
    assert math.dist(est.gate_position, near_c) < 1.0, (
        f"comparable-count nearer candidate lost to counts: {est.gate_position}"
    )


def test_count_floor_in_desperate_reanchor():
    """§13.15 shape: >8 s fix starvation with fresh clusters — the desperate
    tier must apply the same credibility floor, not grab a thin nearer blob."""
    thin_c = (18.0, -8.0, -1.0)                   # nearer to the drone at origin
    heavy_c = (25.0, 6.0, -1.0)
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # confirmed gate0 anchor

    thin_every = [0]

    def both(fid, t_us):
        dets = _sighting(heavy_c, conf=0.5)(fid, t_us)
        thin_every[0] += 1
        if thin_every[0] % 8 == 0:                # thin stays fresh but sparse
            dets += _sighting(thin_c, conf=0.5)(fid, t_us)
        return dets

    est = f.run(9.0, detect=both)                 # starve fixes past 8 s
    assert est.gate_position is not None
    assert math.dist(est.gate_position, heavy_c) < 1.5, (
        f"desperate re-anchor took the thin nearer cluster: {est.gate_position}"
    )


# ---- anchor probation (§13.12 vision-live clock + §13.16 absolute cap) ----------


def _promote_run13_shape(f):
    """Anchor gate0, then build the run-13 field: a phantom cluster that is
    NEARER and passes the count floor (ratio ~0.3), plus the heavily-supported
    real gate. Handover promotes the phantom (nearest wins). Returns
    (phantom_c, real_c).

    The phantom-real separation (13.3 m) deliberately exceeds the normal
    re-anchor tier's 10 m cap, matching the measured fields (18/19: 11-13 m,
    run 13: 14.4 m) — inside 10 m the sigma-gated tier swaps anchors on its
    own and probation never gets to act."""
    phantom_c = (14.5, -4.5, -1.0)
    real_c = (19.0, 8.0, -1.0)
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())

    phantom_left = [6]

    def both(fid, t_us):
        dets = _sighting(real_c, conf=0.5)(fid, t_us)
        if phantom_left[0] > 0:
            phantom_left[0] -= 1
            dets += _sighting(phantom_c, conf=0.5)(fid, t_us)
        return dets

    f.run(0.6, detect=both)                       # real ~20, phantom 6
    est = f.run(0.05, gate_index=1)
    assert est.gate_position is not None
    assert math.dist(est.gate_position, phantom_c) < 1.0, (
        f"setup: phantom should win nearest at promotion: {est.gate_position}"
    )
    return phantom_c, real_c


def test_probation_absolute_cap_retires_blind_phantom():
    """§13.16 (runs 18/19): a phantom pursuit can be detector-BLIND, freezing
    the vision-live probation clock forever. The absolute cap must retire the
    unconfirmed anchor anyway and re-promote the surviving real cluster —
    and the retired phantom position must stay backstopped."""
    f = _Feeder()
    phantom_c, real_c = _promote_run13_shape(f)

    est = f.run(4.5, gate_index=1)                # fully blind: no detections
    assert est.gate_position is not None, "cap retired but nothing re-promoted"
    assert math.dist(est.gate_position, real_c) < 1.5, (
        f"blind phantom not replaced by the real cluster: {est.gate_position}"
    )
    # The phantom's sightings return: the backstop must refuse to re-anchor it.
    est = f.run(1.0, gate_index=1, detect=_sighting(phantom_c, conf=0.5))
    assert math.dist(est.gate_position, real_c) < 1.5, (
        f"retired phantom re-anchored: {est.gate_position}"
    )


def test_probation_absolute_cap_spares_blackout_then_confirmed_anchor():
    """A real promotion whose fixes arrive after a through-gate-length
    blackout must survive the absolute cap (guards the flagship's 1.5 s
    injected dropout spanning a handover)."""
    real_c = (17.0, 5.0, -1.0)
    real_n = (1.0, 0.0, 0.0)
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())
    f.run(0.6, detect=_sighting(real_c, conf=0.5))
    est = f.run(0.05, gate_index=1)               # handover -> promote real_c
    assert math.dist(est.gate_position, real_c) < 1.0
    f.run(1.5, gate_index=1)                      # blackout
    est = f.run(3.5, gate_index=1, detect=_sighting(real_c, real_n, conf=0.7))
    assert est.gate_position is not None
    assert math.dist(est.gate_position, real_c) < 1.0, (
        f"confirmed anchor lost past the absolute cap: {est.gate_position}"
    )
    assert est.fix_age_s is not None and est.fix_age_s < 0.2


def test_probation_vision_live_path_unchanged():
    """Detections flowing but landing unassociated: the vision-live clock
    ticks and must retire the phantom at ~anchor_probation_s (2 s), well
    before the 4 s absolute cap."""
    f = _Feeder()
    phantom_c, real_c = _promote_run13_shape(f)

    # Keep sighting the REAL gate: unassociated with the phantom anchor
    # (>6 m away), so no fixes confirm it, but vision stays live.
    est = f.run(3.0, gate_index=1, detect=_sighting(real_c, conf=0.5))
    assert est.gate_position is not None
    assert math.dist(est.gate_position, real_c) < 1.5, (
        f"vision-live probation failed to swap phantom for real: {est.gate_position}"
    )
    assert est.fix_age_s is not None and est.fix_age_s < 0.5, (
        "fixes should flow once the real cluster is anchored"
    )


def test_detection_age_tracks_raw_detector_activity():
    """detection_age_s (§13.16) ages the last RAW detection — accepted or
    rejected alike — and diverges from fix_age_s exactly when sightings flow
    but land unassociated (the discriminator the blind-search exit needs)."""
    f = _Feeder()
    est = f.run(1.5)
    assert est.detection_age_s is None, "no detection ever -> None"
    est = f.run(1.0, detect=_gate0_detect())      # anchored, fixes flowing
    assert est.detection_age_s is not None and est.detection_age_s < 0.1
    # Sightings of a far unassociated blob: rejected (fix_age grows) but SEEN
    # (detection_age stays fresh).
    est = f.run(1.0, detect=_sighting((30.0, 15.0, -1.0), conf=0.5))
    assert est.detection_age_s < 0.1
    assert est.fix_age_s > 0.5, "far sightings should not have been accepted"
    # Full blindness: both ages grow together.
    est = f.run(1.0)
    assert est.detection_age_s > 0.9


# ---- wrong-gate handling (§13.17: displacement, blacklist, fluke, det gate) -----


def test_detection_age_ignores_garbage_class_detections():
    """§13.17: 60-130 m pseudo-detections (and sub-confidence blobs) must not
    count as "the camera sees something" — they disarmed run 33's
    blind-search exit for 18+ s."""
    f = _Feeder()
    f.run(1.5)
    est = f.run(1.0, detect=_gate0_detect())
    assert est.detection_age_s is not None and est.detection_age_s < 0.1
    est = f.run(2.0, detect=_sighting((70.0, 30.0, -2.0), conf=0.5))
    assert est.detection_age_s > 1.9, "beyond-range garbage refreshed detection_age"
    est = f.run(1.0, detect=_sighting((20.0, 8.0, -1.0), conf=0.05))
    assert est.detection_age_s > 2.9, "sub-confidence garbage refreshed detection_age"
    est = f.run(0.5, detect=_sighting((20.0, 8.0, -1.0), conf=0.5))
    assert est.detection_age_s < 0.1, "a quality sighting must refresh it"


def test_wrong_gate_plane_crossing_drops_and_blacklists_the_anchor():
    """§13.17 (attempt 32's endgame): crossing the anchored plane ON FRESH
    FIXES with the index frozen proves the anchor is a real-but-wrong gate.
    It must be dropped (not retired) and blacklisted for THIS index; the
    blacklist clears at the next handover."""
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchor (10,0,0), confirmed
    # Fly through the plane on fresh fixes (true pose past x=10, index frozen).
    for i in range(1, 25):
        f.run(0.1, detect=_gate0_detect(p_true=(0.5 * i, 0.0, 0.0)))
    est = f.est
    assert est.gate_position is not None and est.position[0] > 10.5, (
        f"setup: estimate must have crossed the plane on fixes: {est.position}"
    )
    # Hold past the plane WITH fixes flowing (attempt 32's exact shape: the
    # wrong gate keeps supplying accepted fixes) — the timer must fire anyway.
    est = f.run(2.0, detect=_gate0_detect(p_true=(12.0, 0.0, 0.0)))
    assert est.gate_position is None, (
        f"wrong-gate anchor survived the frozen-index crossing: {est.gate_position}"
    )
    # Its sightings continue: the per-index blacklist must refuse to re-anchor.
    est = f.run(1.0, detect=_gate0_detect(p_true=(12.0, 0.0, 0.0)))
    assert est.gate_position is None, (
        f"blacklisted wrong gate re-anchored for the same index: {est.gate_position}"
    )
    # Handover clears the blacklist — a LATER index may need this very gate.
    # Tolerance covers the ~2 m datum drift accumulated while un-anchored.
    est = f.run(1.0, gate_index=1, detect=_gate0_detect(p_true=(12.0, 0.0, 0.0)))
    assert est.gate_position is not None and math.dist(est.gate_position, GATE0_C) < 3.0, (
        f"blacklist failed to clear at handover: {est.gate_position}"
    )


def test_displacement_takes_substantially_nearer_credible_cluster():
    """§13.17 (the idx-6→7 wall): a wrong-but-real anchor keeps accepting
    fixes forever; a heavily-sighted FRESH cluster ≥5 m nearer must displace
    it — once per index."""
    far_c = (25.0, 5.0, -1.0)
    near_c = (14.0, -3.0, -1.0)
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_sighting(far_c, conf=0.7))
    assert math.dist(f.est.gate_position, far_c) < 1.0

    def both(fid, t_us):
        return _sighting(far_c, conf=0.7)(fid, t_us) + _sighting(near_c, conf=0.7)(fid, t_us)

    est = f.run(1.5, detect=both)
    assert math.dist(est.gate_position, near_c) < 1.0, (
        f"nearer credible cluster failed to displace the far anchor: {est.gate_position}"
    )

    # Once per index: an even nearer credible cluster must NOT displace again.
    def more(fid, t_us):
        return (_sighting(near_c, conf=0.7)(fid, t_us)
                + _sighting((7.0, 0.0, -1.0), conf=0.7)(fid, t_us))

    est = f.run(1.5, detect=more)
    assert math.dist(est.gate_position, near_c) < 1.0, (
        f"displacement fired twice for one index: {est.gate_position}"
    )


def test_displacement_rejects_marginal_and_thin_clusters():
    """The §13.11 fragment family sits ~2.6 m nearer and decoy clusters carry
    ≤9 sightings — neither may displace a healthy anchor (margin 5 m, count
    floor 10)."""
    far_c = (25.0, 5.0, -1.0)
    marginal_c = (21.5, 4.0, -1.0)                # only ~3.6 m nearer
    thin_c = (12.0, -2.0, -1.0)                   # much nearer, sparse support
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_sighting(far_c, conf=0.7))

    def with_marginal(fid, t_us):
        return (_sighting(far_c, conf=0.7)(fid, t_us)
                + _sighting(marginal_c, conf=0.7)(fid, t_us))

    est = f.run(1.5, detect=with_marginal)
    assert math.dist(est.gate_position, far_c) < 1.0, (
        f"a <5 m-nearer cluster displaced the anchor: {est.gate_position}"
    )

    thin_every = [0]

    def with_thin(fid, t_us):
        dets = _sighting(far_c, conf=0.7)(fid, t_us)
        thin_every[0] += 1
        if thin_every[0] % 8 == 0:                # fresh but never 10 in-window
            dets += _sighting(thin_c, conf=0.7)(fid, t_us)
        return dets

    est = f.run(1.5, detect=with_thin)
    assert math.dist(est.gate_position, far_c) < 1.0, (
        f"a thin cluster displaced the anchor: {est.gate_position}"
    )


def test_fluke_handover_retires_the_crossing_position():
    """§13.17 (attempt 32): the index advanced while the pursued anchor was
    far away — the sim confirmed a gate at the DRONE's position, and that
    position must enter the backstop or its back face re-anchors seconds
    later (measured: anchor #2 of the endgame tour was the just-crossed
    gate)."""
    wrong_c = (24.0, 12.0, -1.0)
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_sighting(wrong_c, conf=0.7))
    assert math.dist(f.est.gate_position, wrong_c) < 1.0

    # Drive the estimate to ~(12,2) on fixes of the wrong anchor.
    def moving(x, y):
        def detect(fid, t_us):
            return [_detection((x, y, 0.0), Q_LEVEL, wrong_c, GATE0_N, fid, t_us, conf=0.7)]
        return detect

    for i in range(1, 25):
        f.run(0.1, detect=moving(0.5 * i, i / 12.0))
    assert f.est.position[0] > 10.5

    # The sim says a gate was crossed HERE; the anchor is 12+ m away.
    f.run(0.05, gate_index=1)
    # A gate right at the crossing point (its back face) must not anchor.
    est = f.run(1.5, gate_index=1, detect=_sighting((13.0, 2.5, -1.0), conf=0.7))
    assert est.gate_position is None or math.dist(est.gate_position, (13.0, 2.5, -1.0)) > 2.0, (
        f"back face of the fluke-crossed gate re-anchored: {est.gate_position}"
    )


# ---- course-memory promotion prior (§13.18) --------------------------------------


def test_hint_prior_promotes_thin_fresh_gate_at_handover():
    """§13.18 (the measured idx-6→7 field): at a blind-turn handover the TRUE
    next gate is the freshest, thinnest cluster (n=3, age 0.1 s — floored)
    while a one-ahead gate carries 10x the count. A course-memory leg hint
    must pick the true gate instantly, count floor overridden."""
    true_c = (17.0, -9.0, -1.0)
    ahead_c = (25.0, 10.0, -1.0)
    f = _Feeder({"course_hints_legs": {"1": [7.0, -9.0, -1.0]}})  # pred: gate0+leg
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())            # anchor gate0 at (10,0,0)

    thin_every = [0]

    def both(fid, t_us):
        dets = _sighting(ahead_c, conf=0.6)(fid, t_us)
        thin_every[0] += 1
        if thin_every[0] % 8 == 0:                # thin but FRESH (§13.20)
            dets += _sighting(true_c, conf=0.6)(fid, t_us)
        return dets

    f.run(1.0, detect=both)                       # ahead ~33, true ~4 (floored)
    est = f.run(0.1, gate_index=1)
    assert est.gate_position is not None
    assert math.dist(est.gate_position, true_c) < 1.0, (
        f"hint prior failed to promote the true gate: {est.gate_position}"
    )


def test_hint_never_blesses_a_stale_fragment():
    """§13.20 (run 57): a STALE fragment sitting near the prediction must
    not be hint-promoted — the exemption is for gates being seen NOW; the
    fresh real gate (farther from the prediction but within tol) wins."""
    junk_c = (17.2, -8.7, -1.2)                   # 0.4 m from pred, goes stale
    real_c = (19.0, -10.5, -1.5)                  # 2.5 m from pred, fresh
    f = _Feeder({"course_hints_legs": {"1": [7.0, -9.0, -1.0]}})
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())

    junk_left = [5]

    def junk_burst(fid, t_us):
        if junk_left[0] > 0:
            junk_left[0] -= 1
            return _sighting(junk_c, conf=0.6)(fid, t_us)
        return []

    f.run(0.3, detect=junk_burst)                 # junk cluster forms...
    f.run(1.3, detect=_sighting(real_c, conf=0.6))  # ...then goes stale
    est = f.run(0.1, gate_index=1)
    assert est.gate_position is not None
    assert math.dist(est.gate_position, real_c) < 1.0, (
        f"stale near-prediction fragment was hint-promoted: {est.gate_position}"
    )


def test_hint_absent_is_noop_and_insane_candidates_blocked():
    """Without a hint, promotion is exactly §13.16 doctrine (count floor
    drops the thin cluster, the heavy candidate wins). WITH a hint that
    matches nothing, §13.23's sanity cap applies: a candidate wildly far
    from the prediction must NOT promote (run 64 latched fresh junk 17 m
    from the predicted gate and flew backwards) — but a candidate within
    vio_hint_sane_m of the prediction still promotes normally."""
    thin_c = (17.0, -9.0, -1.0)
    heavy_c = (25.0, 10.0, -1.0)
    for hints, expect_heavy in (
        ({}, True),                                            # no hint: unchanged
        ({"course_hints_legs": {"1": [30.0, 30.0, 0.0]}}, False),  # insane: blocked
        ({"course_hints_legs": {"1": [22.0, 15.0, 0.0]}}, True),   # sane-but-unmatched
    ):
        f = _Feeder(hints)
        f.run(1.5)
        f.run(1.0, detect=_gate0_detect())

        thin_left = [4]

        def both(fid, t_us, thin_left=thin_left):
            dets = _sighting(heavy_c, conf=0.6)(fid, t_us)
            if thin_left[0] > 0:
                thin_left[0] -= 1
                dets += _sighting(thin_c, conf=0.6)(fid, t_us)
            return dets

        f.run(1.0, detect=both)
        est = f.run(0.1, gate_index=1)
        if expect_heavy:
            assert est.gate_position is not None, f"hints={hints}: no promotion"
            assert math.dist(est.gate_position, heavy_c) < 1.0, (
                f"hints={hints}: wrong promotion: {est.gate_position}"
            )
        else:
            assert est.gate_position is None, (
                f"hints={hints}: promoted {est.gate_position} despite the "
                f"sanity cap (prediction far from every candidate)"
            )


# ---- look-through handover ------------------------------------------------------

GATE1_C = (20.0, 5.0, 0.0)
GATE1_N = (0.9701425, 0.2425356, 0.0)   # unit, toward next leg


def test_look_through_candidate_promotes_on_index_increment():
    f = _Feeder()
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())

    def both(fid, t_us):
        return (_gate0_detect()(fid, t_us)
                + [_detection((0.0, 0.0, 0.0), Q_LEVEL, GATE1_C, GATE1_N,
                              fid, t_us, conf=0.5)])

    est = f.run(1.0, detect=both)
    # Look-through sightings must not perturb the current-gate estimate.
    assert math.dist(est.position, (0, 0, 0)) < 0.1
    assert math.dist(est.gate_position, GATE0_C) < 0.4

    # Authoritative pass confirmation arrives: the candidate promotes at once.
    est = f.run(0.1, gate_index=1)
    assert est.gate_index == 1
    assert est.gate_position is not None
    assert math.dist(est.gate_position, GATE1_C) < 0.6, est.gate_position

    # And corrections continue against the new anchor through a blackout.
    f.run(1.0)                                     # through-gate blackout
    est = f.run(1.5, detect=lambda fid, t_us: [
        _detection((0.0, 0.0, 0.0), Q_LEVEL, GATE1_C, GATE1_N, fid, t_us, conf=0.7)])
    assert est.fix_age_s < 0.2
    assert math.dist(est.position, (0, 0, 0)) < 0.15


# ---- §8.4 scale check -----------------------------------------------------------


@pytest.mark.parametrize("scale", [1.0, 1.2])
def test_scale_check_recovers_range_scale(scale):
    """A wrong assumed gate size scales every PnP range; the dead-reckoned
    comparison must measure the factor instead of silently absorbing it.

    The motion profile matters: acceleration hard enough to fall OUTSIDE the
    attitude filter's trust gate (like a real launch), then a steady cruise.
    A sustained gentle push INSIDE the gate is the filter's documented
    unobservable hole — it tilts the attitude estimate and G*eps pollutes the
    dead-reckoned yardstick (that error budget is what bounds the method's
    accuracy on the real sim; recorded in sim_findings2 §8.4)."""
    f = _Feeder()
    f.run(1.5)

    p = [0.0, 0.0, 0.0]
    v = [0.0, 0.0, 0.0]

    def advance(seconds, ax):
        steps = int(round(seconds * 1e6 / IMU_DT_US))
        for i in range(steps):
            f.t_us += IMU_DT_US
            dt = IMU_DT_US / 1e6
            v[0] += ax * dt
            p[0] += v[0] * dt
            dets = []
            if i % 3 == 0:
                f.frame_id += 1
                dets = [_detection(tuple(p), Q_LEVEL, (12.0, 0.0, 0.0), GATE0_N,
                                   f.frame_id, f.t_us, scale=scale)]
            f.est = f.vio.update(_snap(f.t_us, (ax, 0.0, -G)), dets)

    advance(0.4, 3.0)   # |a| ~ 10.3: untrusted, attitude untouched
    advance(4.0, 0.0)   # cruise at 1.2 m/s
    stats = f.vio.scale_stats()
    assert "inner" in stats, "no scale pairs accumulated during the approach"
    ratio, weight = stats["inner"]
    assert weight > 0.1, f"not enough range change to trust the ratio: {weight}"
    assert ratio == pytest.approx(scale, abs=0.08), \
        f"scale check must read ~{scale}: got {ratio:.3f}"


# ---- DetectionRelay (pipeline plumbing) -----------------------------------------


class _CountingPerception:
    def __init__(self):
        self.calls: list[int] = []

    def process_frame(self, frame_id, image, sim_time_ns, state):
        self.calls.append(frame_id)
        return [_detection((0.0, 0.0, 0.0), Q_LEVEL, GATE0_C, GATE0_N,
                           frame_id, sim_time_ns // 1000)]


def test_relay_dedupes_doubled_frames_and_drains_once():
    per = _CountingPerception()
    relay = DetectionRelay(per)
    snap = _snap(1_000_000)
    # The measured stream: every frame transmitted (and reassembled) twice,
    # plus an out-of-order straggler duplicate.
    for fid in (7, 7, 8, 8, 7):
        relay.process(fid, None, fid * 1000, snap)
    assert per.calls == [7, 8], f"detector must run once per unique frame: {per.calls}"

    dets = relay.drain()
    assert [d.frame_id for d in dets] == [7, 8]
    assert relay.drain() == [], "drain must hand over each detection exactly once"


def test_relay_buffer_is_bounded():
    per = _CountingPerception()
    relay = DetectionRelay(per, max_frames=4)
    snap = _snap(1_000_000)
    for fid in range(20):
        relay.process(fid, None, fid * 1000, snap)
    dets = relay.drain()
    assert len(dets) == 4, "a stalled loop must drop oldest frames, not back up"
    assert [d.frame_id for d in dets] == [16, 17, 18, 19]


def test_relay_survives_frame_id_reset():
    per = _CountingPerception()
    relay = DetectionRelay(per)
    snap = _snap(1_000_000)
    for fid in (100, 100, 101, 101):
        relay.process(fid, None, fid * 1000, snap)
    for fid in (0, 0, 1, 1):   # sim restart: ids start over
        relay.process(fid, None, fid * 1000, snap)
    assert per.calls == [100, 101, 0, 1]


def test_hint_repair_swaps_to_cluster_nearer_the_prediction():
    """§13.23 (the g4 portal trap, attempts 62/65/72): a wrong object 3-4 m
    lateral of the hint prediction is promoted at handover and keeps fresh
    fixes forever — staleness re-anchor and nearer-to-drone displacement can
    never fire. A fresh ready cluster meaningfully nearer the PREDICTION
    must take the anchor over, once per index."""
    # Separation must exceed the association tolerance (~2.6 m at this
    # range) or the interloper's detections are ABSORBED into the anchor
    # and no cluster ever forms — the blended-anchor variant of the trap.
    wrong_c = (25.0, 10.0, 0.0)  # 5.0 m from the prediction (25, 5, 0)
    real_c = (25.0, 5.0, 0.0)    # on it
    f = _Feeder({"course_hints_legs": {"1": [15.0, 5.0, 0.0]}})
    f.run(1.5)
    f.run(1.0, detect=_gate0_detect())
    f.run(0.1, gate_index=1)                       # handover; prediction live
    f.run(1.0, detect=_sighting(wrong_c, conf=0.7))
    est = f.run(0.1)
    assert est.gate_position is not None
    assert math.dist(est.gate_position, wrong_c) < 1.0, "setup: wrong promoted"

    def both(fid, t_us):
        return (_sighting(wrong_c, conf=0.7)(fid, t_us)
                + _sighting(real_c, conf=0.7)(fid, t_us))

    est = f.run(1.5, detect=both)
    assert math.dist(est.gate_position, real_c) < 1.0, (
        f"hint repair failed to swap to the near-prediction cluster: "
        f"{est.gate_position}"
    )


def test_anchor_centre_clamped_above_floor():
    """§13.23 (attempt 73): a below-floor anchor centre is physically
    impossible for a 1.5 m aperture gate — the g4 PnP bias measured z=+0.1
    and the through-aim flew into the bottom bar. Promotion clamps z."""
    low_c = (10.0, 0.0, 0.4)   # 0.4 BELOW the pad datum
    f = _Feeder({"vio_anchor_min_centre_m": 0.55})
    f.run(1.5)

    def detect(fid, t_us):
        return [_detection((0.0, 0.0, 0.0), Q_LEVEL, low_c, GATE0_N, fid, t_us)]
    est = f.run(1.0, detect=detect)
    assert est.gate_position is not None
    assert est.gate_position[2] <= -0.55 + 1e-6, (
        f"anchor centre below the physical floor clamp: {est.gate_position}"
    )
