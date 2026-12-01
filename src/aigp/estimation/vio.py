"""Gate-anchored vision-inertial estimation (VQ2 Phase 4).

Position and velocity are NOT observable from the IMU (docs/plan2.md §1):
double integration diverges in seconds, so every spatial fix comes from the
camera. The estimator therefore dead-reckons IMU specific force between gate
sightings and re-anchors on every accepted detection — gate-anchored, not
global. No SLAM, no map: one gate anchor at a time, plus a candidate cluster
for the next gate seen through the current aperture.

Frame ("L", local NED): gravity-aligned via the Phase 2 AttitudeFilter, yaw
datum = the filter's relative-yaw zero, origin = the drone's position when the
filter first converges. The origin/datum are arbitrary but CONSISTENT; what a
single square gate sighting observes is pose relative to the gate (position in
the gate's frame + heading relative to the gate normal), so the anchor is
fixed in L from the estimate at first sighting and every later fix corrects
drone-vs-anchor. Absolute L-vs-world offset is unobservable by construction
and irrelevant to guidance, which is gate-relative.

Correction model — a two-body scalar-covariance blend (the "simple EKF" the
plan allows; resist building more):

  * innovation = measured relative gate position minus predicted, in L;
  * the drone takes fraction sigma_p^2/S of it, the anchor sigma_g^2/S
    (S = sigma_p^2 + sigma_g^2 + r^2). Freshly anchored from one long-range
    PnP sample, the anchor is the uncertain body and absorbs most of the
    correction (averaging PnP noise down the approach); after a vision
    blackout the drone is the uncertain body and gets re-anchored. Velocity
    takes a scaled share of the position innovation so fixes also arrest
    velocity drift;
  * yaw: the measured gate-normal heading vs the anchored gate yaw, same
    two-body split, per-fix step capped. Yaw about gravity is unobservable
    from the IMU (no magnetometer) — gate sightings are its only correction.

Association before correction: an accepted detection must land within an
innovation gate of the anchor. This — not confidence — is what rejects the
"E" signage decoy (a real red frame at ~30 m, sim_findings2 §5) and the rare
merged-ring range outlier. Unassociated detections feed candidate clusters;
`active_gate_index` (authoritative, ~4 Hz) triggers handover, promoting the
look-through cluster accumulated during the approach so the through-gate
blackout hands over cleanly to the next gate's first sighting.

Staleness: `stale` keeps its link-health meaning (IMU/attitude dead — the
controller zero-rates at hover on it) and is NEVER set by vision gaps, or the
through-gate blackout would drop control mid-crossing. Vision health is
exposed separately as `fix_age_s` and `position_sigma_m`.

Scale (sim_findings2 §8.4): the gate sizes behind PnP range are ASSUMED.
Between consecutive accepted fixes the PnP range change is regressed against
the IMU-propagated range change, per square ("inner"/"outer") — a wrong
assumed size shows up as `scale_stats()` ratio != 1 instead of silent bias.

Threading: `update()` runs on the 90 Hz pipeline loop only. The vision thread
gets attitude through `attitude_view()`, a read-only AttitudeSource returning
the latest published AttitudeEstimate under a lock — the mutable
AttitudeFilter itself is never shared across threads.
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass

# NOTE: aigp.estimation.__init__ defines StateEstimate BEFORE importing this
# module, so the circular import resolves against the partially-initialised
# package (same pattern as aigp.perception / gate_detector).
from aigp.estimation import StateEstimate
from aigp.estimation.attitude import AttitudeEstimate, AttitudeFilter
from aigp.perception import GateDetection, camera_vec_to_body
from aigp.state.vehicle_state import VehicleState, quat_to_rpy

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]  # w, x, y, z

_ZERO: Vec3 = (0.0, 0.0, 0.0)
_IDENTITY_QUAT: Quat = (1.0, 0.0, 0.0, 0.0)


def _wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _quat_mul(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _yaw_quat(psi: float) -> Quat:
    return (math.cos(psi / 2.0), 0.0, 0.0, math.sin(psi / 2.0))


def _rot_body_to_world(q: Quat, v: Vec3) -> Vec3:
    w, x, y, z = q
    vx, vy, vz = v
    return (
        (1 - 2 * (y * y + z * z)) * vx + 2 * (x * y - z * w) * vy + 2 * (x * z + y * w) * vz,
        2 * (x * y + z * w) * vx + (1 - 2 * (x * x + z * z)) * vy + 2 * (y * z - x * w) * vz,
        2 * (x * z - y * w) * vx + 2 * (y * z + x * w) * vy + (1 - 2 * (x * x + y * y)) * vz,
    )


@dataclass
class _Anchor:
    """The current gate, fixed in the local frame at anchoring."""

    index: int  # active_gate_index this anchor serves
    pos: list[float]  # centre in L [m]
    yaw: float  # heading of the gate normal in L [rad]
    sigma_m: float
    sigma_yaw: float


class _Cluster:
    """Running mean of mutually consistent unassociated sightings."""

    __slots__ = ("count", "last_t_us", "nx", "ny", "px", "py", "pz")

    def __init__(self, pos: Vec3, nx: float, ny: float, t_us: int) -> None:
        self.px, self.py, self.pz = pos
        self.nx, self.ny = nx, ny
        self.count = 1
        self.last_t_us = t_us

    def mean(self) -> Vec3:
        return (self.px / self.count, self.py / self.count, self.pz / self.count)

    def add(self, pos: Vec3, nx: float, ny: float, t_us: int) -> None:
        self.px += pos[0]
        self.py += pos[1]
        self.pz += pos[2]
        self.nx += nx
        self.ny += ny
        self.count += 1
        self.last_t_us = t_us


class _AttitudeView:
    """Read-only AttitudeSource for the vision thread (duck-types the
    GateDetector `attitude=` contract). Never touches the filter — it returns
    whatever estimate the 90 Hz loop last published."""

    def __init__(self, vio: VisualInertialEstimator) -> None:
        self._vio = vio

    def update(self, vehicle_state: VehicleState) -> AttitudeEstimate | None:
        return self._vio.latest_attitude()


class VisualInertialEstimator:
    """IMU propagation + gate-detection fixes -> flyable StateEstimate.

    Constructor takes the shared `[estimation]` dict (AttitudeFilter reads its
    own keys from the same dict — all VIO keys are `vio_`-prefixed to avoid
    collisions); every knob has a code default so an empty section works.
    """

    def __init__(self, params: dict | None = None) -> None:
        p = dict(params or {})
        self._filter = AttitudeFilter(p)
        self.gravity = float(p.get("gravity", 9.81))
        # Propagation noise: position drift comes from attitude error x g plus
        # accel scale/bias — sigma_v grows at qa, sigma_p integrates sigma_v.
        self.qa = float(p.get("vio_qa", 0.35))  # [m/s^2]
        self.qyaw = float(p.get("vio_qyaw", 0.004))  # [rad/s]
        self.max_dt = float(p.get("vio_max_dt", 0.5))  # coast beyond [s]
        # Measurement noise: PnP translation error scales with range (Phase 3:
        # p50 ~1.7 % of range); low confidence inflates it.
        self.meas_base_m = float(p.get("vio_meas_base_m", 0.12))
        self.meas_frac = float(p.get("vio_meas_frac", 0.03))
        self.yaw_meas_rad = float(p.get("vio_yaw_meas_rad", 0.15))
        # Velocity share of a position innovation: the innovation accrued over
        # the gap since the previous accepted fix, so it converts to velocity
        # as zeta/gap (floored — at 30 Hz tracking the per-fix zeta is mostly
        # measurement noise), damped by vel_gain and capped per fix. The
        # uncapped/unscaled form measurably overshoots speed by ~0.5 m/s at
        # every post-turn re-acquisition, which is the dominant through-gate
        # drift term.
        self.vel_gain = float(p.get("vio_vel_gain", 0.6))
        self.vel_gap_floor_s = float(p.get("vio_vel_gap_floor_s", 0.33))
        self.vel_step_max = float(p.get("vio_vel_step_max", 0.35))  # [m/s]
        self.max_yaw_step = float(p.get("vio_max_yaw_step_rad", 0.15))
        # Association gate (rejects the E-decoy and mismatched gates). The
        # sigma term is CAPPED: after a long blind window sigma alone would
        # open the gate past the spacing between consecutive gates, and a
        # sighting of the NEXT gate then associates with the current anchor —
        # one such fix confidently drags the whole estimate a gate forward
        # (measured: rel error 2.8 m -> 20 m in one correction burst, Phase 5
        # course test). The cap must sit below any plausible gate spacing.
        self.assoc_base_m = float(p.get("vio_assoc_base_m", 1.0))
        self.assoc_sigma = float(p.get("vio_assoc_sigma", 3.0))
        self.assoc_frac = float(p.get("vio_assoc_frac", 0.05))
        self.assoc_tol_max = float(p.get("vio_assoc_tol_max_m", 6.0))
        # Anchoring: consistent-sighting requirement (never anchor on a single
        # frame, never on the low-confidence decoy). The range cap sits at 45 m
        # — the live gate-4 stall (sim_findings2 §13) was the old 25 m cap
        # discarding 70 genuine sightings of a gate at ~32 m; what actually
        # rejects far decoys is the height veto + retired backstop below, not
        # range. The cluster merge tolerance scales with range because PnP
        # depth scatter does (az std 3.6 deg at 32 m ~ 2 m — a flat 2 m
        # tolerance shatters a genuine far gate into single-frame clusters).
        self.anchor_range_max_m = float(p.get("vio_anchor_range_max_m", 45.0))
        self.anchor_min_frames = int(p.get("vio_anchor_min_frames", 3))
        self.anchor_min_conf = float(p.get("vio_anchor_min_conf", 0.15))
        self.cluster_tol_m = float(p.get("vio_anchor_cluster_tol_m", 2.0))
        self.cluster_tol_frac = float(p.get("vio_anchor_cluster_tol_frac", 0.08))
        self.cluster_expiry_s = float(p.get("vio_cluster_expiry_s", 8.0))
        self.cluster_max = int(p.get("vio_cluster_max", 8))
        # Count-credibility floor at promotion (sim_findings2 §13.16):
        # nearest-beyond-plane deterministically promoted a ~7-sighting decoy
        # over the 50-97-sighting real gate 3 at the g2->3 handover (runs
        # 18/19) because the decoy was marginally nearer. A candidate
        # competing at promotion must carry at least this fraction of the
        # best-supported candidate's count (always at least
        # anchor_min_frames). Calibrated on the measured fields: drops
        # 7-vs-97 and 7-vs-50 (ratio 0.14), KEEPS 14-vs-62 (run 11's real
        # gate 2, ratio 0.23) and run-9's gate-6 field 23/25/42. Applied
        # BEFORE the beyond-plane preference so the global max still vetoes a
        # thin decoy when the real cluster's plane side is misjudged.
        self.anchor_count_frac = float(p.get("vio_anchor_count_frac", 0.2))
        # Anchor-candidate vetoes (measured against the AI-GP "E" signage
        # decoy, sim_findings2 §13). Height: gate centres sit 0.65-1.7 m above
        # the pad-level floor live (fake_sim up to 2.4), the decoy at ~3.5 m —
        # floor-relative height is the decoy discriminator (confidence is NOT:
        # decoy 0.44 vs gate 0.41). The ceiling splits the 2.4/3.5 gap: real
        # gates keep drift margin, the decoy stays out. The z datum stays
        # roughly floor-true because every anchor in the chain is a real gate.
        self.anchor_height_min_m = float(p.get("vio_anchor_height_min_m", -0.5))
        self.anchor_height_max_m = float(p.get("vio_anchor_height_max_m", 3.0))
        # Visited backstop: reject candidates near RETIRED anchors (and the
        # pad) — kills back-face re-sightings of the just-passed gate and
        # start-area clutter. Deliberately smaller than the 7.7 m minimum
        # measured gate spacing; it must never veto a genuine short-leg next
        # gate, so it does NOT try to catch the decoy (6.4 m out — height
        # does that).
        self.retired_radius_m = float(p.get("vio_retired_radius_m", 5.0))
        # Re-anchoring: the association cap creates a deadlock without this —
        # an anchor wrong (or a datum drifted) beyond the cap rejects every
        # genuine sighting into clusters, and clusters only promote at a
        # handover, so the wrong anchor would hold forever while the planner
        # searches blind. A stale anchor plus a ready cluster within the
        # UNCAPPED sigma gate of the anchor re-anchors the same index (see
        # _try_reanchor for why sigma, not plane side, is the discriminator).
        self.reanchor_s = float(p.get("vio_reanchor_s", 2.5))
        self.reanchor_tol_max = float(p.get("vio_reanchor_tol_max_m", 10.0))
        # Desperate re-anchor tier (sim_findings2 §13.15): the cap above
        # deadlocks MISS recovery — after a wrong-anchor plane crossing every
        # genuine cluster sits one-to-several gate spacings from the junk
        # anchor (measured live, attempt 15: the drone hovered 25 s beside
        # READY height-legal clusters of n=173/102/59, all 12-45 m from the
        # stale anchor, and re-anchor refused every one → guaranteed DNF).
        # Past this many seconds of fix starvation the cap no longer protects
        # anything: it is double the planner's 4 s fix_timeout, so pursuit is
        # long abandoned and there is no mid-leg pursuit left to hijack —
        # re-anchor to the NEAREST admissible ready cluster beyond the
        # previous plane (nearest anywhere if none beyond), cap ignored.
        # Worst case it picks the wrong real gate: a wrong-gate pursuit costs
        # ~10-20 s and re-enters this same recovery; the frozen search it
        # replaces is a certain DNF.
        self.reanchor_desperate_s = float(p.get("vio_reanchor_desperate_s", 8.0))
        # Anchor probation (sim_findings2 §13.12): a freshly promoted anchor
        # that receives ZERO accepted fixes within this window is a phantom —
        # a real gate down-track confirms within frames (a misclustered blob
        # does not; measured: run 13's phantom g3 and the net-replay's (45.8,
        # 15) cluster just grew fix_age forever). The phantom is RETIRED (so
        # it cannot re-promote from rebuilt sightings) and the next-nearest
        # candidate takes over. Window must outlive a handover yaw slew
        # (~1 s) and the flagship's 1.5 s injected blackout.
        self.anchor_probation_s = float(p.get("vio_anchor_probation_s", 2.0))
        # Absolute probation cap (sim_findings2 §13.16): the vision-live
        # clock above has a measured dead spot — a phantom pursuit can be
        # detector-BLIND (0 raw detections for 20+ s, runs 18/19), freezing
        # the clock and holding the phantom forever. Estimator-time since
        # promotion bounds it regardless. Real anchors confirm within
        # ~0.04 s of vision (run 9) and the through-gate blackout is ~1.5 s
        # at 3 m/s, so 4 s only ever catches promotions that vision either
        # contradicted or never saw again. Also the backstop for decoys the
        # count floor cannot separate (run 13: decoy n=5 vs real n=21,
        # ratio 0.24 — inside the floor's keep zone). Upper bound: the cap
        # must fire while the REAL cluster is still promotable — clusters
        # expire 8 s after their last sighting and the real gate was last
        # fed up to ~4.5 s BEFORE the phantom promotion in every measured
        # field (run 13: 4.0 s), so 4.0 lost the race by 0.05 s (measured,
        # replay round 2) and 3.5 wins it with margin.
        self.anchor_probation_max_s = float(p.get("vio_anchor_probation_max_s", 3.5))
        # Anchor displacement (sim_findings2 §13.17): at a blind-turn handover
        # the true next gate can have ZERO sightings (invisible until the
        # drone turns onto the leg) and promotion correctly picks a
        # real-but-later gate on a similar bearing — which then supplies
        # accepted fixes forever, so neither probation nor re-anchoring can
        # ever displace it (both deep 2026-08-01 runs died exactly here at
        # idx-6→7 while the REAL gate 7 built an n=72 cluster 8 m nearer).
        # A ready, fresh, count-credible, admissible cluster ≥ margin NEARER
        # to the drone than the current anchor (and beyond the previous
        # plane) replaces it — once per index, and only while the anchor
        # plane is still ≥ displace_min_plane_m away (never a near-plane
        # swap). The margin sits above the §13.11 fragment offset family
        # (~2.6 m measured) and the count floor above every measured decoy
        # cluster (≤9 sightings); the outgoing anchor is dropped WITHOUT
        # retiring — it is a real gate some later index may need.
        self.displace_margin_m = float(p.get("vio_displace_margin_m", 5.0))
        self.displace_min_plane_m = float(p.get("vio_displace_min_plane_m", 6.0))
        self.displace_min_count = int(p.get("vio_displace_min_count", 10))
        self.displace_fresh_s = float(p.get("vio_displace_fresh_s", 1.0))
        # Wrong-gate classification (§13.17): crossing the anchored plane ON
        # FRESH FIXES without the sim advancing the index means the anchor is
        # a real gate that is not the sequence-active one (frame-confirmed:
        # attempt 32 aperture-crossed four such gates). The anchor position is
        # blacklisted for THIS index (cleared at handover — a later index may
        # legitimately anchor the same gate) and the anchor dropped without
        # retiring. Confirm window must outlive the 4 Hz status quantization
        # plus est error at the plane; fresh-fix gate keeps post-crash
        # estimator fiction from ever qualifying.
        self.wrong_gate_s = float(p.get("vio_wrong_gate_s", 1.5))
        self.wrong_gate_fix_age_s = float(p.get("vio_wrong_gate_fix_age_s", 0.5))
        # detection_age_s quality gate (§13.16 deferred, §13.17 measured
        # biting: run 33's hopeless search ran 18+ s because 60-130 m garbage
        # pseudo-detections disarmed the blind-search exit). Only detections
        # inside the anchorable range with anchorable confidence count as
        # "the camera sees something".
        self.det_seen_max_range_m = float(p.get("vio_det_seen_max_range_m", 45.0))
        self.det_seen_min_conf = float(p.get("vio_det_seen_min_conf", 0.15))
        # Course-memory promotion prior (§13.18, owner-approved fair play:
        # self-measured leg vectors from OUR OWN past bundles, injected by
        # run_vq2 from config/course_hints.toml). At a promotion for gate k,
        # candidates within hint_tol of (previous crossing + leg_k) are
        # preferred AND exempt from the count floor — the §13.17 idx-6→7
        # field had the real gate at n=3/age 0.1 s when the handover fired
        # (floored, invisible until then) while a one-ahead gate carried
        # n=33; the prior picks the right one instantly instead of waiting
        # for displacement. SOFT: with no hint, or no candidate near the
        # prediction, behaviour is exactly unchanged.
        # Tolerance calibration (§13.20): 6.0 measurably ADMITTED the
        # short-high junk-fragment family — run 57 promoted a phantom 4.9 m
        # from the prediction at the g1→2 handover (count floor exempted!)
        # and the 8.2 m leg at 4 m/s has no time to fix it (probation 2 s +
        # grace 0.9 s > 2.05 s leg). 4.0 excludes that family while keeping
        # the widest measured REAL hint hit (run 31's gate 7 at 3.4 m off a
        # n=2-run leg prediction).
        self.hint_tol_m = float(p.get("vio_hint_tol_m", 4.0))
        # Hint SANITY cap (§13.23, from run 64): the soft fallback above is
        # correct when no hint exists — but WITH a hint, promoting a cluster
        # wildly far from the prediction is worse than not promoting (run 64
        # latched fresh junk 17 m from the predicted gate 2 and flew
        # BACKWARDS; fail-fast search is the cheaper outcome, per the owner
        # no-recovery directive). Candidates beyond this radius from an
        # existing prediction are inadmissible for ordinary promotion.
        # Generous vs hint_tol because leg medians are only good to a few
        # metres (n=2 legs) — this is a sanity bound, not an association.
        self.hint_sane_m = float(p.get("vio_hint_sane_m", 10.0))
        # Continuous hint repair (§13.23, see _try_hint_repair): a fresh
        # ready cluster must beat the current anchor's distance-to-prediction
        # by this margin (and itself sit within hint_tol) to take over.
        self.hint_repair_margin_m = float(p.get("vio_hint_repair_margin_m", 1.5))
        # Physical floor for an anchor CENTRE (§13.23, attempt 73): a
        # floor-sitting gate's 1.5 m aperture centre cannot sit below
        # ~0.55 m over the floor, yet the g4 anchors measured z = +0.1/+0.5
        # (BELOW the pad datum — a PnP bias on that occluded low gate), so
        # the through-aim flew the drone into the bottom bar region and the
        # adjacent jet. Clamped at promotion and after every correction;
        # inert when the z-datum has drifted upward (clamp is one-sided).
        self.anchor_min_centre_m = float(p.get("vio_anchor_min_centre_m", 0.55))
        self._hint_legs: dict[int, Vec3] = {}
        for key, leg in (p.get("course_hints_legs") or {}).items():
            self._hint_legs[int(key)] = (float(leg[0]), float(leg[1]), float(leg[2]))
        self.imu_stale_s = float(p.get("vio_imu_stale_s", 0.5))
        # Real capture->correction latency is transport + detector + queue: a
        # loaded machine measurably pushes it past 150 ms, and every
        # uncompensated millisecond costs v*dt of innovation bias at speed.
        # The plausibility window in _apply_detection still fences off a
        # timebase mismatch, so the clamp itself can afford to be generous.
        self.latency_max_s = float(p.get("vio_latency_max_s", 0.3))

        # Attitude snapshot published for the vision thread.
        self._pub_lock = threading.Lock()
        self._published: AttitudeEstimate | None = None

        # Local-frame state (loop thread only).
        self._initialised = False
        self._t_us: int | None = None
        self._imu_seen_mono = 0.0
        self._p = [0.0, 0.0, 0.0]
        self._v = [0.0, 0.0, 0.0]
        self._yaw_off = 0.0
        self._sig_p = 0.2
        self._sig_v = 0.1
        self._sig_yaw = 0.05

        # Attitude history for capture-time rotation of detections: a frame
        # can be 100-200 ms old by the time its detections drain (transport +
        # detector + queue), and rotating with the CURRENT attitude during a
        # ~1 rad/s yaw slew misplaces a 10 m relative vector by up to a metre.
        # ~0.7 s of (imu_time_ns, quat) pairs covers any plausible latency.
        self._att_hist: deque[tuple[int, Quat]] = deque(maxlen=64)

        self._anchor: _Anchor | None = None
        self._clusters: list[_Cluster] = []
        self._race_index: int | None = None
        # Prefer promoting candidates BEYOND the just-passed gate's plane.
        self._prev_plane: tuple[Vec3, Vec3] | None = None  # (point, normal)
        # Retired anchor positions (+ the pad origin) for the visited backstop.
        self._retired: list[Vec3] = [(0.0, 0.0, 0.0)]

        self._fix_t_us: int | None = None
        self._anchor_t_us: int | None = None  # promotion time (confirmation datum)
        self._probation_live_s = 0.0  # VISION-LIVE unconfirmed time (§13.12)
        self._det_seen_t_us: int | None = None  # last QUALITY detection (§13.17 gate)
        self._anchor_support = 0  # origin cluster count + accepted fixes since
        self._displaced_index: int | None = None  # displacement once-per-index guard
        self._hint_repaired_index: int | None = None  # hint-repair once-per-index guard
        self._wrong_gates: list[Vec3] = []  # §13.17 per-index blacklist
        self._cross_t_us: int | None = None  # fresh-fix anchor-plane crossing time
        self._last_dt = 0.0
        self._reanchor_t_us = 0  # cooldown so re-anchoring cannot oscillate
        # Scale check (sim_findings2 §8.4): per-square weighted LS of PnP range
        # change vs DEAD-RECKONED range change between consecutive fixes. The
        # dead-reckoned track (p_dr, v_dr) integrates accel only and is rebased
        # at each anchoring — the corrected v would leak vision scale back into
        # the comparison (fixes drag it toward the scaled velocity), and the
        # whole point is a metric-true yardstick from the accelerometer.
        self._p_dr = [0.0, 0.0, 0.0]
        self._v_dr = [0.0, 0.0, 0.0]
        self._anchor0: list[float] | None = None  # anchor pos frozen at anchoring
        self._scale_num: dict[str, float] = {}
        self._scale_den: dict[str, float] = {}
        self._prev_fix: dict[str, tuple[int, float, float]] = {}  # square -> (t_us, pnp, dr)

    # ---- attitude hand-off to the vision thread ---------------------------------

    def attitude_view(self) -> _AttitudeView:
        return _AttitudeView(self)

    def latest_attitude(self) -> AttitudeEstimate | None:
        with self._pub_lock:
            return self._published

    # ---- diagnostics ------------------------------------------------------------

    def scale_stats(self) -> dict[str, tuple[float, float]]:
        """Per-square (ratio, weight): PnP-range-rate / IMU-range-rate. A value
        away from 1.0 means the assumed gate size for that square is wrong by
        that factor (§8.4). Weight is the accumulated |IMU range change|^2."""
        out = {}
        for sq, den in self._scale_den.items():
            if den > 1e-9:
                out[sq] = (self._scale_num[sq] / den, den)
        return out

    # ---- Estimator protocol -----------------------------------------------------

    def update(self, vehicle_state: VehicleState, detections: list[GateDetection]) -> StateEstimate:
        att = self._filter.update(vehicle_state)
        if att is not None:
            with self._pub_lock:
                self._published = att

        if att is None or not att.converged:
            return StateEstimate(
                position=_ZERO,
                velocity=_ZERO,
                attitude_rpy=att.rpy if att else _ZERO,
                attitude_quat=att.quat if att else _IDENTITY_QUAT,
                angular_velocity=att.body_rates if att else _ZERO,
                stale=True,
                stale_sources=("imu",) if att is None else ("attitude",),
            )

        if not self._initialised:
            self._initialised = True
            self._t_us = att.t_us
            self._imu_seen_mono = time.monotonic()

        q_full = _quat_mul(_yaw_quat(self._yaw_off), att.quat)

        if att.t_us > self._t_us:
            dt = (att.t_us - self._t_us) / 1e6
            self._t_us = att.t_us
            self._imu_seen_mono = time.monotonic()
            self._propagate(q_full, vehicle_state.imu_accel, dt)
            self._att_hist.append((att.t_us * 1000, q_full))
            self._last_dt = dt
        else:
            self._last_dt = 0.0

        idx = vehicle_state.race_status.active_gate_index
        if self._race_index is None:
            self._race_index = idx
        elif idx > self._race_index:
            self._handover(idx)

        for det in detections:
            self._apply_detection(det, q_full)
            # detection_age_s counts QUALITY sightings only (§13.17): the
            # 60-130 m garbage class must not disarm the blind-search exit.
            if (
                det.range_m <= self.det_seen_max_range_m
                and det.confidence >= self.det_seen_min_conf
            ):
                self._det_seen_t_us = self._t_us
        # Probation clock (§13.12): unconfirmed-anchor time accumulates ONLY
        # while vision is live — a phantom anchor starves of fixes WHILE
        # detections keep arriving (they land unassociated); a real anchor in
        # a blackout / through-gate blind window sees no detections at all and
        # must not be retired for it (the flagship's 1.5 s injected dropout
        # spanning a handover is exactly that case).
        vision_live = (
            self._det_seen_t_us is not None and (self._t_us - self._det_seen_t_us) / 1e6 < 0.3
        )
        unconfirmed = (
            self._anchor is not None
            and self._anchor_t_us is not None
            and (self._fix_t_us is None or self._fix_t_us < self._anchor_t_us)
        )
        if unconfirmed and vision_live:
            self._probation_live_s += self._last_dt
        if self._anchor is None:
            self._try_anchor()
        else:
            self._probation_check()
            if self._anchor is not None:
                self._try_reanchor()
            if self._anchor is not None:
                self._wrong_gate_check()
            if self._anchor is not None:
                self._try_displace()
            if self._anchor is not None:
                self._try_hint_repair()
        # Yaw corrections change q_full; rebuild for the emitted estimate.
        q_full = _quat_mul(_yaw_quat(self._yaw_off), att.quat)

        # IMU staleness by wall clock since the last NEW sample: the snapshot's
        # imu_time_us cannot detect a dead stream (it freezes along with the
        # filter's t_us and their difference stays zero). stale => the
        # controller zero-rates at hover; vision gaps must never trip this.
        stale = (time.monotonic() - self._imu_seen_mono) > self.imu_stale_s

        anchor = self._anchor
        return StateEstimate(
            position=(self._p[0], self._p[1], self._p[2]),
            velocity=(self._v[0], self._v[1], self._v[2]),
            attitude_rpy=quat_to_rpy(q_full),
            attitude_quat=q_full,
            angular_velocity=att.body_rates,
            stale=stale,
            stale_sources=("imu",) if stale else (),
            fix_age_s=(
                None if self._fix_t_us is None else max(0.0, (self._t_us - self._fix_t_us) / 1e6)
            ),
            position_sigma_m=self._sig_p,
            detection_age_s=(
                None
                if self._det_seen_t_us is None
                else max(0.0, (self._t_us - self._det_seen_t_us) / 1e6)
            ),
            gate_index=anchor.index if anchor else None,
            gate_position=tuple(anchor.pos) if anchor else None,
            gate_normal=((math.cos(anchor.yaw), math.sin(anchor.yaw), 0.0) if anchor else None),
        )

    # ---- propagation ------------------------------------------------------------

    def _propagate(self, q_full: Quat, accel: Vec3 | None, dt: float) -> None:
        if dt <= 0.0:
            return
        if accel is not None and dt <= self.max_dt:
            aw = _rot_body_to_world(q_full, accel)
            a = (aw[0], aw[1], aw[2] + self.gravity)
            for i in range(3):
                self._v[i] += a[i] * dt
                self._p[i] += self._v[i] * dt
                self._v_dr[i] += a[i] * dt
                self._p_dr[i] += self._v_dr[i] * dt
        else:
            # Dropout: mid-gap acceleration is unknown — coast on velocity.
            for i in range(3):
                self._p[i] += self._v[i] * min(dt, self.max_dt)
                self._p_dr[i] += self._v_dr[i] * min(dt, self.max_dt)
        self._sig_v = min(6.0, self._sig_v + self.qa * dt)
        self._sig_p = min(15.0, self._sig_p + self._sig_v * dt)
        self._sig_yaw = min(0.6, self._sig_yaw + self.qyaw * dt)

    # ---- correction -------------------------------------------------------------

    def _capture_quat(self, sim_time_ns: int, q_now: Quat) -> Quat:
        """Attitude at (or nearest to) the frame's capture time — rotating a
        stale frame's detection with the current attitude is the dominant
        latency error during yaw slews."""
        best, best_dt = q_now, None
        for t_ns, q in reversed(self._att_hist):
            dt = abs(t_ns - sim_time_ns)
            if best_dt is not None and dt > best_dt:
                break  # history is ordered; moving away now
            best, best_dt = q, dt
        return best

    def _apply_detection(self, det: GateDetection, q_full: Quat) -> None:
        rng = det.range_m
        conf = min(max(det.confidence, 0.0), 1.0)

        # Latency: the frame was captured before this loop tick; the innovation
        # must compare against where the drone WAS, through the attitude it
        # HAD. Guarded clamp keeps a timebase mismatch (unverified on the real
        # sim) from exploding the position term.
        lat = 0.0
        q_cap = q_full
        if self._t_us is not None and det.sim_time_ns:
            raw = (self._t_us * 1000 - det.sim_time_ns) / 1e9
            if -0.2 < raw < 0.5:
                lat = min(max(raw, 0.0), self.latency_max_s)
                q_cap = self._capture_quat(det.sim_time_ns, q_full)
            else:
                lat = 0.033
        rel_world = _rot_body_to_world(q_cap, camera_vec_to_body(det.position_camera))
        n_world = _rot_body_to_world(q_cap, camera_vec_to_body(det.normal_camera))
        p_cap = [self._p[i] - self._v[i] * lat for i in range(3)]
        g_meas = tuple(p_cap[i] + rel_world[i] for i in range(3))

        anchor = self._anchor
        if anchor is not None:
            d = math.dist(g_meas, anchor.pos)
            gate_tol = min(
                self.assoc_base_m + self.assoc_sigma * self._sig_p + self.assoc_frac * rng,
                self.assoc_tol_max,
            )
            if d < gate_tol:
                self._correct(anchor, det, rel_world, n_world, p_cap, rng, conf)
                return
        self._feed_cluster(g_meas, n_world, rng, conf)

    def _correct(
        self,
        anchor: _Anchor,
        det: GateDetection,
        rel_world: Vec3,
        n_world: Vec3,
        p_cap: list[float],
        rng: float,
        conf: float,
    ) -> None:
        r = (self.meas_base_m + self.meas_frac * rng) * (2.0 - conf)
        var_p, var_g, var_r = self._sig_p**2, anchor.sigma_m**2, r * r
        s = var_p + var_g + var_r
        kp, kg = var_p / s, var_g / s
        zeta = [rel_world[i] - (anchor.pos[i] - p_cap[i]) for i in range(3)]

        self._scale_update(det.square, rng)

        gap = self.vel_gap_floor_s
        if self._fix_t_us is not None and self._t_us is not None:
            gap = max(gap, (self._t_us - self._fix_t_us) / 1e6)
        v_step = [self.vel_gain * kp * z / gap for z in zeta]
        v_norm = math.sqrt(sum(v * v for v in v_step))
        if v_norm > self.vel_step_max:
            v_step = [v * self.vel_step_max / v_norm for v in v_step]
        for i in range(3):
            self._p[i] -= kp * zeta[i]
            self._v[i] -= v_step[i]
            anchor.pos[i] += kg * zeta[i]
        anchor.pos[2] = min(anchor.pos[2], -self.anchor_min_centre_m)
        self._sig_p = max(0.05, self._sig_p * math.sqrt(max(1e-6, 1.0 - kp)))
        anchor.sigma_m = max(0.05, anchor.sigma_m * math.sqrt(max(1e-6, 1.0 - kg)))
        self._sig_v = max(0.05, self._sig_v * math.sqrt(max(0.25, 1.0 - kp)))

        # Yaw from the gate-normal heading (gates are upright; skip degenerate
        # near-vertical measurements). If our yaw is too large by delta, the
        # measured normal appears rotated by +delta vs the anchored yaw.
        n_h = math.hypot(n_world[0], n_world[1])
        if n_h > 0.3:
            yaw_meas = math.atan2(n_world[1], n_world[0])
            r_yaw = self.yaw_meas_rad * (2.0 - conf) * (1.0 if det.gravity_aligned else 2.0)
            var_yp, var_yg = self._sig_yaw**2, anchor.sigma_yaw**2
            s_yaw = var_yp + var_yg + r_yaw * r_yaw
            zeta_yaw = _wrap_pi(yaw_meas - anchor.yaw)
            # Back-face disambiguation (Phase 5 miss recovery): seen from
            # BEHIND the plane the ring's PnP normal points the other way and
            # the innovation lands near +-pi. The position is a valid sighting
            # of the same gate, but the normal must be flipped before it
            # corrects yaw — otherwise every such fix grinds the yaw datum
            # around by max_yaw_step (~0.09 rad per fix at 30 Hz, measured
            # fatal within a second during an off-bound crossing excursion).
            if abs(zeta_yaw) > math.pi / 2:
                zeta_yaw = _wrap_pi(zeta_yaw + math.pi)
            step = (var_yp / s_yaw) * zeta_yaw
            step = min(max(step, -self.max_yaw_step), self.max_yaw_step)
            self._yaw_off = _wrap_pi(self._yaw_off - step)
            anchor.yaw = _wrap_pi(anchor.yaw + (var_yg / s_yaw) * zeta_yaw)
            # Floors are asymmetric on purpose: the drone's yaw keeps drifting
            # (gyro-only) so its gain must never collapse, while the anchor is
            # a static gate whose yaw must stop adapting once averaged — a
            # matching anchor floor would let persistent drone drift leak into
            # the anchor and the pair would drift together.
            self._sig_yaw = max(0.03, self._sig_yaw * math.sqrt(max(1e-6, 1.0 - var_yp / s_yaw)))
            anchor.sigma_yaw = max(
                0.01, anchor.sigma_yaw * math.sqrt(max(1e-6, 1.0 - var_yg / s_yaw))
            )

        self._fix_t_us = self._t_us
        self._anchor_support += 1

    def _scale_update(self, square: str, pnp_rng: float) -> None:
        if self._t_us is None or self._anchor0 is None:
            return
        dr_rng = math.dist(self._p_dr, self._anchor0)
        prev = self._prev_fix.get(square)
        if prev is None:
            self._prev_fix[square] = (self._t_us, pnp_rng, dr_rng)
            return
        t_prev, pnp_prev, dr_prev = prev
        if (self._t_us - t_prev) / 1e6 > 0.6:
            # Stale baseline (blackout in between): restart it.
            self._prev_fix[square] = (self._t_us, pnp_rng, dr_rng)
            return
        # The baseline persists across fixes until enough dead-reckoned range
        # change accumulates to rise above PnP noise (fixes arrive every ~33 ms
        # — per-pair displacement would be centimetres).
        d_imu = dr_rng - dr_prev
        if abs(d_imu) < 0.05:
            return
        # Both deltas are range-to-a-fixed-point changes over the same window:
        # the dead-reckoned one is metric-true (accelerometer), the PnP one
        # carries the assumed gate size — their ratio is the size error.
        d_pnp = pnp_rng - pnp_prev
        self._scale_num[square] = self._scale_num.get(square, 0.0) + d_pnp * d_imu
        self._scale_den[square] = self._scale_den.get(square, 0.0) + d_imu * d_imu
        self._prev_fix[square] = (self._t_us, pnp_rng, dr_rng)

    # ---- anchoring / handover ---------------------------------------------------

    def _feed_cluster(self, g_meas: Vec3, n_world: Vec3, rng: float, conf: float) -> None:
        if rng > self.anchor_range_max_m or conf < self.anchor_min_conf:
            return
        if self._t_us is None:
            return
        n_h = math.hypot(n_world[0], n_world[1])
        nx, ny = (n_world[0] / n_h, n_world[1] / n_h) if n_h > 0.3 else (0.0, 0.0)
        self._expire_clusters()
        tol = max(self.cluster_tol_m, self.cluster_tol_frac * rng)
        for c in self._clusters:
            if math.dist(g_meas, c.mean()) < tol:
                c.add(g_meas, nx, ny, self._t_us)
                return
        if len(self._clusters) >= self.cluster_max:
            # Evict the weakest first (fewest sightings, oldest tie-break) —
            # scan clutter must never churn out a well-supported gate cluster.
            self._clusters.remove(min(self._clusters, key=lambda c: (c.count, c.last_t_us)))
        self._clusters.append(_Cluster(g_meas, nx, ny, self._t_us))

    def _expire_clusters(self) -> None:
        if self._t_us is None:
            return
        horizon = self._t_us - int(self.cluster_expiry_s * 1e6)
        self._clusters = [c for c in self._clusters if c.last_t_us >= horizon]

    def _anchor_candidate_ok(self, mean: Vec3) -> bool:
        """Hard vetoes for anchor/re-anchor candidates (sim_findings2 §13).

        Height: floor-relative (pad datum, NED z up-negative) — gates measure
        0.65-1.7 m, the "E" signage decoy ~3.5 m; this is the decoy
        discriminator (confidence measured useless: 0.44 vs 0.41). Visited:
        anything near a retired anchor or the pad is a back-face re-sighting
        or start-area clutter; the radius stays below the 7.7 m minimum gate
        spacing so a genuine short-leg next gate can never be vetoed.
        """
        h = -mean[2]
        if not (self.anchor_height_min_m <= h <= self.anchor_height_max_m):
            return False
        # Wrong-gate blacklist (§13.17): crossed-on-fresh-fixes-without-a-split
        # gates are real but not THIS index's — cleared at handover.
        if any(math.dist(mean, w) <= self.retired_radius_m for w in self._wrong_gates):
            return False
        return all(math.dist(mean, r) > self.retired_radius_m for r in self._retired)

    def _count_floor(self, cands: list[_Cluster]) -> list[_Cluster]:
        """Drop candidates not credible against the best-supported one
        (vio_anchor_count_frac). The max-count cluster always survives its
        own floor, so this never empties the field."""
        if len(cands) < 2:
            return cands
        floor = max(
            float(self.anchor_min_frames),
            self.anchor_count_frac * max(c.count for c in cands),
        )
        return [c for c in cands if c.count >= floor]

    def _hint_prediction(self) -> Vec3 | None:
        """Predicted position of the gate being promoted (previous crossing +
        the memorized leg vector), or None without a hint/crossing."""
        if self._race_index is None or self._prev_plane is None:
            return None
        leg = self._hint_legs.get(self._race_index)
        if leg is None:
            return None
        point = self._prev_plane[0]
        return (point[0] + leg[0], point[1] + leg[1], point[2] + leg[2])

    def _hint_matches(self, cands: list[_Cluster]) -> tuple[Vec3, list[_Cluster]] | None:
        """(prediction, fresh candidates within hint_tol of it), or None.

        FRESH is load-bearing (§13.20): the hint exemption exists for a real
        gate whose cluster is thin because it only just became visible
        (run 31: n=3, age 0.1 s) — a STALE thin fragment left over from the
        previous approach matches the same shape (run 57: n=3, age 7.3 s,
        3.1 m from the prediction) and, hint-blessed past the count floor,
        out-promoted the n=19 age-0.0 REAL gate on drone-nearness. Selection
        among matches is nearest-to-PREDICTION for the same reason —
        drone-nearness re-imports the §13.11 fragment bias."""
        pred = self._hint_prediction()
        if pred is None or self._t_us is None:
            return None
        fresh_us = int(self.displace_fresh_s * 1e6)
        matches = [
            c
            for c in cands
            if self._t_us - c.last_t_us <= fresh_us
            and math.dist(c.mean(), pred) <= self.hint_tol_m
        ]
        return (pred, matches) if matches else None

    def _try_anchor(self) -> None:
        self._expire_clusters()
        admissible = [
            c
            for c in self._clusters
            if c.count >= self.anchor_min_frames and self._anchor_candidate_ok(c.mean())
        ]
        ready = self._count_floor(admissible)
        # Course-memory prior (§13.18/§13.20): fresh prior-backed candidates
        # override the count floor — the true next gate is routinely the
        # freshest, thinnest cluster at a blind-turn handover — and the
        # BEST match to the prediction wins outright.
        hint = self._hint_matches(admissible)
        if hint is not None:
            pred, matches = hint
            self._anchor_from(min(matches, key=lambda c: math.dist(c.mean(), pred)))
            return
        # Hint sanity cap (constructor comment): with a prediction but no
        # match, only near-prediction clusters may promote at all.
        pred = self._hint_prediction()
        if pred is not None:
            ready = [c for c in ready if math.dist(c.mean(), pred) <= self.hint_sane_m]
        if not ready:
            return
        if self._prev_plane is not None:
            point, normal = self._prev_plane
            beyond = [
                c
                for c in ready
                if sum((m - pt) * n for m, pt, n in zip(c.mean(), point, normal, strict=True)) > 0.0
            ]
            if beyond:
                ready = beyond
        # Promote the NEAREST admissible cluster, not the biggest: sighting
        # counts reward whatever sat longest in the camera cone, which on a
        # turning course is routinely the wrong gate — measured live
        # 2026-07-31 (sim_findings2 §13.8/§13.10: a far straight-ahead gate
        # out-counted the off-axis gate 1 at the g0→1 handover, and gate 3
        # out-counted the near high gate 2 at g1→2 in two consecutive runs).
        # The next gate is by definition the nearest admissible cluster
        # beyond the previous plane; readiness (anchor_min_frames) still
        # gates junk.
        self._anchor_from(min(ready, key=lambda c: math.dist(c.mean(), self._p)))

    def _anchor_from(self, best: _Cluster, probation: bool = True) -> None:
        mean = best.mean()
        yaw = (
            math.atan2(best.ny, best.nx)
            if (best.nx or best.ny)
            else math.atan2(mean[1] - self._p[1], mean[0] - self._p[0])
        )
        rng = math.dist(mean, self._p)
        r = self.meas_base_m + self.meas_frac * rng
        pos = list(mean)
        pos[2] = min(pos[2], -self.anchor_min_centre_m)  # constructor comment
        self._anchor = _Anchor(
            index=self._race_index or 0,
            pos=pos,
            yaw=yaw,
            sigma_m=math.sqrt(self._sig_p**2 + r * r),
            sigma_yaw=0.25,
        )
        self._clusters.remove(best)
        # Probation (§13.12) applies to handover/initial PROMOTIONS only —
        # every measured phantom promotion was one. A re-anchor replacement is
        # already sigma-gated against the outgoing anchor AND happens during
        # recovery, where retiring an unlucky-but-true position poisons the
        # backstop and deadlocks the whole leg (measured: the flagship's
        # miss-injection recovery re-anchors near the REAL gate and the
        # replacement may stay fix-less through the return maneuver).
        self._anchor_t_us = self._t_us if probation else None
        self._probation_live_s = 0.0
        self._anchor_support = best.count  # grows with accepted fixes (§13.17)
        self._cross_t_us = None  # new anchor = new plane
        # Rebase the dead-reckoned track for the scale check (§8.4).
        self._p_dr = list(self._p)
        self._v_dr = list(self._v)
        self._anchor0 = list(mean)
        self._prev_fix.clear()

    def _probation_check(self) -> None:
        """Retire a promoted anchor that no accepted fix has confirmed within
        anchor_probation_s of VISION-LIVE time (accumulated in update()), or
        within anchor_probation_max_s of estimator time regardless — the
        vision-live clock freezes during a detector-blind phantom pursuit
        (the §13.13/§13.16 dead spot). Retiring (not just dropping) stops the
        phantom's sightings from rebuilding and re-promoting the same
        cluster."""
        if self._anchor is None or self._anchor_t_us is None:
            return
        if self._fix_t_us is not None and self._fix_t_us >= self._anchor_t_us:
            self._probation_live_s = 0.0
            return  # confirmed
        if self._probation_live_s <= self.anchor_probation_s and (
            self._t_us is None
            or (self._t_us - self._anchor_t_us) / 1e6 <= self.anchor_probation_max_s
        ):
            return
        self._retired.append(tuple(self._anchor.pos))
        if len(self._retired) > 16:
            self._retired.pop(0)
        self._anchor = None
        self._prev_fix.clear()
        self._try_anchor()

    def _try_reanchor(self) -> None:
        """Replace a stale anchor from a ready cluster (same index). A
        qualifying cluster must lie within the UNCAPPED sigma gate of the
        anchor — the drift the cluster is allowed to explain is exactly our
        own position uncertainty. With fixes flowing (sigma small) a
        next-gate cluster can never hijack the anchor, even on a turning
        course where a plane-side test cannot tell the gates apart (measured:
        a gate-5 look-through cluster sits BESIDE gate 4's plane at the turn,
        and promoting it sent the drone to a phantom one spacing away); after
        a long blind window (sigma large) a distant recovery cluster is
        accepted, which is the whole point."""
        if self._t_us is None or self._fix_t_us is None:
            return
        last = max(self._fix_t_us, self._reanchor_t_us)
        if (self._t_us - last) / 1e6 <= self.reanchor_s:
            return
        anchor = self._anchor
        assert anchor is not None
        self._expire_clusters()
        # Own cap (wider than the association cap — re-anchoring exists to
        # absorb larger drifts — but still below any plausible gate spacing,
        # or a "next gate only" view after a long blackout re-anchors wrong).
        tol = min(self.assoc_base_m + self.assoc_sigma * self._sig_p, self.reanchor_tol_max)
        admissible = [
            c
            for c in self._clusters
            if c.count >= self.anchor_min_frames and self._anchor_candidate_ok(c.mean())
        ]
        ready = [c for c in admissible if math.dist(c.mean(), anchor.pos) <= tol]
        if ready:
            self._reanchor_t_us = self._t_us
            self._anchor_from(max(ready, key=lambda c: c.count), probation=False)
            return
        # Desperate tier (§13.15): deep fix starvation means the anchor is
        # junk and the capped gate above will never accept a genuine cluster
        # again — the measured attempt-15 deadlock. Only FRESH clusters
        # qualify (actively fed within reanchor_s): during a vision-dead
        # window there are no fixes to regain and firing would grab stale
        # leftovers (measured: the attempt-14 replay's blind miss-recovery
        # window re-anchored onto the expired phantom-family cluster).
        # Prefer clusters beyond the previous gate plane (down-track);
        # nearest to the drone wins, mirroring _try_anchor's selection.
        if (self._t_us - self._fix_t_us) / 1e6 < self.reanchor_desperate_s:
            return
        fresh_us = int(self.reanchor_s * 1e6)
        admissible = [c for c in admissible if self._t_us - c.last_t_us <= fresh_us]
        hint = self._hint_matches(admissible)  # §13.18/§13.20 prior, same rule
        if hint is not None:
            pred, matches = hint
            self._reanchor_t_us = self._t_us
            self._anchor_from(
                min(matches, key=lambda c: math.dist(c.mean(), pred)), probation=False)
            return
        admissible = self._count_floor(admissible)
        # Hint sanity cap (§13.23 constructor comment): the desperate tier
        # had NO distance bound — replay of run 64 shows it grabbing fresh
        # junk 20.6 m from the hint prediction after the g2 miss and flying
        # the drone backwards. With a prediction, desperation still may not
        # promote outside the sanity radius.
        pred = self._hint_prediction()
        if pred is not None:
            admissible = [
                c for c in admissible if math.dist(c.mean(), pred) <= self.hint_sane_m
            ]
        if not admissible:
            return
        cand = admissible
        if self._prev_plane is not None:
            point, normal = self._prev_plane
            beyond = [
                c
                for c in cand
                if sum((m - pt) * n for m, pt, n in zip(c.mean(), point, normal, strict=True)) > 0.0
            ]
            if beyond:
                cand = beyond
        self._reanchor_t_us = self._t_us
        self._anchor_from(min(cand, key=lambda c: math.dist(c.mean(), self._p)), probation=False)

    def _anchor_plane_d(self) -> float | None:
        """Signed distance of the estimate to the anchored plane (negative =
        before the gate, the planner's convention)."""
        anchor = self._anchor
        if anchor is None:
            return None
        n = (math.cos(anchor.yaw), math.sin(anchor.yaw), 0.0)
        return sum((p - g) * ni for p, g, ni in zip(self._p, anchor.pos, n, strict=True))

    def _wrong_gate_check(self) -> None:
        """Blacklist an anchor whose plane we crossed on FRESH fixes without
        the sim advancing the index (§13.17): the fixes prove we really were
        at that gate, the frozen index proves it is not the sequence-active
        one (attempt 32 aperture-crossed four such gates, frame-confirmed).
        _handover clears the blacklist — the same gate may be a LATER index's
        target, which is also why the anchor is dropped, never retired."""
        if self._t_us is None:
            return
        d = self._anchor_plane_d()
        if d is None:
            return
        if d < 0.0:
            self._cross_t_us = None
            return
        if self._cross_t_us is None:
            fresh = (
                self._fix_t_us is not None
                and (self._t_us - self._fix_t_us) / 1e6 <= self.wrong_gate_fix_age_s
            )
            if fresh:
                self._cross_t_us = self._t_us
            return
        if (self._t_us - self._cross_t_us) / 1e6 <= self.wrong_gate_s:
            return
        anchor = self._anchor
        assert anchor is not None
        self._wrong_gates.append(tuple(anchor.pos))
        self._anchor = None
        self._cross_t_us = None
        self._prev_fix.clear()
        self._try_anchor()

    def _try_hint_repair(self) -> None:
        """Continuous 'nearest-to-prediction wins' (§13.23): a fresh, ready
        cluster meaningfully closer to the hint prediction than the CURRENT
        anchor takes over — once per index, only while the plane is still
        comfortably ahead.

        Exists for the measured g4 portal trap (attempts 62/65/72): a wrong
        red object 3–4 m LATERAL of the prediction at the same range is
        promoted at handover (the real gate is not yet detectable), then
        receives continuous fresh fixes — so re-anchoring (needs staleness)
        and displacement (needs 5 m nearer-to-drone) can never fire, while
        the real gate's later cluster is association-rejected 4 m away. No
        promotion-time tolerance separates them (the portal sat INSIDE
        hint_tol in 62/65); only the relative order vs the prediction does."""
        anchor = self._anchor
        if anchor is None or self._t_us is None:
            return
        if self._hint_repaired_index == anchor.index:
            return
        pred = self._hint_prediction()
        if pred is None:
            return
        d = self._anchor_plane_d()
        if d is None or d > -self.displace_min_plane_m:
            return
        a_err = math.dist(anchor.pos, pred)
        self._expire_clusters()
        fresh_us = int(self.displace_fresh_s * 1e6)
        cands = [
            c
            for c in self._clusters
            if c.count >= self.anchor_min_frames
            and self._t_us - c.last_t_us <= fresh_us
            and self._anchor_candidate_ok(c.mean())
            and math.dist(c.mean(), pred) <= a_err - self.hint_repair_margin_m
            and math.dist(c.mean(), pred) <= self.hint_tol_m
        ]
        if not cands:
            return
        self._hint_repaired_index = anchor.index
        self._anchor_from(min(cands, key=lambda c: math.dist(c.mean(), pred)))

    def _try_displace(self) -> None:
        """Displace a healthy anchor with a substantially NEARER credible
        cluster (§13.17). See the constructor comment for the measured
        failure this exists for; every guard below is calibrated there."""
        anchor = self._anchor
        if anchor is None or self._t_us is None:
            return
        if self._displaced_index == anchor.index:
            return
        d = self._anchor_plane_d()
        if d is None or d > -self.displace_min_plane_m:
            return
        self._expire_clusters()
        a_dist = math.dist(anchor.pos, self._p)
        count_floor = max(
            float(self.displace_min_count), self.anchor_count_frac * self._anchor_support
        )
        fresh_us = int(self.displace_fresh_s * 1e6)
        cands = [
            c
            for c in self._clusters
            if c.count >= count_floor
            and self._t_us - c.last_t_us <= fresh_us
            and self._anchor_candidate_ok(c.mean())
            and math.dist(c.mean(), self._p) <= a_dist - self.displace_margin_m
        ]
        if self._prev_plane is not None:
            point, normal = self._prev_plane
            cands = [
                c
                for c in cands
                if sum((m - pt) * n for m, pt, n in zip(c.mean(), point, normal, strict=True))
                > 0.0
            ]
        if not cands:
            return
        self._displaced_index = anchor.index
        # The outgoing anchor is a real-but-later gate: drop WITHOUT retiring.
        self._anchor_from(min(cands, key=lambda c: math.dist(c.mean(), self._p)), probation=False)

    def _handover(self, new_index: int) -> None:
        self._race_index = new_index
        if self._anchor is not None:
            a = self._anchor
            self._prev_plane = (tuple(a.pos), (math.cos(a.yaw), math.sin(a.yaw), 0.0))
            self._retired.append(tuple(a.pos))
            if math.dist(a.pos, self._p) > self.retired_radius_m:
                # Fluke crossing (§13.17): the index advanced while the
                # pursued anchor is far away — the sim just confirmed a gate
                # HERE, not there. Retire the crossing position too (or its
                # back face re-anchors, measured in attempt 32), and take the
                # previous-plane datum from the crossing itself: the pursued
                # anchor's plane points at the WRONG gate and would misfilter
                # the next promotion. Direction of travel approximates the
                # crossed gate's normal.
                self._retired.append(tuple(self._p))
                vh = math.hypot(self._v[0], self._v[1])
                if vh > 0.5:
                    self._prev_plane = (
                        tuple(self._p),
                        (self._v[0] / vh, self._v[1] / vh, 0.0),
                    )
            while len(self._retired) > 16:
                self._retired.pop(0)
        self._wrong_gates.clear()
        self._cross_t_us = None
        self._anchor = None
        self._prev_fix.clear()
        self._try_anchor()
