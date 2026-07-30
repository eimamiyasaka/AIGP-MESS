"""RibbonTracker unit tests against fake_sim's projective renderer.

`render_view` is the geometric ground truth (validated in
test_fake_sim_camera.py); every case renders a known pose over a known ribbon
polyline and checks the world-frame tangent/look-ahead azimuths the tracker
publishes. The 20-deg camera up-tilt means a level drone sees the floor only
beyond ~12 m at 2 m altitude — poses are chosen so the far segment is what
carries each test, exactly as in flight.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import fake_sim  # noqa: E402
from aigp.perception import RibbonTracker  # noqa: E402
from aigp.state.vehicle_state import VehicleState  # noqa: E402

W, H = 640, 360


def _att(quat):
    """AttitudeSource stub returning a converged estimate with this quat."""
    return SimpleNamespace(
        update=lambda state: SimpleNamespace(quat=quat, converged=True))


def _track(pos, quat, gates, *, attitude="truth"):
    img = fake_sim.render_view(pos, quat, W, H, gates=gates)
    src = _att(quat) if attitude == "truth" else attitude
    tracker = RibbonTracker({}, attitude=src)
    tracker.process(1, img, 1_000, VehicleState())
    return tracker.latest()


def _gate(cx, cy, cz, n=(1.0, 0.0, 0.0), gid=0):
    return {"id": gid, "centre": (cx, cy, cz), "normal": n}


STRAIGHT = (_gate(30.0, 0.0, -2.0),)          # ribbon: spawn (0,0) -> (30,0)


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def test_straight_leg_tangent_and_lookahead():
    est = _track((5.0, 0.0, -2.0), fake_sim._euler_to_quat(0.0, 0.0, 0.0),
                 STRAIGHT)
    assert est is not None and est.valid, est
    assert abs(_wrap(est.tangent_azimuth)) < math.radians(6.0), est
    assert abs(_wrap(est.lookahead_azimuth)) < math.radians(6.0), est
    assert est.support_px >= 120


def test_rolled_and_yawed_pose_still_reads_world_tangent():
    """The world-ray formulation is what's under test: image-space direction
    changes with roll/yaw, the published world azimuth must not."""
    for roll, yaw in ((0.3, 0.0), (0.0, 0.4), (-0.2, -0.3)):
        q = fake_sim._euler_to_quat(roll, 0.0, yaw)
        est = _track((5.0, 0.0, -2.0), q, STRAIGHT)
        assert est is not None and est.valid, (roll, yaw)
        assert abs(_wrap(est.tangent_azimuth)) < math.radians(8.0), (
            roll, yaw, est.tangent_azimuth)


def test_gate_occlusion_gap_survives_on_the_far_segment():
    """Gates paint over the ribbon; the far-segment band must carry the fit
    through the gap."""
    gates = (_gate(15.0, 0.0, -2.0), _gate(30.0, 0.0, -2.0, gid=1))
    est = _track((5.0, 0.0, -2.0), fake_sim._euler_to_quat(0.0, 0.0, 0.0),
                 gates)
    assert est is not None and est.valid
    assert abs(_wrap(est.tangent_azimuth)) < math.radians(8.0)


def test_turned_leg_reads_the_turn_direction():
    """Past a turn gate, facing down the new leg, the tangent must read the
    NEW leg's direction — this is the attempt-4 acquisition path."""
    turn_az = math.atan2(15.0, -12.0)          # direction of B -> C
    gates = (_gate(10.0, 0.0, -2.0),
             _gate(-2.0, 15.0, -2.0, n=(0.0, 1.0, 0.0), gid=1))
    # Just past gate B at (10.5, 1, -2), yawed onto the new leg.
    est = _track((10.5, 1.0, -2.0),
                 fake_sim._euler_to_quat(0.0, 0.0, turn_az), gates)
    assert est is not None and est.valid
    assert abs(_wrap(est.tangent_azimuth - turn_az)) < math.radians(15.0), (
        f"tangent {est.tangent_azimuth:.2f} vs leg {turn_az:.2f}")


def test_far_bend_does_not_bias_the_near_tangent():
    """The course polyline bends at every gate; a fit including far segments
    reads the CHORD and corner-cuts (measured ~26 deg on the hard course).
    With a sharp bend in view beyond the current leg, the tangent must still
    read the CURRENT leg."""
    gates = (_gate(25.0, 0.0, -2.0),
             _gate(10.0, -20.0, -2.0, n=(0.0, -1.0, 0.0), gid=1))
    est = _track((5.0, 0.0, -2.0), fake_sim._euler_to_quat(0.0, 0.0, 0.0),
                 gates)
    assert est is not None and est.valid
    assert abs(_wrap(est.tangent_azimuth)) < math.radians(10.0), (
        f"far bend biased the tangent: {math.degrees(est.tangent_azimuth):.1f} deg")
    assert abs(_wrap(est.lookahead_azimuth)) < math.radians(10.0)


def test_no_ribbon_in_view_is_invalid():
    # Nose pitched well up: the camera (already 20 deg up-tilted) sees no floor.
    est = _track((5.0, 0.0, -2.0), fake_sim._euler_to_quat(0.0, 0.6, 0.0),
                 STRAIGHT)
    assert est is not None and not est.valid


def test_missing_attitude_is_invalid_not_a_crash():
    img = fake_sim.render_view((5.0, 0.0, -2.0),
                               fake_sim._euler_to_quat(0.0, 0.0, 0.0), W, H,
                               gates=STRAIGHT)
    tracker = RibbonTracker({}, attitude=None)
    tracker.process(1, img, 1_000, VehicleState())
    est = tracker.latest()
    assert est is not None and not est.valid


def test_unconverged_attitude_is_invalid():
    src = SimpleNamespace(
        update=lambda state: SimpleNamespace(quat=(1, 0, 0, 0), converged=False))
    est = _track((5.0, 0.0, -2.0), fake_sim._euler_to_quat(0.0, 0.0, 0.0),
                 STRAIGHT, attitude=src)
    assert est is not None and not est.valid


def test_latency_budget():
    """Ribbon tracking shares the vision thread with the 9-18 ms detector; it
    must stay a small fraction of the 33 ms frame period."""
    import time
    img = fake_sim.render_view((5.0, 0.0, -2.0),
                               fake_sim._euler_to_quat(0.0, 0.0, 0.0), W, H,
                               gates=STRAIGHT)
    tracker = RibbonTracker({}, attitude=_att(fake_sim._euler_to_quat(0, 0, 0)))
    tracker.process(1, img, 1_000, VehicleState())      # warm-up
    t0 = time.perf_counter()
    for i in range(20):
        tracker.process(i + 2, img, 1_000, VehicleState())
    per_frame = (time.perf_counter() - t0) / 20
    assert per_frame < 0.010, f"ribbon fit too slow: {per_frame * 1e3:.1f} ms"


def test_pixel_count_threshold():
    est = _track((5.0, 0.0, -2.0), fake_sim._euler_to_quat(0.0, 0.0, 0.0),
                 STRAIGHT)
    assert est.valid
    strict = RibbonTracker({"ribbon_min_px": 10 ** 6},
                           attitude=_att(fake_sim._euler_to_quat(0, 0, 0)))
    img = fake_sim.render_view((5.0, 0.0, -2.0),
                               fake_sim._euler_to_quat(0.0, 0.0, 0.0), W, H,
                               gates=STRAIGHT)
    strict.process(1, img, 1_000, VehicleState())
    assert not strict.latest().valid


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))
