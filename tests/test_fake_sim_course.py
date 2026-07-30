"""Hard-course geometry (the offline mirror of the live gate-3->4 stall).

The whole point of the "hard" layout is that the post-turn gate cannot be
acquired through the camera during the approach — only the floor ribbon
points there. These are the analytic guarantees the closed-loop test
(test_planner_hard_course.py) relies on; keep them cheap and exact.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tools"))

import fake_sim  # noqa: E402

HARD = fake_sim._COURSES["hard"]
HALF_FOV = math.atan(320.0 / 320.0)          # 45 deg horizontal half-FOV
TURN_AT = 3                                   # the short-leg gate before the turn


def _az(v):
    return math.atan2(v[1], v[0])


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def test_turn_geometry():
    g2, g3, g4 = HARD[TURN_AT - 1], HARD[TURN_AT], HARD[TURN_AT + 1]
    leg_in = (g3[0] - g2[0], g3[1] - g2[1])
    leg_out = (g4[0] - g3[0], g4[1] - g3[1])
    short = math.hypot(*leg_in)
    long = math.hypot(*leg_out)
    turn = abs(_wrap(_az(leg_out) - _az(leg_in)))
    assert short < 9.0, f"lead-in leg must be short (live ~7.7 m): {short:.1f}"
    assert long >= 28.0, f"post-turn leg must be long: {long:.1f}"
    assert turn > math.radians(100.0), f"turn must exceed 100 deg: {math.degrees(turn):.0f}"


def test_post_turn_gate_outside_the_approach_fov():
    """During the whole straight gate-3 approach the camera (yawed along the
    approach leg) must never contain gate 4 — the live stall condition."""
    g2, g3, g4 = HARD[TURN_AT - 1], HARD[TURN_AT], HARD[TURN_AT + 1]
    leg = (g3[0] - g2[0], g3[1] - g2[1])
    yaw = _az(leg)
    for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
        pos = (g2[0] + frac * leg[0], g2[1] + frac * leg[1])
        bearing = _az((g4[0] - pos[0], g4[1] - pos[1]))
        off = abs(_wrap(bearing - yaw))
        assert off > HALF_FOV + math.radians(5.0), (
            f"gate 4 inside the approach FOV at frac {frac}: {math.degrees(off):.0f} deg"
        )
    # And at the turn it subtends the live far-gate regime (~16 px inner).
    rng = math.dist(g3[:2], g4[:2])
    px = 320.0 * fake_sim.GATE_INNER_M / rng
    assert px < 18.0, f"post-turn gate too large to mirror the live regime: {px:.0f} px"


def test_normals_unit_horizontal_both_courses():
    for name, centres in fake_sim._COURSES.items():
        for g in fake_sim._build_gates(centres):
            n = g["normal"]
            assert abs(math.hypot(n[0], n[1]) - 1.0) < 1e-9, (name, g)
            assert n[2] == 0.0, (name, g)


def test_ribbon_visible_after_the_turn_crossing():
    """Just past gate 3, yawed along its normal, the post-turn ribbon must be
    in view — the acquisition path the planner's transit rides."""
    gates = fake_sim._build_gates(HARD)
    g3 = gates[TURN_AT]
    n = g3["normal"]
    pos = (g3["centre"][0] + 2.0 * n[0], g3["centre"][1] + 2.0 * n[1], -1.8)
    quat = fake_sim._euler_to_quat(0.0, 0.0, _az(n))
    img = fake_sim.render_view(pos, quat, 640, 360, gates=gates)
    bgr = img.astype(np.int16)
    cyan = ((np.minimum(bgr[:, :, 0], bgr[:, :, 1]) - bgr[:, :, 2] > 40)
            & (bgr[:, :, 0] >= 80))
    assert int(cyan.sum()) >= 50, f"no ribbon in view after the turn: {int(cyan.sum())} px"


def test_select_course_rebinds_and_restores():
    n_default = len(fake_sim.GATES)
    try:
        fake_sim.select_course("hard")
        assert len(fake_sim.GATES) == len(HARD)
        assert fake_sim.GATES[0]["centre"] == HARD[0]
        assert len(fake_sim._GATE_QUADS) == len(HARD)
    finally:
        fake_sim.select_course("default")
    assert len(fake_sim.GATES) == n_default
