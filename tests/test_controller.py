"""CascadeRateController — unit laws + closed-loop flight on the fake_sim v3 mirror.

Unit tests exercise the cascade's laws with no network: tilt direction across yaws
(including the spawn's yaw ~ -pi), velocity/tilt/thrust saturation, anti-windup,
yaw-wrap correctness, and the stale-estimate command-loss behaviour. The closed-loop
test flies against the left-handed 3391 mirror with the live sign map and a
truth-channel (perfect) estimator: takeoff from the tilted pad, climb to 2 m,
translate 10 m along the nose, stop, and hold 10 s with bounded drift and no
ground contact.
"""

from __future__ import annotations

import math
import time

import pytest

from aigp.control import CascadeRateController, _accel_to_tilt_thrust, _wrap_pi
from aigp.estimation import StateEstimate
from aigp.planning import Setpoint
from aigp.state.vehicle_state import quat_to_rpy
from test_fake_sim_dynamics import _wait_start, bridge_and_sim  # noqa: F401 (fixture)

HOVER = 0.266
G = 9.81

# fake_sim v3 mirrors the live left-handed rate interface, so the controller
# must fly it with the same sign map the real sim needs (config/default.toml).
LIVE_CONTROL = {"rate_signs": [-1.0, -1.0, -1.0], "hover_thrust": HOVER}


class _TruthEstimator:
    """Perfect-state estimator over fake_sim's truth side channel.

    The mirrored telemetry budget has no pose streams (like the real 3391), so
    the closed-loop controller gate reads ground truth instead — equivalent to
    assuming a perfect Phase 4 estimator. The truth quat/rates are in the TRUE
    frame, which is exactly what the estimator contract promises the controller.
    """

    def __init__(self, truth) -> None:
        self._truth = truth

    def update(self, vehicle_state, detections) -> StateEstimate:
        s = self._truth.state()
        if s is None:
            return StateEstimate(position=(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0),
                                 attitude_rpy=(0.0, 0.0, 0.0), stale=True)
        q = tuple(s["quat"])
        return StateEstimate(
            position=tuple(s["pos"]),
            velocity=tuple(s["vel"]),
            attitude_rpy=quat_to_rpy(q),
            attitude_quat=q,
            angular_velocity=tuple(s["rates"]),
        )


class _SpyBridge:
    """Captures send_rates calls; the only bridge method the controller may use."""

    def __init__(self) -> None:
        self.rates: list[tuple[float, float, float, float]] = []

    def send_rates(self, roll_rate: float, pitch_rate: float, yaw_rate: float,
                   thrust: float, *, rads: bool = True) -> None:
        assert rads, "controller must never drop the bit-16 rad/s mode"
        self.rates.append((roll_rate, pitch_rate, yaw_rate, thrust))


def _estimate(position=(0.0, 0.0, -2.0), velocity=(0.0, 0.0, 0.0),
              rpy=(0.0, 0.0, 0.0), stale=False) -> StateEstimate:
    return StateEstimate(position=position, velocity=velocity, attitude_rpy=rpy,
                         stale=stale)


# ---- middle loop: velocity error -> tilt/thrust ---------------------------------


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, -math.pi / 2, -math.pi, 3.1])
def test_forward_accel_pitches_nose_down_at_any_yaw(yaw):
    """Acceleration along the nose direction must always come out as negative
    (nose-down) pitch with ~zero roll, whatever the yaw — including ~ -pi."""
    a_fwd = (2.0 * math.cos(yaw), 2.0 * math.sin(yaw), 0.0)
    roll, pitch, _, _ = _accel_to_tilt_thrust(a_fwd, yaw, HOVER, G, 0.35)
    assert pitch < -0.1, f"yaw={yaw}: forward accel needs nose-down pitch, got {pitch}"
    assert abs(roll) < 0.02, f"yaw={yaw}: pure forward accel must not roll, got {roll}"


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, -math.pi, 2.8])
def test_rightward_accel_rolls_positive_at_any_yaw(yaw):
    a_right = (2.0 * -math.sin(yaw), 2.0 * math.cos(yaw), 0.0)
    roll, pitch, _, _ = _accel_to_tilt_thrust(a_right, yaw, HOVER, G, 0.35)
    assert roll > 0.1, f"yaw={yaw}: rightward accel needs positive roll, got {roll}"
    assert abs(pitch) < 0.02, f"yaw={yaw}: pure rightward accel must not pitch, got {pitch}"


def test_hover_accel_is_level_at_hover_thrust():
    roll, pitch, thrust, saturated = _accel_to_tilt_thrust((0.0, 0.0, 0.0), 0.0,
                                                           HOVER, G, 0.35)
    assert roll == pytest.approx(0.0) and pitch == pytest.approx(0.0)
    assert thrust == pytest.approx(HOVER, abs=1e-6)
    assert not saturated


def test_climb_raises_thrust_descend_lowers_it():
    _, _, up, _ = _accel_to_tilt_thrust((0.0, 0.0, -3.0), 0.0, HOVER, G, 0.35)
    _, _, down, _ = _accel_to_tilt_thrust((0.0, 0.0, 3.0), 0.0, HOVER, G, 0.35)
    assert up > HOVER > down > 0.0


def test_tilt_cap_saturates_and_keeps_direction():
    roll, pitch, _, saturated = _accel_to_tilt_thrust((50.0, 50.0, 0.0), 0.0,
                                                      HOVER, G, 0.35)
    assert saturated
    assert math.hypot(roll, pitch) == pytest.approx(0.35, abs=1e-6)
    # Direction preserved: +N -> nose-down pitch, +E -> positive roll, equal split.
    assert pitch < 0 < roll and abs(abs(pitch) - roll) < 1e-6


def test_thrust_clamps_to_unit_range():
    _, _, hi, sat_hi = _accel_to_tilt_thrust((0.0, 0.0, -500.0), 0.0, HOVER, G, 0.35)
    assert hi == 1.0 and sat_hi
    # Demanding more than free fall must clamp at zero, not flip the tilt math.
    roll, pitch, lo, sat_lo = _accel_to_tilt_thrust((0.0, 0.0, 500.0), 0.0,
                                                    HOVER, G, 0.35)
    assert lo == 0.0 and sat_lo
    assert abs(roll) < 0.01 and abs(pitch) < 0.01


# ---- outer loop: velocity cap ---------------------------------------------------


def test_velocity_cap_makes_distant_targets_equivalent():
    """Once the velocity reference saturates, a 100 m and a 1000 m error must
    command identical rates — the cap, not the distance, sets the response."""
    out = []
    for dist in (100.0, 1000.0):
        ctl = CascadeRateController({})
        spy = _SpyBridge()
        ctl.step(_estimate(), Setpoint(position=(dist, 0.0, -2.0), yaw=0.0), spy)
        out.append(spy.rates[-1])
    assert out[0] == pytest.approx(out[1])


def test_setpoint_max_speed_overrides_cruise_cap():
    """A slower per-leg cap must produce a gentler tilt demand than the default."""
    tilts = []
    for cap in (None, 0.5):
        ctl = CascadeRateController({})
        spy = _SpyBridge()
        sp = Setpoint(position=(100.0, 0.0, -2.0), yaw=0.0, max_speed=cap)
        ctl.step(_estimate(), sp, spy)
        tilts.append(abs(spy.rates[-1][1]))
    assert tilts[1] < tilts[0]


# ---- outer loop bypass: velocity mode (Phase 5) ---------------------------------


def test_velocity_mode_bypasses_position_loop():
    """With Setpoint.velocity set, the position field must be irrelevant: two
    setpoints with wildly different positions but the same velocity command
    identical rates."""
    out = []
    for pos in ((0.0, 0.0, -2.0), (500.0, -300.0, -40.0)):
        ctl = CascadeRateController({})
        spy = _SpyBridge()
        sp = Setpoint(position=pos, yaw=0.0, velocity=(2.0, 0.0, 0.0))
        ctl.step(_estimate(), sp, spy)
        out.append(spy.rates[-1])
    assert out[0] == pytest.approx(out[1])


def test_velocity_mode_matches_equivalent_position_demand():
    """A velocity reference must drive the same middle loop as a position error
    that saturates to the same velocity: forward velocity -> nose-down pitch."""
    ctl = CascadeRateController({})
    spy = _SpyBridge()
    sp = Setpoint(position=(0.0, 0.0, -2.0), yaw=0.0, velocity=(2.0, 0.0, 0.0))
    ctl.step(_estimate(), sp, spy)
    _, pitch_rate, _, _ = spy.rates[-1]
    assert pitch_rate < -0.1, "forward velocity demand must pitch nose-down"


def test_velocity_mode_magnitude_still_capped():
    """The cap is the safety envelope: an over-limit velocity vector must
    command the same rates as its capped direction."""
    out = []
    for vel in ((30.0, 0.0, 0.0), (3.0, 0.0, 0.0)):
        ctl = CascadeRateController({"max_speed": 3.0})
        spy = _SpyBridge()
        ctl.step(_estimate(), Setpoint(position=(0.0, 0.0, -2.0), yaw=0.0,
                                       velocity=vel), spy)
        out.append(spy.rates[-1])
    assert out[0] == pytest.approx(out[1])


def test_velocity_mode_respects_setpoint_max_speed():
    """Per-leg cap applies in velocity mode too."""
    tilts = []
    for cap in (None, 0.5):
        ctl = CascadeRateController({})
        spy = _SpyBridge()
        sp = Setpoint(position=(0.0, 0.0, -2.0), yaw=0.0,
                      velocity=(10.0, 0.0, 0.0), max_speed=cap)
        ctl.step(_estimate(), sp, spy)
        tilts.append(abs(spy.rates[-1][1]))
    assert tilts[1] < tilts[0]


def test_velocity_mode_stale_still_zero_rates():
    ctl = CascadeRateController({"hover_thrust": 0.27})
    spy = _SpyBridge()
    sp = Setpoint(position=(0.0, 0.0, -2.0), yaw=0.0, velocity=(3.0, 0.0, 0.0))
    ctl.step(_estimate(stale=True), sp, spy)
    assert spy.rates[-1] == (0.0, 0.0, 0.0, 0.27)


# ---- middle loop: anti-windup ---------------------------------------------------


def test_anti_windup_freezes_and_clamps_integral(monkeypatch):
    fake_t = [0.0]
    monkeypatch.setattr(time, "monotonic", lambda: fake_t[0])

    ctl = CascadeRateController({"vel_i": 5.0, "i_limit": 2.0})
    spy = _SpyBridge()

    # Saturated regime (huge velocity error): integral must stay frozen.
    far = Setpoint(position=(1000.0, 0.0, -2.0), yaw=0.0)
    for _ in range(100):
        ctl.step(_estimate(), far, spy)
        fake_t[0] += 0.02
    assert ctl._integral == [0.0, 0.0, 0.0], "integral must freeze while saturated"

    # Unsaturated regime (small error): integral grows but clamps at i_limit.
    near = Setpoint(position=(0.5, 0.0, -2.0), yaw=0.0)
    for _ in range(2000):
        ctl.step(_estimate(), near, spy)
        fake_t[0] += 0.02
    assert 0.0 < ctl._integral[0] <= 2.0
    assert all(abs(i) <= 2.0 for i in ctl._integral)


# ---- inner loop: yaw wrap -------------------------------------------------------


def test_wrap_pi():
    assert _wrap_pi(0.1) == pytest.approx(0.1)
    assert _wrap_pi(2 * math.pi + 0.1) == pytest.approx(0.1)
    assert _wrap_pi(math.pi + 0.2) == pytest.approx(-math.pi + 0.2)
    assert abs(_wrap_pi(6.2)) < 0.1


def test_yaw_error_wraps_across_pi_boundary():
    """Spawn sits at yaw ~ -pi. Commanding +3.1 from -3.1 must turn the SHORT way
    (small negative rate), never the 6.2 rad long way."""
    ctl = CascadeRateController({})
    spy = _SpyBridge()
    est = _estimate(rpy=(0.0, 0.0, -3.1))
    ctl.step(est, Setpoint(position=(0.0, 0.0, -2.0), yaw=3.1), spy)
    yaw_rate = spy.rates[-1][2]
    err = 2 * math.pi - 6.2
    assert yaw_rate == pytest.approx(-ctl.yaw_p * err, abs=1e-6)
    assert abs(yaw_rate) < 0.5, f"yaw must not spin the long way: {yaw_rate}"


def test_holding_spawn_yaw_commands_no_spin():
    ctl = CascadeRateController({})
    spy = _SpyBridge()
    est = _estimate(rpy=(0.0, 0.0, -3.1406))
    ctl.step(est, Setpoint(position=(0.0, 0.0, -2.0), yaw=-math.pi), spy)
    assert abs(spy.rates[-1][2]) < 0.05


# ---- staleness ------------------------------------------------------------------


def test_stale_estimate_commands_zero_rates_at_hover_thrust():
    ctl = CascadeRateController({"hover_thrust": 0.27})
    spy = _SpyBridge()
    ctl.step(_estimate(stale=True), Setpoint(position=(50.0, 0.0, -2.0), yaw=0.0), spy)
    assert spy.rates[-1] == (0.0, 0.0, 0.0, 0.27)


def test_empty_config_section_works():
    ctl = CascadeRateController({})
    assert ctl.hover_thrust == 0.266
    ctl2 = CascadeRateController(None)
    assert ctl2.max_speed == 3.0


def test_rate_signs_flip_only_the_sent_axes():
    """Session 3c (2026-07-27): the live sim's rate-command/gyro convention has
    the pitch axis inverted relative to its own quaternion. rate_signs maps the
    controller's true-frame rates to the sim convention at the send boundary —
    the internal cascade (and every other axis) must be untouched."""
    est = _estimate(rpy=(0.0, -0.3, 0.0))  # tilted: wants a positive pitch rate
    sp = Setpoint(position=(0.0, 0.0, -2.0), yaw=0.2)

    plain = _SpyBridge()
    CascadeRateController({}).step(est, sp, plain)
    flipped = _SpyBridge()
    CascadeRateController({"rate_signs": [1.0, -1.0, 1.0]}).step(est, sp, flipped)

    r0, p0, y0, t0 = plain.rates[-1]
    r1, p1, y1, t1 = flipped.rates[-1]
    assert p0 > 0.5, "levelling a nose-down tilt needs a positive true pitch rate"
    assert p1 == pytest.approx(-p0), "pitch must be sign-flipped on the wire"
    assert (r1, y1, t1) == pytest.approx((r0, y0, t0)), "other axes untouched"


def test_bad_rate_signs_rejected():
    with pytest.raises(ValueError):
        CascadeRateController({"rate_signs": [1.0, -1.0]})


# ---- closed loop on fake_sim (the Phase 3 offline gate) -------------------------


def _run_cascade(bridge, ctl, est, sp, seconds, *, settle=None, hz=90.0):
    """Stream the cascade toward sp; return True early once settle(e) holds for
    0.5 s straight (a momentary pass through the tolerance is not 'stopped')."""
    period = 1.0 / hz
    deadline = time.monotonic() + seconds
    settled_since = None
    while time.monotonic() < deadline:
        e = est.update(bridge.latest(), [])
        ctl.step(e, sp, bridge)
        if settle is not None:
            if settle(e):
                settled_since = settled_since or time.monotonic()
                if time.monotonic() - settled_since >= 0.5:
                    return True
            else:
                settled_since = None
        time.sleep(period)
    return False


def _dist(a, b) -> float:
    return math.dist(a, b)


def _speed(e: StateEstimate) -> float:
    return math.sqrt(sum(v * v for v in e.velocity))


def test_takeoff_translate_stop_hold(bridge_and_sim):  # noqa: F811
    """Closed-loop controller gate: from the tilted spawn — take off, level,
    climb to 2 m, translate 10 m along the nose (-x at spawn), stop within
    0.5 m, hold 10 s with < 0.5 m drift and small velocity — against the
    left-handed 3391 mirror, flying with the live sign map."""
    bridge, collisions, truth = bridge_and_sim
    _wait_start(bridge)

    ctl = CascadeRateController(LIVE_CONTROL)
    est = _TruthEstimator(truth)
    yaw0 = -math.pi

    # Takeoff + climb to 2 m over the pad. The controller must level the 17.8 deg
    # tilt immediately or the drone slides toward -x while climbing.
    hover_sp = Setpoint(position=(0.0, 0.0, -2.0), yaw=yaw0)
    ok = _run_cascade(
        bridge, ctl, est, hover_sp, 15.0,
        settle=lambda e: _dist(e.position, hover_sp.position) < 0.3 and _speed(e) < 0.3,
    )
    assert ok, f"takeoff/climb never settled: {est.update(bridge.latest(), [])}"
    scrapes_after_takeoff = len(collisions)

    # Translate 10 m along the current nose direction (yaw ~ -pi -> -x).
    target = (10.0 * math.cos(yaw0), 10.0 * math.sin(yaw0), -2.0)
    leg_sp = Setpoint(position=target, yaw=yaw0)
    ok = _run_cascade(
        bridge, ctl, est, leg_sp, 20.0,
        settle=lambda e: _dist(e.position, target) < 0.4 and _speed(e) < 0.3,
    )
    assert ok, f"translate leg never settled: {est.update(bridge.latest(), [])}"

    # Hold 10 s: bounded drift, no oscillation (velocity stays small).
    positions: list[tuple[float, float, float]] = []
    speeds: list[float] = []

    def _collect(e: StateEstimate) -> bool:
        positions.append(e.position)
        speeds.append(_speed(e))
        return False

    _run_cascade(bridge, ctl, est, leg_sp, 10.0, settle=_collect)
    assert positions, "no telemetry during hold"
    max_err = max(_dist(p, target) for p in positions)
    assert max_err < 0.5, f"hold drifted {max_err:.2f} m from target"
    assert _dist(positions[0], positions[-1]) < 0.5, "position drifted across the hold"
    assert max(speeds) < 0.6, f"velocity not small during hold (peak {max(speeds):.2f})"
    avg_speed = sum(speeds) / len(speeds)
    assert avg_speed < 0.25, f"oscillating hold (mean speed {avg_speed:.2f})"

    # No ground contact after liftoff: the threat-1 scrape count must not grow.
    assert len(collisions) == scrapes_after_takeoff, (
        f"ground contact after takeoff: {len(collisions) - scrapes_after_takeoff} scrapes"
    )

    final = truth.wait_state()
    assert final["pos"][2] < -1.0, f"ended on the ground: {final['pos']}"
