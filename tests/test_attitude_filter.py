"""AttitudeFilter (VQ2 Phase 2) — synthetic unit tests + the 60 s fake_sim gate.

Synthetic tests drive the filter with exact turntable IMU traces (rotation with
the specific force pinned to -g * down_body: rotation-in-place, no translation)
so every failure is the filter's fault, not the data's. They inject the bias
and the acceleration corruption fake_sim's noiseless IMU cannot produce.

The gate test flies fake_sim v3 for ~60 s — closed-loop hops with
CascadeRateController on the truth channel, open-loop aggressive rate bursts,
and fast translation legs (sustained acceleration = gravity gate exercised) —
scoring the angle between estimated and true down-in-body (yaw-invariant
roll/pitch error) against the truth side channel every loop.

Replay of a real VQ1 `telemetry.jsonl` HIGHRES_IMU stream (3390 build, same
negated gyro convention) is a no-divergence / plumbing smoke test only: there
is no attitude truth in those bundles (docs/phase2_handoff.md).
"""

from __future__ import annotations

import json
import math
import time

import pytest

from aigp.control import CascadeRateController
from aigp.estimation import AttitudeFilter
from aigp.estimation.attitude import (
    _down_body,
    _quat_mul,
    _quat_normalize,
)
from aigp.planning import Setpoint
from aigp.settings import load_config
from aigp.state.vehicle_state import VehicleState, quat_to_rpy
from test_controller import LIVE_CONTROL, _TruthEstimator
from test_fake_sim_dynamics import (  # noqa: F401 (fixture)
    DEFAULT_CFG,
    HOVER,
    REPO_ROOT,
    _wait_start,
    bridge_and_sim,
)

G = 9.81
IMU_HZ = 85
DT_US = int(1e6 / IMU_HZ)
LIVE_SIGNS = {"gyro_signs": [-1.0, -1.0, -1.0]}

# Measured pad rest specific force (docs/sim_findings2.md §4): 17.8 deg pitch.
PAD_ACCEL = (-3.00, 0.00, -9.34)
PAD_PITCH = math.asin(-3.00 / 9.81)

REPLAY_BUNDLE = REPO_ROOT / "runs" / "20260727T130252Z" / "telemetry.jsonl"


# ---- synthetic IMU helpers -------------------------------------------------------


def _integrate(q, rates, dt):
    dq = _quat_mul(q, (0.0, *rates))
    return _quat_normalize(tuple(q[i] + 0.5 * dt * dq[i] for i in range(4)))


def _accel_of(q):
    """Specific force of rotation-in-place: f = -g * down_body(q), |f| = g."""
    d = _down_body(q)
    return (-G * d[0], -G * d[1], -G * d[2])


def _tilt_err_deg(qa, qb):
    """Angle between the two attitudes' down-in-body vectors: pure roll/pitch
    error, invariant to yaw (which is a relative datum here)."""
    da, db = _down_body(qa), _down_body(qb)
    dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(da, db, strict=True))))
    return math.degrees(math.acos(dot))


class _Turntable:
    """True-attitude reference rotating in place; first-order substep integration."""

    def __init__(self, q0=(1.0, 0.0, 0.0, 0.0)):
        self.q = q0

    def step(self, rates, dt, substeps=10):
        h = dt / substeps
        for _ in range(substeps):
            self.q = _integrate(self.q, rates, h)


def _feed_static(filt, accel, gyro=(0.0, 0.0, 0.0), seconds=1.0, t_us=0):
    out = None
    for _ in range(int(seconds * IMU_HZ)):
        out = filt.update_imu(accel, gyro, t_us)
        t_us += DT_US
    return out, t_us


# ---- static tilt + initialisation ------------------------------------------------


def test_static_pad_tilt_initialises_and_holds():
    filt = AttitudeFilter({})
    first = filt.update_imu(PAD_ACCEL, (0.0, 0.0, 0.0), 0)
    assert first is not None, "must initialise from the first trusted accel sample"
    assert first.rpy[1] == pytest.approx(PAD_PITCH, abs=math.radians(0.5))
    assert first.rpy[0] == pytest.approx(0.0, abs=math.radians(0.5))
    assert first.rpy[2] == pytest.approx(0.0, abs=1e-9), "yaw datum starts at zero"
    assert not first.converged

    out, _ = _feed_static(filt, PAD_ACCEL, seconds=2.0, t_us=DT_US)
    assert out.rpy[1] == pytest.approx(PAD_PITCH, abs=math.radians(0.3))
    assert out.rpy[0] == pytest.approx(0.0, abs=math.radians(0.3))
    assert out.converged and out.accel_trusted
    assert math.degrees(out.innovation_rad) < 0.2
    assert all(abs(b) < 1e-3 for b in out.gyro_bias)


def test_no_initialisation_under_acceleration():
    filt = AttitudeFilter({})
    assert filt.update(VehicleState()) is None, "no IMU yet -> no estimate"
    # |a| far from g on both sides: no gravity information, must not initialise.
    assert filt.update_imu((-6.0, 0.0, -9.81), (0.0, 0.0, 0.0), 0) is None
    assert filt.update_imu((0.0, 0.0, -7.0), (0.0, 0.0, 0.0), DT_US) is None
    out = filt.update_imu((0.0, 0.0, -G), (0.0, 0.0, 0.0), 2 * DT_US)
    assert out is not None and out.accel_trusted


# ---- rotations -------------------------------------------------------------------


@pytest.mark.parametrize("rates", [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0)])
def test_pure_roll_pitch_rotation_tracked(rates):
    filt = AttitudeFilter({})
    tt = _Turntable()
    t_us = 0
    filt.update_imu(_accel_of(tt.q), rates, t_us)
    steps = int(0.5 * IMU_HZ)
    for _ in range(steps):
        t_us += DT_US
        tt.step(rates, DT_US / 1e6)
        out = filt.update_imu(_accel_of(tt.q), rates, t_us)
    assert _tilt_err_deg(out.quat, tt.q) < 0.5
    angle = steps * (DT_US / 1e6)  # ~0.5 rad about one axis
    axis = 0 if rates[0] else 1
    assert out.rpy[axis] == pytest.approx(angle, abs=0.02)


def test_yaw_integrates_as_relative_datum():
    """No magnetometer: yaw is gyro integration only, exposed relative to init."""
    filt = AttitudeFilter({})
    rates = (0.0, 0.0, 1.0)
    filt.update_imu((0.0, 0.0, -G), rates, 0)
    out = None
    for i in range(1, int(0.5 * IMU_HZ) + 1):
        out = filt.update_imu((0.0, 0.0, -G), rates, i * DT_US)
    expected = (int(0.5 * IMU_HZ)) * DT_US / 1e6
    assert out.rpy[2] == pytest.approx(expected, abs=0.01)
    assert abs(out.rpy[0]) < 1e-3 and abs(out.rpy[1]) < 1e-3


def test_coning_motion_stays_bounded():
    """Continuously rotating rate vector (classic coning): the filter samples
    the rate at 85 Hz while the truth integrates it continuously (substepped) —
    quaternion integration must not accumulate the drift naive euler-angle
    integration would, and trapezoidal sampling must track the transient."""
    filt = AttitudeFilter({})
    tt = _Turntable()
    amp, freq = 1.0, 2.0 * math.pi
    rate_fn = lambda tau: (amp * math.cos(freq * tau), amp * math.sin(freq * tau), 0.0)  # noqa: E731
    filt.update_imu(_accel_of(tt.q), rate_fn(0.0), 0)
    t_us = 0
    substeps = 20
    for i in range(int(10.0 * IMU_HZ)):
        for k in range(substeps):
            tau = (i + (k + 0.5) / substeps) * DT_US / 1e6
            tt.step(rate_fn(tau), DT_US / 1e6 / substeps, substeps=1)
        t_us += DT_US
        out = filt.update_imu(_accel_of(tt.q), rate_fn(t_us / 1e6), t_us)
    assert _tilt_err_deg(out.quat, tt.q) < 1.0


# ---- gyro bias -------------------------------------------------------------------


def test_bias_converges_from_injected_offset():
    filt = AttitudeFilter({})
    bias = (0.02, -0.03, 0.0)
    out, _ = _feed_static(filt, (0.0, 0.0, -G), gyro=bias, seconds=45.0)
    assert out.gyro_bias[0] == pytest.approx(0.02, abs=0.004)
    assert out.gyro_bias[1] == pytest.approx(-0.03, abs=0.004)
    assert abs(out.rpy[0]) < math.radians(0.5)
    assert abs(out.rpy[1]) < math.radians(0.5)
    assert out.converged


def test_yaw_bias_is_unobservable_and_yaw_drifts():
    """The gravity error vector has no component about down, so a z-gyro bias
    cannot be estimated: yaw drifts at the bias rate. That is the physics the
    relative-yaw contract exists for (Phase 4 fixes yaw from gate sightings)."""
    filt = AttitudeFilter({})
    out, _ = _feed_static(filt, (0.0, 0.0, -G), gyro=(0.0, 0.0, 0.01), seconds=10.0)
    assert abs(out.gyro_bias[2]) < 0.002, "z-bias must not pretend to converge"
    assert out.rpy[2] == pytest.approx(0.1, abs=0.02), "yaw drifts at the bias rate"


def test_bias_clamped_to_limit():
    filt = AttitudeFilter({"bias_limit": 0.01})
    out, _ = _feed_static(filt, (0.0, 0.0, -G), gyro=(0.05, 0.0, 0.0), seconds=10.0)
    assert abs(out.gyro_bias[0]) <= 0.01 + 1e-9


def test_bias_frozen_while_manoeuvring():
    """Bias must only adapt quasi-static: a sustained rotation with a (lying)
    in-gate accel would otherwise pump false bias — the measured dominant
    error source in the 60 s gate flight."""
    filt = AttitudeFilter({})
    filt.update_imu((0.0, 0.0, -G), (0.0, 0.0, 0.0), 0)
    t_us = DT_US
    for _ in range(5 * IMU_HZ):
        # Accel claims "level" (norm g) while the gyro says we rotate at 1 rad/s.
        filt.update_imu((0.0, 0.0, -G), (1.0, 0.0, 0.0), t_us)
        t_us += DT_US
    assert filt.estimate.gyro_bias == (0.0, 0.0, 0.0), \
        "bias must not adapt above bias_rate_max"


# ---- gravity gating ---------------------------------------------------------------


def test_gravity_rejected_under_sustained_acceleration():
    """Under real acceleration the accelerometer is NOT a gravity reference:
    with the gate closed and zero gyro the attitude must not move at all."""
    filt = AttitudeFilter({})
    settled, t_us = _feed_static(filt, PAD_ACCEL, seconds=1.0)
    q0, bias0 = settled.quat, settled.gyro_bias

    out = None
    for _ in range(int(5.0 * IMU_HZ)):
        out = filt.update_imu((-6.0, 0.0, -9.81), (0.0, 0.0, 0.0), t_us)
        assert not out.accel_trusted, "|a| = 11.5 must close the gravity gate"
        t_us += DT_US
    assert _tilt_err_deg(out.quat, q0) < 1e-6, "gated-out accel must not tilt the estimate"
    assert out.gyro_bias == bias0, "bias must freeze while the gate is closed"

    out = filt.update_imu(PAD_ACCEL, (0.0, 0.0, 0.0), t_us)
    assert out.accel_trusted, "gate must reopen on a quasi-static sample"


def test_gravity_correction_still_recovers_drift_when_gated_in():
    """Sanity check the gate is not permanently closed: an attitude error with a
    valid accel reference must be pulled out at the kp time constant."""
    filt = AttitudeFilter({})
    filt.update_imu((0.0, 0.0, -G), (0.0, 0.0, 0.0), 0)
    # Corrupt: integrate a false rotation with the gate closed (accel norm off).
    t_us = DT_US
    for _ in range(int(0.5 * IMU_HZ)):
        filt.update_imu((0.0, 0.0, -7.0), (0.6, 0.0, 0.0), t_us)
        t_us += DT_US
    assert abs(filt.estimate.rpy[0]) > math.radians(15)
    out, _ = _feed_static(filt, (0.0, 0.0, -G), seconds=30.0, t_us=t_us)
    assert abs(out.rpy[0]) < math.radians(1.0), "trusted gravity must pull the error out"


# ---- sign conventions --------------------------------------------------------------


def test_gyro_signs_map_wire_frame_to_true_rates():
    """Feeding the negated (wire-frame) gyro through signs [-1,-1,-1] must
    reproduce the identity-signs filter on the true rates, exactly."""
    fa = AttitudeFilter({})
    fb = AttitudeFilter(dict(LIVE_SIGNS))
    tt = _Turntable()
    rates = (0.8, -0.5, 0.3)
    t_us = 0
    fa.update_imu(_accel_of(tt.q), rates, t_us)
    fb.update_imu(_accel_of(tt.q), tuple(-r for r in rates), t_us)
    for _ in range(IMU_HZ):
        t_us += DT_US
        tt.step(rates, DT_US / 1e6)
        a = fa.update_imu(_accel_of(tt.q), rates, t_us)
        b = fb.update_imu(_accel_of(tt.q), tuple(-r for r in rates), t_us)
    assert a.quat == pytest.approx(b.quat, abs=1e-12)
    # Rates are bias-corrected; the transient innovation drains a little into
    # the bias state during rotation, so exactness applies to the quat only.
    assert b.body_rates == pytest.approx(rates, abs=2e-3)
    assert _tilt_err_deg(b.quat, tt.q) < 0.5


def test_default_toml_estimation_section_is_live_ready():
    """config/default.toml carries the measured [-1,-1,-1]: a wire +pitch rate
    must integrate as TRUE nose-down (negative pitch), the VQ1-runaway trap."""
    filt = AttitudeFilter(load_config(DEFAULT_CFG).estimation)
    filt.update_imu((0.0, 0.0, -G), (0.0, 0.0, 0.0), 0)
    t_us = DT_US
    for _ in range(int(0.5 * IMU_HZ)):
        # Accel norm off g: gate closed, so the gyro path is isolated.
        filt.update_imu((0.0, 0.0, -7.0), (0.0, 0.5, 0.0), t_us)
        t_us += DT_US
    assert filt.estimate.rpy[1] == pytest.approx(-0.25, abs=0.02)


def test_bad_gyro_signs_rejected():
    with pytest.raises(ValueError):
        AttitudeFilter({"gyro_signs": [1.0, -1.0]})
    with pytest.raises(ValueError):
        AttitudeFilter({"gyro_signs": [0.5, 1.0, 1.0]})


def test_empty_config_works():
    assert AttitudeFilter({}).kp == 0.25
    assert AttitudeFilter(None).accel_gate == 0.3


# ---- dt robustness -----------------------------------------------------------------


def test_duplicate_and_stale_timestamps_ignored():
    filt = AttitudeFilter({})
    settled, t_us = _feed_static(filt, PAD_ACCEL, seconds=1.0)
    last_t = t_us - DT_US
    q0 = settled.quat

    out = filt.update_imu(PAD_ACCEL, (5.0, 5.0, 5.0), last_t)      # duplicate t
    assert out.quat == q0
    out = filt.update_imu(PAD_ACCEL, (5.0, 5.0, 5.0), last_t - 1)  # out-of-order
    assert out.quat == q0
    # Snapshot-level dedupe: re-seeing the same imu_time_us must not re-integrate.
    snap = VehicleState(imu_accel=PAD_ACCEL, imu_gyro=(5.0, 5.0, 5.0), imu_time_us=last_t)
    assert filt.update(snap).quat == q0


def test_moderate_stall_integrates_fully_dropout_holds():
    """Survive gaps, per the 3390 47 Hz build lesson — in two regimes.
    A scheduler stall below max_dt must integrate its FULL dt (clamping it
    silently drops rotation — the original 60 s gate failure). A real dropout
    beyond max_dt must hold attitude: mid-gap motion is unknown, and endpoint
    rates integrated across seconds would rotate arbitrarily far wrong."""
    filt = AttitudeFilter({})
    _, t_us = _feed_static(filt, (0.0, 0.0, -G), seconds=0.5)
    # 200 ms stall at 1 rad/s (trapezoid: pre-stall sample was 0 rad/s).
    out = filt.update_imu((0.0, 0.0, -7.0), (1.0, 0.0, 0.0), t_us + 200_000)
    assert out.rpy[0] == pytest.approx(0.5 * 1.0 * 0.2, abs=0.01), \
        f"stall below max_dt must integrate fully: roll={out.rpy[0]}"
    roll_before = out.rpy[0]
    # 5 s dropout while "rotating": attitude must hold, not add ~5 rad.
    out = filt.update_imu((0.0, 0.0, -7.0), (1.0, 0.0, 0.0), t_us + 5_200_000)
    assert out.rpy[0] == pytest.approx(roll_before, abs=1e-6), \
        f"dropout must hold attitude: roll={out.rpy[0]}"


# ---- real IMU replay (plumbing / no-divergence smoke, not an accuracy gate) --------


@pytest.mark.skipif(not REPLAY_BUNDLE.exists(), reason="VQ1 run bundle not present")
def test_replay_real_vq1_imu_stream_no_divergence():
    filt = AttitudeFilter(dict(LIVE_SIGNS))
    first = None
    max_tilt = 0.0
    n = 0
    with REPLAY_BUNDLE.open(encoding="utf-8") as fh:
        for line in fh:
            obj = json.loads(line)
            if obj["type"] != "HIGHRES_IMU":
                continue
            m = obj["msg"]
            out = filt.update_imu(
                (m["xacc"], m["yacc"], m["zacc"]),
                (m["xgyro"], m["ygyro"], m["zgyro"]),
                m["time_usec"],
            )
            if out is None:
                continue
            n += 1
            assert all(math.isfinite(c) for c in out.quat), f"NaN at sample {n}"
            first = first or out
            max_tilt = max(max_tilt, abs(out.rpy[0]), abs(out.rpy[1]))
    assert n > 5000, f"replay too short to mean anything: {n} samples"
    # Initialised at rest on the tilted pad, like the live boot will.
    assert first.rpy[1] == pytest.approx(PAD_PITCH, abs=math.radians(1.0))
    assert max_tilt < math.radians(60), f"tilt diverged during replay: {max_tilt}"
    assert math.sqrt(sum(b * b for b in filt.estimate.gyro_bias)) < 0.1


# ---- the Phase 2 hard gate: 60 s fake_sim flight with aggressive manoeuvres --------

# Wire-frame open-loop bursts (rad/s): each flown +0.4 s then -0.4 s, then a
# closed-loop recovery. 1.5 rad/s x 0.4 s ~ 34 deg excursions on mixed axes.
BURSTS = [
    (1.5, 0.0, 0.0),
    (0.0, 1.4, 0.0),
    (0.0, 0.0, 1.2),
    (1.0, -1.0, 0.0),
    (-1.0, 0.8, 0.8),
]


def test_gate_60s_flight_roll_pitch_error(bridge_and_sim):  # noqa: F811
    """Phase 2 hard gate (docs/plan2.md): roll/pitch error < ~2 deg over a 60 s
    fake_sim flight including aggressive manoeuvres and sustained-acceleration
    legs, scored against the truth channel. The scored error includes truth
    sampling skew (~60 Hz channel), so the tail is judged at p95."""
    bridge, _, truth = bridge_and_sim
    _wait_start(bridge)
    ctl = CascadeRateController(LIVE_CONTROL)
    est = _TruthEstimator(truth)
    filt = AttitudeFilter(dict(LIVE_SIGNS))
    errors: list[float] = []

    def run(seconds, *, sp=None, rates=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            snap = bridge.latest()
            if sp is not None:
                ctl.step(est.update(snap, []), sp, bridge)
            else:
                bridge.send_rates(*rates)
            out = filt.update(snap)
            s = truth.state()
            if out is not None and s is not None:
                errors.append(_tilt_err_deg(out.quat, tuple(s["quat"])))
            time.sleep(1.0 / 90.0)

    def here():
        s = truth.wait_state()
        return tuple(s["pos"]), quat_to_rpy(tuple(s["quat"]))[2]

    t0 = time.monotonic()
    hover = Setpoint(position=(0.0, 0.0, -5.0), yaw=-math.pi)
    run(10.0, sp=hover)

    for wr, wp, wy in BURSTS:
        run(0.4, rates=(wr, wp, wy, HOVER + 0.06))
        run(0.4, rates=(-wr, -wp, -wy, HOVER + 0.06))
        pos, yaw = here()
        run(3.5, sp=Setpoint(position=(pos[0], pos[1], -5.0), yaw=yaw))

    # Fast translation legs: sustained tilt + acceleration, gravity gate closed
    # for long stretches — the no-divergence-under-acceleration clause.
    for dx in (14.0, -14.0):
        pos, yaw = here()
        run(7.0, sp=Setpoint(position=(pos[0] + dx, pos[1], -5.0), yaw=yaw, max_speed=6.0))

    pos, yaw = here()
    final = Setpoint(position=(pos[0], pos[1], -5.0), yaw=yaw)
    while time.monotonic() - t0 < 62.0:
        run(1.0, sp=final)

    assert len(errors) >= 3000, f"too few scored samples: {len(errors)}"
    errors.sort()
    mean = sum(errors) / len(errors)
    p95 = errors[int(0.95 * len(errors))]
    assert mean < 1.0, f"mean roll/pitch error {mean:.2f} deg"
    assert p95 < 2.0, f"p95 roll/pitch error {p95:.2f} deg (max {errors[-1]:.2f})"
    assert errors[-1] < 10.0, f"transient roll/pitch error {errors[-1]:.2f} deg"

    out = filt.estimate
    assert out is not None and out.converged
    bias_norm = math.sqrt(sum(b * b for b in out.gyro_bias))
    assert bias_norm < 0.02, f"noiseless sim: bias must stay ~0, got {bias_norm:.4f}"
