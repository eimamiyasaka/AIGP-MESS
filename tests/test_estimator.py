"""PoseTelemetryEstimator (VQ1 Phase 2).

Unit-tests the quat->euler path (including the yaw = ±π regime where the sim's
ATTITUDE euler stream flickers its pitch sign), staleness flagging, and the
recorded Session-2b telemetry shapes; then checks the estimator against a live
fake_sim stream, where it must emit a *stable* attitude even though the raw
ATTITUDE stream flickers.
"""

from __future__ import annotations

import math
import socket
import subprocess
import sys
import time
from contextlib import closing
from pathlib import Path

import pytest

from aigp.comms.mavlink_bridge import MAVLinkBridge
from aigp.estimation import PoseTelemetryEstimator
from aigp.settings import load_config
from aigp.state.vehicle_state import VehicleState, quat_to_rpy

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CFG = REPO_ROOT / "config" / "default.toml"
FAKE_SIM = REPO_ROOT / "tools" / "fake_sim.py"

# Measured pad-rest odometry quaternion (docs/sim_findings.md §1, Session 2b).
SESSION_2B_QUAT = (0.001, -0.155, 0.000, -0.988)


def _euler_to_quat(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


# ---- quat -> euler ---------------------------------------------------------


@pytest.mark.parametrize(
    "rpy",
    [
        (0.0, 0.0, 0.0),
        (0.1, -0.2, 0.3),
        (-0.4, 0.25, -1.2),
        # The regime that breaks the sim's own euler stream: yaw at/near ±π.
        (0.0, -0.311, math.pi - 1e-4),
        (0.0, -0.311, -math.pi + 1e-4),
        (0.0, 0.311, -3.1406),
        (0.2, -0.1, 3.1406),
    ],
)
def test_quat_to_rpy_roundtrip(rpy):
    out = quat_to_rpy(_euler_to_quat(*rpy))
    assert out[0] == pytest.approx(rpy[0], abs=1e-5)
    assert out[1] == pytest.approx(rpy[1], abs=1e-5)
    # Yaw compares on the circle (±π is the same heading).
    dyaw = math.atan2(math.sin(out[2] - rpy[2]), math.cos(out[2] - rpy[2]))
    assert dyaw == pytest.approx(0.0, abs=1e-5)


def test_quat_to_rpy_session_2b_pad_pose():
    roll, pitch, yaw = quat_to_rpy(SESSION_2B_QUAT)
    assert roll == pytest.approx(0.0, abs=0.01)
    assert pitch == pytest.approx(-0.311, abs=0.005)
    assert abs(yaw) == pytest.approx(math.pi, abs=0.01)


# ---- estimator unit behaviour ---------------------------------------------


def _fresh_state(**overrides) -> VehicleState:
    now_us = int(time.time() * 1e6)
    fields = {
        "position_ned": (-0.00, 0.00, 0.02),
        "velocity_ned": (0.0, 0.0, -0.0),
        "position_time_us": now_us,
        "odom_position": (-0.00, 0.00, 0.02),
        "odom_orientation": SESSION_2B_QUAT,
        "odom_time_us": now_us,
        "imu_gyro": (0.001, 0.002, -0.003),
        "imu_accel": (-3.00, -0.00, -9.34),
        "imu_time_us": now_us,
    }
    fields.update(overrides)
    return VehicleState(**fields)


def test_estimate_from_session_2b_shapes():
    est = PoseTelemetryEstimator().update(_fresh_state(), [])
    assert est.position == pytest.approx((0.0, 0.0, 0.02))
    assert est.velocity == pytest.approx((0.0, 0.0, 0.0))
    assert est.attitude_quat == SESSION_2B_QUAT
    assert est.attitude_rpy[1] == pytest.approx(-0.311, abs=0.005)
    assert abs(est.attitude_rpy[2]) == pytest.approx(math.pi, abs=0.01)
    assert est.angular_velocity == pytest.approx((0.001, 0.002, -0.003))
    assert not est.stale
    assert est.stale_sources == ()


def test_attitude_comes_from_quat_not_the_flickering_euler_stream():
    # Poison the ATTITUDE-derived euler with the wrong (flickered) pitch sign;
    # the estimate must still follow the quaternion.
    state = _fresh_state(attitude_rpy=(0.0, +0.311, -3.140))
    est = PoseTelemetryEstimator().update(state, [])
    assert est.attitude_rpy[1] == pytest.approx(-0.311, abs=0.005)


def test_world_velocity_comes_from_local_position_not_odometry():
    # ODOMETRY velocity is body-frame — a correct estimator must ignore it.
    state = _fresh_state(velocity_ned=(1.0, 2.0, 3.0), odom_velocity=(-9.0, -9.0, -9.0))
    est = PoseTelemetryEstimator().update(state, [])
    assert est.velocity == pytest.approx((1.0, 2.0, 3.0))


def test_quat_signs_recover_true_attitude_from_live_convention():
    """Session 3d (2026-07-27): the LIVE sim's ODOMETRY quat is a left-handed
    export — x and z vector components negated. With quat_signs [1,-1,1,-1]
    the estimator must recover the true attitude; the pad pose is degenerate
    in roll, so test with a pure roll: true roll +0.5 arrives with x flipped."""
    q_true = _euler_to_quat(0.5, 0.0, 0.0)
    q_live = (q_true[0], -q_true[1], q_true[2], -q_true[3])
    state = _fresh_state(odom_orientation=q_live)

    raw = PoseTelemetryEstimator().update(state, [])
    assert raw.attitude_rpy[0] == pytest.approx(-0.5, abs=1e-5), \
        "without the map the roll sign is wrong (the Session-3c runaway)"

    fixed = PoseTelemetryEstimator(
        quat_signs=(1.0, -1.0, 1.0, -1.0)).update(state, [])
    assert fixed.attitude_rpy[0] == pytest.approx(0.5, abs=1e-5)
    assert fixed.attitude_quat == pytest.approx(q_true)


def test_gyro_signs_map_raw_gyro_to_true_rates():
    state = _fresh_state(imu_gyro=(0.1, -0.2, 0.3))
    est = PoseTelemetryEstimator(gyro_signs=(-1.0, -1.0, -1.0)).update(state, [])
    assert est.angular_velocity == pytest.approx((-0.1, 0.2, -0.3))


def test_bad_sign_maps_rejected():
    with pytest.raises(ValueError):
        PoseTelemetryEstimator(quat_signs=(1.0, -1.0, 1.0))
    with pytest.raises(ValueError):
        PoseTelemetryEstimator(gyro_signs=(1.0, -1.0))


def test_staleness_flags_per_source():
    old_us = int(time.time() * 1e6) - 2_000_000  # 2 s ago > 0.5 s window
    est = PoseTelemetryEstimator(stale_after_s=0.5)

    assert est.update(_fresh_state(position_time_us=old_us), []).stale_sources == \
        ("local_position",)
    assert est.update(_fresh_state(odom_time_us=old_us), []).stale_sources == ("odometry",)
    assert est.update(_fresh_state(imu_time_us=old_us), []).stale_sources == ("imu",)

    all_stale = est.update(
        _fresh_state(position_time_us=old_us, odom_time_us=old_us, imu_time_us=old_us), [])
    assert all_stale.stale
    assert all_stale.stale_sources == ("local_position", "odometry", "imu")


def test_never_arrived_sources_are_stale_and_zero_filled():
    est = PoseTelemetryEstimator().update(VehicleState(), [])
    assert est.stale
    assert est.stale_sources == ("local_position", "odometry", "imu")
    assert est.position == (0.0, 0.0, 0.0)
    assert est.attitude_quat == (1.0, 0.0, 0.0, 0.0)
    assert est.attitude_rpy == pytest.approx((0.0, 0.0, 0.0))


# ---- live fake_sim stream --------------------------------------------------


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def bridge_and_sim():
    """Spawn fake_sim, yield (bridge, sim process) — the test kills the sim to
    exercise staleness."""
    cfg = load_config(DEFAULT_CFG)
    port = _free_port()
    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet", "--udp-url", f"udpout:127.0.0.1:{port}"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        cwd=str(REPO_ROOT),
    )
    try:
        with MAVLinkBridge(
            f"udpin:127.0.0.1:{port}",
            system_id=cfg.link.system_id,
            component_id=cfg.link.component_id,
        ) as bridge:
            yield bridge, proc
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=1.0)


def test_estimator_on_fake_sim_stream_then_link_loss(bridge_and_sim):
    bridge, proc = bridge_and_sim
    estimator = PoseTelemetryEstimator(stale_after_s=0.5)

    deadline = time.monotonic() + 10.0
    est = None
    while time.monotonic() < deadline:
        est = estimator.update(bridge.latest(), [])
        if not est.stale:
            break
        time.sleep(0.05)
    assert est is not None and not est.stale, f"estimator never went live: {est}"

    # Pad rest pose, and a STABLE attitude: sample repeatedly — the raw ATTITUDE
    # euler flickers its pitch sign, the quaternion-derived estimate must not.
    raw_pitches: list[float] = []
    for _ in range(30):
        snap = bridge.latest()
        est = estimator.update(snap, [])
        assert est.position == pytest.approx((0.0, 0.0, 0.02), abs=0.05)
        assert est.attitude_rpy[1] == pytest.approx(-0.311, abs=0.02)
        assert abs(est.attitude_rpy[2]) == pytest.approx(math.pi, abs=0.01)
        if snap.attitude_rpy is not None:
            raw_pitches.append(snap.attitude_rpy[1])
        time.sleep(0.03)
    assert any(p > 0.2 for p in raw_pitches), \
        "expected to catch the raw ATTITUDE pitch-sign flicker while sampling"

    # Kill the sim: every source must go stale within the window.
    proc.terminate()
    proc.wait(timeout=3.0)
    time.sleep(1.0)
    est = estimator.update(bridge.latest(), [])
    assert est.stale
    assert est.stale_sources == ("local_position", "odometry", "imu")
