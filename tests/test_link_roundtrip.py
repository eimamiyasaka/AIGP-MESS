"""End-to-end test: spawn fake_sim, open MAVLinkBridge, verify telemetry round-trips.

Asserts the *measured 3390* budget (docs/sim_findings.md): ATTITUDE /
LOCAL_POSITION_NED / ODOMETRY are PRESENT and live (they were absent on 3379), and
track data carries the real 6-gate map at race start.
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
from aigp.settings import load_config

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CFG = REPO_ROOT / "config" / "default.toml"
FAKE_SIM = REPO_ROOT / "tools" / "fake_sim.py"

EXPECTED_GATE_COUNT = 6


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def bridge_and_sim():
    """Start fake_sim on a free port, yield a connected MAVLinkBridge."""
    cfg = load_config(DEFAULT_CFG)
    port = _free_port()
    sim_url = f"udpout:127.0.0.1:{port}"
    link_url = f"udpin:127.0.0.1:{port}"

    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet", "--udp-url", sim_url],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        cwd=str(REPO_ROOT),
    )
    try:
        with MAVLinkBridge(
            link_url,
            system_id=cfg.link.system_id,
            component_id=cfg.link.component_id,
        ) as bridge:
            yield bridge
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=1.0)


def _wait_until(bridge: MAVLinkBridge, predicate, timeout: float = 10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        snap = bridge.latest()
        if predicate(snap):
            return snap
        time.sleep(0.05)
    return bridge.latest()


def test_pose_telemetry_present_and_live(bridge_and_sim):
    """3390 sends attitude/position/odometry again; values must be the measured
    pad-rest pose, not nulled placeholders."""
    bridge = bridge_and_sim
    snap = _wait_until(
        bridge,
        lambda s: s.attitude_rpy is not None
        and s.position_ned is not None
        and s.odom_orientation is not None
        and s.imu_accel is not None,
    )
    assert snap.attitude_rpy is not None, "no ATTITUDE received"
    assert snap.position_ned is not None, "no LOCAL_POSITION_NED received"
    assert snap.odom_position is not None, "no ODOMETRY received"
    assert snap.imu_accel is not None, "no HIGHRES_IMU received"

    # Pad rest pose (sim_findings §1).
    assert snap.position_ned == pytest.approx((0.0, 0.0, 0.02), abs=0.05)
    assert snap.velocity_ned == pytest.approx((0.0, 0.0, 0.0), abs=0.05)
    qw, qx, qy, qz = snap.odom_orientation
    assert abs(qx) == pytest.approx(0.155, abs=0.02)
    assert abs(qz) == pytest.approx(0.988, abs=0.02)
    _, pitch, yaw = snap.attitude_rpy
    assert abs(pitch) == pytest.approx(0.311, abs=0.02)  # sign flickers near yaw=±pi
    assert abs(yaw) == pytest.approx(math.pi, abs=0.01)
    assert snap.imu_accel == pytest.approx((-3.00, 0.0, -9.34), abs=0.15)
    assert snap.motor_rpms == pytest.approx((0.05,) * 4, abs=0.01)


def test_pose_stream_rates_are_live(bridge_and_sim):
    bridge = bridge_and_sim
    time.sleep(3.0)
    rates = bridge.metrics()["rates_hz"]
    # Generous lower bounds for scheduler jitter; measured targets are 115/94/73/95.
    assert rates.get("ATTITUDE", 0.0) > 60.0, f"ATTITUDE rate too low: {rates}"
    assert rates.get("LOCAL_POSITION_NED", 0.0) > 50.0, f"LOCAL_POSITION_NED: {rates}"
    assert rates.get("ODOMETRY", 0.0) > 40.0, f"ODOMETRY rate too low: {rates}"
    assert rates.get("HIGHRES_IMU", 0.0) > 50.0, f"HIGHRES_IMU rate too low: {rates}"


def test_track_data_carries_real_six_gate_map(bridge_and_sim):
    """Track data arrives at race start with 6 gates carrying genuine poses
    (sim_findings §1 table) — not the nulled placeholders of 3379."""
    bridge = bridge_and_sim
    snap = _wait_until(bridge, lambda s: len(s.track_gates) == EXPECTED_GATE_COUNT)
    assert len(snap.track_gates) == EXPECTED_GATE_COUNT, "6-gate track data never arrived"

    for i, g in enumerate(snap.track_gates):
        assert g.gate_id == i
        assert g.orientation_ned == pytest.approx((0.707, 0.0, 0.0, 0.707), abs=0.001)
        assert g.width == pytest.approx(2.72)
        assert g.height == pytest.approx(2.72)
    # Course geometry: along -x, descending, first/last gates at the measured poses.
    xs = [g.position_ned[0] for g in snap.track_gates]
    assert xs == sorted(xs, reverse=True), f"gates not ordered along -x: {xs}"
    assert snap.track_gates[0].position_ned == pytest.approx((-23.30, -0.40, -0.03), abs=0.01)
    assert snap.track_gates[5].position_ned == pytest.approx((-159.19, -4.40, 25.97), abs=0.01)


def test_can_send_position_target(bridge_and_sim):
    bridge = bridge_and_sim
    _wait_until(bridge, lambda s: s.imu_accel is not None)
    bridge.send_position_ned(0.0, 0.0, -2.0, yaw=0.0)
