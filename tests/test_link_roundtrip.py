"""End-to-end test: spawn fake_sim, open MAVLinkBridge, verify telemetry round-trips.

Asserts the *measured 3391* budget (docs/sim_findings2.md): ATTITUDE /
LOCAL_POSITION_NED / ODOMETRY are ABSENT (they were present on 3390), the IMU
and actuator streams are live at their measured rates, and no track data ever
arrives.
"""

from __future__ import annotations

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

_GONE_STREAMS = ("ATTITUDE", "LOCAL_POSITION_NED", "ODOMETRY")


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def bridge_and_sim():
    """Start fake_sim on a free port, yield a connected MAVLinkBridge."""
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


def test_pose_streams_absent_imu_present(bridge_and_sim):
    """3391 sends no pose telemetry; the IMU carries the measured tilted-pad
    rest values and the actuator echo idles at 0.05."""
    bridge = bridge_and_sim
    snap = _wait_until(bridge, lambda s: s.imu_accel is not None)
    assert snap.imu_accel is not None, "no HIGHRES_IMU received"

    time.sleep(3.0)
    counts = bridge.metrics()["counts"]
    for stream in _GONE_STREAMS:
        assert counts.get(stream, 0) == 0, f"{stream} must be ABSENT on the 3391 mirror"

    rates = bridge.metrics()["rates_hz"]
    assert rates.get("HIGHRES_IMU", 0.0) > 50.0, f"HIGHRES_IMU rate too low: {rates}"
    assert rates.get("ACTUATOR_OUTPUT_STATUS", 0.0) > 50.0, f"ACTUATOR: {rates}"

    snap = bridge.latest()
    assert snap.attitude_rpy is None and snap.position_ned is None \
        and snap.odom_position is None, "pose fields must stay unpopulated"
    # Pad rest IMU (sim_findings2 §4): 17.8 deg tilt, |a| = 9.81.
    assert snap.imu_accel == pytest.approx((-3.00, 0.0, -9.34), abs=0.15)
    assert snap.imu_gyro == pytest.approx((0.0, 0.0, 0.0), abs=0.01)
    assert snap.motor_rpms == pytest.approx((0.05,) * 4, abs=0.01)


def test_race_status_live_and_no_track_data(bridge_and_sim):
    bridge = bridge_and_sim
    snap = _wait_until(bridge, lambda s: s.race_status.race_start_boot_time_ms >= 0)
    assert snap.race_status.is_active, "race status never became active"

    time.sleep(2.0)
    counts = bridge.metrics()["counts"]
    assert counts.get("DATA_TRANSMISSION_HANDSHAKE", 0) == 0, \
        "3391 never transmits track data"
    assert len(bridge.latest().track_gates) == 0, "gate map must stay empty"


def test_can_send_position_target(bridge_and_sim):
    bridge = bridge_and_sim
    _wait_until(bridge, lambda s: s.imu_accel is not None)
    bridge.send_position_ned(0.0, 0.0, -2.0, yaw=0.0)
