"""End-to-end test: spawn fake_sim, open MAVLinkBridge, verify telemetry round-trips."""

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


def test_only_surviving_telemetry_arrives(bridge_and_sim):
    """AIGP_3379 disables attitude/position/odometry; fake_sim must mirror that."""
    bridge = bridge_and_sim
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if bridge.latest().imu_accel is not None:
            break
        time.sleep(0.05)
    snap = bridge.latest()
    assert snap.imu_accel is not None, "no HIGHRES_IMU received within 5 s"
    assert snap.attitude_rpy is None, "ATTITUDE should be disabled in AIGP_3379"
    assert snap.position_ned is None, "LOCAL_POSITION_NED should be disabled in AIGP_3379"
    assert snap.odom_position is None, "ODOMETRY should be disabled in AIGP_3379"


def test_metrics_show_message_rates(bridge_and_sim):
    bridge = bridge_and_sim
    time.sleep(2.0)
    metrics = bridge.metrics()
    rates = metrics["rates_hz"]
    assert any(r > 0.5 for r in rates.values()), f"no message rate observed: {rates}"


def test_can_send_position_target(bridge_and_sim):
    bridge = bridge_and_sim
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if bridge.latest().imu_accel is not None:
            break
        time.sleep(0.05)
    bridge.send_position_ned(0.0, 0.0, -2.0, yaw=0.0)
