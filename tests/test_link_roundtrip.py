"""End-to-end test: spawn fake_sim, open Link, verify telemetry round-trips."""

from __future__ import annotations

import socket
import subprocess
import sys
import time
from contextlib import closing
from pathlib import Path

import pytest

from aigp.comms.link import Link
from aigp.config import LinkConfig, load_config

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CFG = REPO_ROOT / "config" / "default.toml"
FAKE_SIM = REPO_ROOT / "tools" / "fake_sim.py"


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def link_and_sim(tmp_path):
    """Start a fake_sim subprocess on a free port, yield a Link bound to it."""
    cfg = load_config(DEFAULT_CFG)
    port = _free_port()
    sim_url = f"udpout:127.0.0.1:{port}"
    link_url = f"udpin:127.0.0.1:{port}"

    link_cfg = LinkConfig(
        udp_url=link_url,
        heartbeat_hz=cfg.link.heartbeat_hz,
        command_rate_hz=cfg.link.command_rate_hz,
        system_id=cfg.link.system_id,
        component_id=cfg.link.component_id,
    )

    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet", "--udp-url", sim_url],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        cwd=str(REPO_ROOT),
    )
    try:
        with Link(link_cfg) as link:
            yield link
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=1.0)


def test_telemetry_arrives(link_and_sim):
    link = link_and_sim
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        snap = link.latest()
        if snap.attitude_rpy is not None and snap.position_local is not None:
            break
        time.sleep(0.05)
    snap = link.latest()
    assert snap.attitude_rpy is not None, "no ATTITUDE received within 5 s"
    assert snap.position_local is not None, "no ODOMETRY received within 5 s"
    assert snap.imu_accel is not None, "no HIGHRES_IMU received within 5 s"


def test_metrics_show_message_rates(link_and_sim):
    link = link_and_sim
    # Let several messages flow.
    time.sleep(2.0)
    metrics = link.metrics()
    rates = metrics["rates_hz"]
    # Some non-zero rate for at least the heartbeat or attitude streams.
    assert any(r > 0.5 for r in rates.values()), f"no message rate observed: {rates}"


def test_can_send_position_target(link_and_sim):
    link = link_and_sim
    # Wait until the link has seen at least one inbound message so it has a
    # destination address to send back to.
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if link.latest().attitude_rpy is not None:
            break
        time.sleep(0.05)
    # Should not raise.
    link.send_position_target_local_ned(0.0, 0.0, -2.0, yaw=0.0)
