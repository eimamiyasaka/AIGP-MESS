"""fake_sim commanded-motion model (VQ1 Phase 0).

The AIGP_3379 mirror gives no position telemetry, so we verify the offline dynamics the
way the real stack must: arm, drive forward with velocity setpoints, and watch the
authoritative scoring signal (active_gate_index) advance to a finish. This is the closed
loop the rest of the stack tests against.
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

# Must match tools/fake_sim.py:GATE_CENTERS.
EXPECTED_GATE_COUNT = 3


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def bridge_and_sim():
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


def _wait_until(bridge: MAVLinkBridge, predicate, timeout: float = 8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        snap = bridge.latest()
        if predicate(snap):
            return snap
        time.sleep(0.05)
    return bridge.latest()


def _arm(bridge: MAVLinkBridge, timeout: float = 5.0) -> bool:
    """Arm with bounded retry — a single UDP command can be dropped, so resend until
    the armed flag is observed (the same handshake the real arming sequence needs)."""
    _wait_until(bridge, lambda s: s.last_heartbeat_us is not None)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        bridge.arm()
        if bridge.latest().armed:
            return True
        time.sleep(0.2)
    return bridge.latest().armed


def test_arming_is_reflected_in_heartbeat(bridge_and_sim):
    bridge = bridge_and_sim
    _wait_until(bridge, lambda s: s.last_heartbeat_us is not None)
    assert not bridge.latest().armed, "should start disarmed"
    assert _arm(bridge), "armed flag never reflected after arm command"


def test_velocity_setpoints_advance_gates_to_finish(bridge_and_sim):
    bridge = bridge_and_sim
    assert _arm(bridge), "failed to arm"
    # Hold until the race is active before commanding, so we don't drift past gate 0
    # during the arm-to-start delay.
    _wait_until(bridge, lambda s: s.race_status.is_active, timeout=8.0)

    deadline = time.monotonic() + 25.0
    while time.monotonic() < deadline:
        bridge.send_velocity_ned(2.0, 0.0, 0.0)  # steady push north through the gates
        if bridge.latest().race_status.is_finished:
            break
        time.sleep(0.05)

    rs = bridge.latest().race_status
    assert rs.is_finished, f"race never finished (active_gate_index={rs.active_gate_index})"
    assert rs.active_gate_index == EXPECTED_GATE_COUNT
    assert rs.last_gate_race_time >= 0
