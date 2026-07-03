"""Offline parity test: fake_sim emits race + track data, the bridge decodes it.

Proves the emit -> decode -> VehicleState path end-to-end (VQ1 Phase 0). Mirrors
AIGP_3379: the track header still carries a gate count + ids, but per-gate poses are
nulled, and the race only becomes active after arming.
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

# Must match the gate count in tools/fake_sim.py:GATE_CENTERS.
EXPECTED_GATE_COUNT = 3


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def bridge_and_sim():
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


def _wait_until(bridge: MAVLinkBridge, predicate, timeout: float = 8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        snap = bridge.latest()
        if predicate(snap):
            return snap
        time.sleep(0.05)
    return bridge.latest()


def test_track_header_decode(bridge_and_sim):
    bridge = bridge_and_sim
    snap = _wait_until(bridge, lambda s: len(s.track_gates) == EXPECTED_GATE_COUNT)
    assert len(snap.track_gates) == EXPECTED_GATE_COUNT, "track header never decoded"

    # AIGP_3379 nulls per-gate poses/dimensions; only the count + ids survive.
    for i, g in enumerate(snap.track_gates):
        assert g.gate_id == i
        assert g.position_ned == pytest.approx((0.0, 0.0, 0.0))
        assert g.orientation_ned == pytest.approx((0.0, 0.0, 0.0, 0.0))
        assert g.width == pytest.approx(0.0)
        assert g.height == pytest.approx(0.0)


def test_race_status_active_after_arm(bridge_and_sim):
    bridge = bridge_and_sim
    # The race only goes active once armed. Arm with bounded retry: a single UDP command
    # can be dropped, so resend until the armed flag is observed.
    _wait_until(bridge, lambda s: s.last_heartbeat_us is not None)
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline and not bridge.latest().armed:
        bridge.arm()
        time.sleep(0.2)
    assert bridge.latest().armed, "failed to arm"
    snap = _wait_until(bridge, lambda s: s.race_status.is_active, timeout=8.0)
    assert snap.race_status.is_active, "race never became active after arming"
    assert snap.race_status.active_gate_index == 0
    assert not snap.race_status.is_finished
