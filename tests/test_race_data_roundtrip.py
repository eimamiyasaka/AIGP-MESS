"""Offline parity test: fake_sim emits race + track data, the bridge decodes it.

Proves the emit -> decode -> VehicleState path end-to-end (VQ1 Phase 0) so the rest of
the stack can rely on track_gates / race_status being populated in CI.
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

# Must match tools/fake_sim.py:_DEFAULT_GATES.
EXPECTED_GATE_COUNT = 3
EXPECTED_FIRST_GATE = (0, (5.0, 0.0, -2.0), (1.0, 0.0, 0.0, 0.0), 1.5, 1.5)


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
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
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


def test_track_gates_decode(bridge_and_sim):
    bridge = bridge_and_sim
    snap = _wait_until(bridge, lambda s: len(s.track_gates) == EXPECTED_GATE_COUNT)
    assert len(snap.track_gates) == EXPECTED_GATE_COUNT, "track gates never decoded"

    g = snap.track_gates[0]
    gid, pos, quat, w, h = EXPECTED_FIRST_GATE
    assert g.gate_id == gid
    assert g.position_ned == pytest.approx(pos)
    assert g.orientation_ned == pytest.approx(quat)
    assert g.width == pytest.approx(w)
    assert g.height == pytest.approx(h)


def test_race_status_active(bridge_and_sim):
    bridge = bridge_and_sim
    snap = _wait_until(bridge, lambda s: s.race_status.is_active)
    assert snap.race_status.is_active, "race never became active"
    assert snap.race_status.active_gate_index == 0
    assert not snap.race_status.is_finished
