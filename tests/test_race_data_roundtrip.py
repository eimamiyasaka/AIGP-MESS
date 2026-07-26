"""Offline parity test: fake_sim race protocol matches the measured 3390 behaviour.

The VQ auto-arms and starts its own countdown (race_start_boot_time_ms lands ~3.3 s
after session start / reset); a reset respawns on the pad still armed, restarts the
countdown, and does NOT rewind active_gate_index. See docs/sim_findings.md.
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


def _wait_until(bridge: MAVLinkBridge, predicate, timeout: float = 10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        snap = bridge.latest()
        if predicate(snap):
            return snap
        time.sleep(0.05)
    return bridge.latest()


def test_race_auto_arms_and_countdown_elapses(bridge_and_sim):
    bridge = bridge_and_sim
    # The VQ auto-arms at session start — no arm command is sent in this test.
    snap = _wait_until(bridge, lambda s: s.armed)
    assert snap.armed, "sim never auto-armed"

    snap = _wait_until(bridge, lambda s: s.race_status.race_start_boot_time_ms >= 0)
    rs = snap.race_status
    assert rs.is_active, "race never became active"
    assert rs.active_gate_index == 0
    assert not rs.is_finished

    # The countdown then elapses (~3.3 s after session start).
    snap = _wait_until(
        bridge,
        lambda s: 0 <= s.race_status.race_start_boot_time_ms <= s.race_status.sim_boot_time_ms,
    )
    rs = snap.race_status
    assert rs.sim_boot_time_ms >= rs.race_start_boot_time_ms >= 0, \
        f"countdown never elapsed: {rs}"


def test_reset_restarts_countdown_keeps_armed_and_index(bridge_and_sim):
    bridge = bridge_and_sim
    _wait_until(
        bridge,
        lambda s: s.armed
        and 0 <= s.race_status.race_start_boot_time_ms <= s.race_status.sim_boot_time_ms,
    )

    # Send reset with bounded retry (a single UDP command can be dropped) until a
    # fresh countdown is observed: the boot clock re-zeroes, so start_ms lands
    # ~3.3 s after ~0 and sim_boot < start_ms for a while.
    deadline = time.monotonic() + 10.0
    in_countdown = None
    while time.monotonic() < deadline and in_countdown is None:
        bridge.reset_sim()
        t_end = time.monotonic() + 1.0
        while time.monotonic() < t_end:
            rs = bridge.latest().race_status
            if 0 <= rs.sim_boot_time_ms < rs.race_start_boot_time_ms:
                in_countdown = rs
                break
            time.sleep(0.05)
    assert in_countdown is not None, "never observed a countdown after reset"

    # Measured reset semantics: boot clock restarts (start_ms lands ~3.3 s after
    # reboot), drone stays armed, gate index does not rewind.
    assert in_countdown.race_start_boot_time_ms < 10_000, \
        f"boot clock did not restart: {in_countdown}"
    assert bridge.latest().armed, "reset must keep the drone armed"
    assert in_countdown.active_gate_index == 0

    snap = _wait_until(
        bridge,
        lambda s: s.race_status.sim_boot_time_ms >= s.race_status.race_start_boot_time_ms,
    )
    assert snap.race_status.sim_boot_time_ms >= snap.race_status.race_start_boot_time_ms, \
        "countdown never elapsed after reset"


def test_track_data_retransmitted_after_reset(bridge_and_sim):
    bridge = bridge_and_sim
    _wait_until(bridge, lambda s: len(s.track_gates) == 6)
    # The decoded gates persist in bridge state, so detect the *retransmission*
    # by the track handshake count going up after a reset. A fresh client that
    # missed the race-start burst relies on exactly this behaviour.
    before = bridge.metrics()["counts"].get("DATA_TRANSMISSION_HANDSHAKE", 0)
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        bridge.reset_sim()
        time.sleep(0.5)
        if bridge.metrics()["counts"].get("DATA_TRANSMISSION_HANDSHAKE", 0) > before:
            break
    after = bridge.metrics()["counts"].get("DATA_TRANSMISSION_HANDSHAKE", 0)
    assert after > before, "track data not retransmitted after reset"
    snap = bridge.latest()
    assert len(snap.track_gates) == 6
    assert snap.track_gates[2].position_ned == pytest.approx((-74.59, 1.20, 13.67), abs=0.01)
