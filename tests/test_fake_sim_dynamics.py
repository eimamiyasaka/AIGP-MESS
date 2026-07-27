"""fake_sim v3 dynamics (VQ2 Phase 1) — the measured-3391 flight model.

Verifies the behaviours the VQ2 stack will be built against
(docs/sim_findings2.md §3-4): the left-handed export (command->gyro agreement
POSITIVE while true motion is negated), yaw gain ~0.886, legacy mask -2.572x,
tilted-spawn drift with NO velocity damping, broken velocity setpoints
(runaway), ground contact with threat-1 collision spam, false-start DSQ, and
gate-local plane advancement with `last_gate_race_time` in nanoseconds.

Pose ground truth comes from the truth side channel (tests/truthlink.py) —
the mirrored telemetry budget itself has no pose streams, like the real 3391.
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
from truthlink import TruthReceiver

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CFG = REPO_ROOT / "config" / "default.toml"
FAKE_SIM = REPO_ROOT / "tools" / "fake_sim.py"

GATE_COUNT = 8
GATE0_X = -20.0   # first gate plane (fake course, tools/fake_sim.py)
HOVER = 0.266     # measured hover thrust (config/default.toml)


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def bridge_and_sim():
    """Spawn fake_sim, yield (bridge, collision event list, truth receiver)."""
    cfg = load_config(DEFAULT_CFG)
    port = _free_port()
    truth_port = _free_port()
    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet",
         "--udp-url", f"udpout:127.0.0.1:{port}",
         "--truth-port", str(truth_port)],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        cwd=str(REPO_ROOT),
    )
    collisions: list[tuple[int, int, float]] = []
    try:
        with TruthReceiver(truth_port) as truth, MAVLinkBridge(
            f"udpin:127.0.0.1:{port}",
            system_id=cfg.link.system_id,
            component_id=cfg.link.component_id,
            on_collision=lambda cid, threat, imp: collisions.append((cid, threat, imp)),
        ) as bridge:
            yield bridge, collisions, truth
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


def _wait_start(bridge: MAVLinkBridge, timeout: float = 12.0) -> None:
    """Hold until the race countdown has elapsed — moving earlier is a DSQ."""
    snap = _wait_until(
        bridge,
        lambda s: 0 <= s.race_status.race_start_boot_time_ms <= s.race_status.sim_boot_time_ms,
        timeout=timeout,
    )
    rs = snap.race_status
    assert rs.race_start_boot_time_ms >= 0, "race never started"
    assert rs.sim_boot_time_ms >= rs.race_start_boot_time_ms, "countdown never elapsed"


def _stream(send, seconds: float, hz: float = 50.0) -> None:
    period = 1.0 / hz
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        send()
        time.sleep(period)


def _stream_gyro_mean(bridge: MAVLinkBridge, send, seconds: float,
                      hz: float = 50.0, settle_frac: float = 0.5):
    """Stream send() while sampling imu_gyro after settle_frac of the window."""
    period = 1.0 / hz
    start = time.monotonic()
    t_sample = start + seconds * settle_frac
    samples: list[tuple[float, float, float]] = []
    while time.monotonic() < start + seconds:
        send()
        if time.monotonic() >= t_sample:
            g = bridge.latest().imu_gyro
            if g is not None:
                samples.append(g)
        time.sleep(period)
    assert samples, "no gyro telemetry while streaming commands"
    n = len(samples)
    return tuple(sum(s[i] for s in samples) / n for i in range(3))


def _enter_countdown(bridge: MAVLinkBridge, timeout: float = 12.0):
    """Reset (with bounded retry) until we observe a fresh, un-elapsed countdown."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        bridge.reset_sim()
        t_end = time.monotonic() + 1.0
        while time.monotonic() < t_end:
            rs = bridge.latest().race_status
            if 0 <= rs.sim_boot_time_ms < rs.race_start_boot_time_ms:
                return
            time.sleep(0.05)
    pytest.fail("never observed a countdown after reset")


def test_rate_tracking_left_handed_export(bridge_and_sim):
    """Measured on 3391: 0.5 rad/s commands read back +0.500 pitch/roll, +0.443
    yaw on the gyro (command->gyro agreement positive), while the TRUE motion is
    the negation (camera-confirmed). The legacy mask reads back -2.572x."""
    bridge, _, truth = bridge_and_sim
    _wait_start(bridge)
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, HOVER + 0.20), 1.0)  # take off

    g = _stream_gyro_mean(bridge, lambda: bridge.send_rates(0.0, 0.5, 0.0, HOVER), 1.5)
    assert g[1] == pytest.approx(0.5, abs=0.08), f"gyro must agree with command: {g}"
    true_rates = truth.wait_state()["rates"]
    assert true_rates[1] == pytest.approx(-0.5, abs=0.08), \
        f"TRUE pitch must be negated vs the command: {true_rates}"

    g = _stream_gyro_mean(bridge, lambda: bridge.send_rates(0.5, 0.0, 0.0, HOVER), 1.5)
    assert g[0] == pytest.approx(0.5, abs=0.08), f"roll gyro not tracked: {g}"
    g = _stream_gyro_mean(bridge, lambda: bridge.send_rates(0.0, 0.0, 0.5, HOVER), 1.5)
    assert g[2] == pytest.approx(0.443, abs=0.08), f"yaw gain ~0.886 not applied: {g}"
    assert truth.wait_state()["rates"][2] == pytest.approx(-0.443, abs=0.08), \
        "TRUE yaw must be negated vs the command"

    g = _stream_gyro_mean(
        bridge, lambda: bridge.send_rates(0.0, 0.0, 0.5, HOVER, rads=False), 1.5)
    assert g[2] == pytest.approx(-2.572 * 0.443, abs=0.25), \
        f"legacy mask must read back -2.572x: {g}"


def test_tilted_spawn_drift_and_no_velocity_damping(bridge_and_sim):
    """Attitude hold keeps the pad's 17.8 deg tilt, so hover-level thrust
    accelerates the drone toward -x (the course) — and with no damping the speed
    keeps building instead of plateauing."""
    bridge, _, truth = bridge_and_sim
    _wait_start(bridge)
    thrust = HOVER + 0.05

    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, thrust), 2.0)
    s1 = truth.wait_state()
    assert s1["pos"][2] < 0.0, f"never lifted off: {s1['pos']}"
    assert s1["vel"][0] < -1.0, f"tilted spawn must drift toward -x: {s1['vel']}"

    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, thrust), 2.0)
    s2 = truth.wait_state()
    assert s2["vel"][0] < s1["vel"][0] - 3.0, \
        f"momentum must keep building (no damping): {s1['vel']} -> {s2['vel']}"


def test_velocity_setpoints_run_away(bridge_and_sim):
    """Measured broken: a 1 m/s velocity setpoint must NOT produce 1 m/s — it
    produces an undamped runaway (never send velocity setpoints in flight code)."""
    bridge, _, truth = bridge_and_sim
    _wait_start(bridge)
    _stream(lambda: bridge.send_velocity_ned(-1.0, 0.0, 0.0), 1.5)
    v = truth.wait_state()["vel"]
    speed = sum(c * c for c in v) ** 0.5
    assert speed > 5.0, f"velocity setpoint was tracked ({v}) — it must run away"
    assert v[2] < -2.0, f"runaway should include a strong vertical component: {v}"


def test_ground_scrape_spams_threat1_collisions(bridge_and_sim):
    """Hitting the floor with horizontal momentum slides the drone along it and
    spams threat-1 environment collisions (impulse ~0.01) at high rate."""
    bridge, collisions, truth = bridge_and_sim
    _wait_start(bridge)
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, HOVER + 0.05), 1.5)
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, 0.0), 2.5)

    scrapes = [c for c in collisions if c[0] == 1002 and c[1] == 1]
    assert len(scrapes) >= 10, f"expected threat-1 scrape spam, got {len(scrapes)}"
    assert scrapes[0][2] == pytest.approx(0.01, abs=0.05)
    s = truth.wait_state()
    assert s["pos"][2] == pytest.approx(0.02, abs=0.05), \
        f"drone should be pinned on the floor: {s['pos']}"


def test_false_start_freezes_gate_index(bridge_and_sim):
    """Moving before race_start_boot_time_ms elapses is a DSQ. Its telemetry
    signature is modelled as active_gate_index frozen for the run (a guess
    pending real measurement)."""
    bridge, _, truth = bridge_and_sim
    _enter_countdown(bridge)
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, 0.5), 1.0)
    _wait_start(bridge)
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, 0.5), 5.0)
    s = truth.wait_state()
    assert s["pos"][0] < GATE0_X - 1.0, f"test did not cross the gate-0 plane: {s['pos']}"
    assert bridge.latest().race_status.active_gate_index == 0, \
        "DSQ'd run must not advance active_gate_index"


def test_motors_collective_lifts_and_differential_reads_negative(bridge_and_sim):
    """Measured: collective above hover lifts from rest; the front pair high
    reads a NEGATIVE pitch gyro (~-3 rad/s for a 0.2 differential) — the wire
    frame, like every other measured control fact."""
    bridge, _, truth = bridge_and_sim
    _wait_start(bridge)
    _stream(lambda: bridge.send_motors(0.35, 0.35, 0.35, 0.35), 1.5)
    s = truth.wait_state()
    assert s["pos"][2] < -0.3, f"collective 0.35 must lift: {s['pos']}"
    assert bridge.latest().motor_rpms == pytest.approx((0.35,) * 4, abs=0.01), \
        "motor echo not exact"

    g = _stream_gyro_mean(bridge, lambda: bridge.send_motors(0.40, 0.40, 0.30, 0.30), 1.0)
    assert g[1] == pytest.approx(-3.18, abs=0.5), \
        f"FL/FR-high differential must READ negative pitch: {g}"
    assert truth.wait_state()["rates"][1] == pytest.approx(3.18, abs=0.5), \
        "TRUE pitch rate is the negation of the gyro reading"


def test_gate0_advances_on_local_plane_crossing_in_ns(bridge_and_sim):
    """Straight tilt-drift down the course must cross gate 0's local plane and
    advance the index by exactly one, stamping last_gate_race_time in
    NANOSECONDS since race start (measured semantics). Gate 1 is ~3.8 m
    laterally off the straight line, outside the crossing bound — the index
    must NOT keep advancing."""
    bridge, _, truth = bridge_and_sim
    _wait_start(bridge)

    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        bridge.send_rates(0.0, 0.0, 0.0, HOVER + 0.03)
        rs = bridge.latest().race_status
        s = truth.wait_state()
        if s["pos"][0] < -50.0:
            break
        time.sleep(0.02)

    rs = bridge.latest().race_status
    assert truth.wait_state()["pos"][0] < -50.0, "drone never flew down the course"
    assert rs.active_gate_index == 1, \
        f"expected exactly gate 0 passed, got index {rs.active_gate_index}"
    assert not rs.is_finished
    # ns since race start: the crossing takes seconds, so the stamp must be in
    # the billions — a millisecond stamp would be ~1e3.
    assert rs.last_gate_race_time > 1_000_000_000, \
        f"last_gate_race_time must be NANOSECONDS: {rs.last_gate_race_time}"
