"""fake_sim v2 dynamics (VQ1 Phase 1) — the measured-3390 flight model.

Verifies the behaviours the rest of the stack will be built against
(docs/sim_findings.md §3): near-exact body-rate tracking (yaw ~0.89 gain, legacy
mask -2.57x), tilted-spawn drift under attitude hold with NO velocity damping,
broken velocity setpoints (runaway), ground contact with threat-1 collision spam,
false-start DSQ, and gate-plane advancement to a finish.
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

GATE_COUNT = 6
GATE0_X = -23.30  # first gate plane (sim_findings §1)
HOVER = 0.25      # fake_sim hover_thrust in config/default.toml


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def bridge_and_sim():
    """Spawn fake_sim, yield (bridge, collision event list)."""
    cfg = load_config(DEFAULT_CFG)
    port = _free_port()
    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet", "--udp-url", f"udpout:127.0.0.1:{port}"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        cwd=str(REPO_ROOT),
    )
    collisions: list[tuple[int, int, float]] = []
    try:
        with MAVLinkBridge(
            f"udpin:127.0.0.1:{port}",
            system_id=cfg.link.system_id,
            component_id=cfg.link.component_id,
            on_collision=lambda cid, threat, imp: collisions.append((cid, threat, imp)),
        ) as bridge:
            yield bridge, collisions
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


def test_rate_tracking_yaw_gain_and_legacy_mask(bridge_and_sim):
    """Measured: 0.5 rad/s commands read back 0.500 pitch/roll, 0.443 yaw; the
    legacy type_mask (bit 16 clear) is inverted and ~2.57x."""
    bridge, _ = bridge_and_sim
    _wait_start(bridge)
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, HOVER + 0.20), 1.0)  # take off

    g = _stream_gyro_mean(bridge, lambda: bridge.send_rates(0.0, 0.5, 0.0, HOVER), 1.5)
    assert g[1] == pytest.approx(0.5, abs=0.08), f"pitch rate not tracked: {g}"
    g = _stream_gyro_mean(bridge, lambda: bridge.send_rates(0.5, 0.0, 0.0, HOVER), 1.5)
    assert g[0] == pytest.approx(0.5, abs=0.08), f"roll rate not tracked: {g}"
    g = _stream_gyro_mean(bridge, lambda: bridge.send_rates(0.0, 0.0, 0.5, HOVER), 1.5)
    assert g[2] == pytest.approx(0.443, abs=0.08), f"yaw gain ~0.89 not applied: {g}"

    g = _stream_gyro_mean(
        bridge, lambda: bridge.send_rates(0.0, 0.0, 0.5, HOVER, rads=False), 1.5)
    assert g[2] == pytest.approx(-2.572 * 0.443, abs=0.25), \
        f"legacy mask must be inverted ~2.57x: {g}"


def test_tilted_spawn_drift_and_no_velocity_damping(bridge_and_sim):
    """Attitude hold keeps the pad's 17.8 deg tilt, so hover-level thrust
    accelerates the drone toward -x (the course) — and with no damping the speed
    keeps building instead of plateauing."""
    bridge, _ = bridge_and_sim
    _wait_start(bridge)
    thrust = HOVER + 0.05  # above weight on the tilted pad -> lifts and drifts

    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, thrust), 2.0)
    snap1 = bridge.latest()
    assert snap1.position_ned[2] < 0.0, f"never lifted off: {snap1.position_ned}"
    assert snap1.velocity_ned[0] < -1.0, \
        f"tilted spawn must drift toward -x: {snap1.velocity_ned}"

    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, thrust), 2.0)
    snap2 = bridge.latest()
    # Undamped prediction: dv = a*t with a ~ 3.5 m/s^2; require at least half of it.
    assert snap2.velocity_ned[0] < snap1.velocity_ned[0] - 3.0, \
        f"momentum must keep building (no damping): {snap1.velocity_ned} -> {snap2.velocity_ned}"


def test_velocity_setpoints_run_away(bridge_and_sim):
    """Measured broken: a 1 m/s velocity setpoint must NOT produce 1 m/s — it
    produces an undamped runaway (never send velocity setpoints in flight code)."""
    bridge, _ = bridge_and_sim
    _wait_start(bridge)
    _stream(lambda: bridge.send_velocity_ned(-1.0, 0.0, 0.0), 1.5)
    v = bridge.latest().velocity_ned
    speed = sum(c * c for c in v) ** 0.5
    assert speed > 5.0, f"velocity setpoint was tracked ({v}) — it must run away"
    assert v[2] < -2.0, f"runaway should include a strong vertical component: {v}"


def test_ground_scrape_spams_threat1_collisions(bridge_and_sim):
    """Hitting the ground with horizontal momentum slides the drone along it and
    spams threat-1 environment collisions (impulse ~0.01) at high rate."""
    bridge, collisions = bridge_and_sim
    _wait_start(bridge)
    # Lift off with the spawn tilt (builds -x speed), then cut thrust and fall.
    # 1.5 s of drift keeps the landing slide within the pad plateau (terrain
    # descends past gate 0's x now that it follows the measured gate map).
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, HOVER + 0.05), 1.5)
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, 0.0), 2.5)

    scrapes = [c for c in collisions if c[0] == 1002 and c[1] == 1]
    assert len(scrapes) >= 10, f"expected threat-1 scrape spam, got {len(scrapes)}"
    assert scrapes[0][2] == pytest.approx(0.01, abs=0.05)
    snap = bridge.latest()
    assert snap.position_ned[2] == pytest.approx(0.02, abs=0.05), \
        f"drone should be pinned on the ground plane: {snap.position_ned}"


def test_false_start_freezes_gate_index(bridge_and_sim):
    """Moving before race_start_boot_time_ms elapses is a DSQ. Its telemetry
    signature is modelled as active_gate_index frozen for the run (a guess pending
    real measurement — sim_findings §1 TODO)."""
    bridge, _ = bridge_and_sim
    _enter_countdown(bridge)
    # Command motion DURING the countdown -> false start.
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, 0.5), 1.0)
    _wait_start(bridge)
    # Fly well past gate 0's plane; the index must stay frozen.
    _stream(lambda: bridge.send_rates(0.0, 0.0, 0.0, 0.5), 5.0)
    snap = bridge.latest()
    assert snap.position_ned[0] < GATE0_X - 1.0, \
        f"test did not cross the gate-0 plane: {snap.position_ned}"
    assert snap.race_status.active_gate_index == 0, \
        "DSQ'd run must not advance active_gate_index"


def test_motors_collective_lifts_and_differential_pitches_negative(bridge_and_sim):
    """Measured: collective 0.35 lifts from rest; FL/FR=0.40 / BL/BR=0.30 gives
    pitch rate ~ -3.18 rad/s (the actuator-order quirk — 'front' pair high pitches
    nose-down)."""
    bridge, _ = bridge_and_sim
    _wait_start(bridge)
    _stream(lambda: bridge.send_motors(0.35, 0.35, 0.35, 0.35), 1.5)
    snap = bridge.latest()
    assert snap.position_ned[2] < -0.3, f"collective 0.35 must lift: {snap.position_ned}"
    assert snap.motor_rpms == pytest.approx((0.35,) * 4, abs=0.01), "motor echo not exact"

    g = _stream_gyro_mean(bridge, lambda: bridge.send_motors(0.40, 0.40, 0.30, 0.30), 1.0)
    assert g[1] == pytest.approx(-3.18, abs=0.5), \
        f"FL/FR-high differential must give NEGATIVE pitch rate: {g}"


def test_gates_advance_in_order_to_finish(bridge_and_sim):
    """Plane-crossing advancement (working assumption, sim_findings §4): holding
    the spawn tilt at slightly-above-hover thrust accelerates straight down the
    course; all 6 gate planes must advance in order, then the race finishes."""
    bridge, _ = bridge_and_sim
    _wait_start(bridge)

    observed: list[int] = []
    deadline = time.monotonic() + 18.0
    while time.monotonic() < deadline:
        bridge.send_rates(0.0, 0.0, 0.0, HOVER + 0.03)
        rs = bridge.latest().race_status
        if not observed or rs.active_gate_index != observed[-1]:
            observed.append(rs.active_gate_index)
        if rs.is_finished:
            break
        time.sleep(0.02)

    rs = bridge.latest().race_status
    assert rs.active_gate_index == GATE_COUNT, \
        f"expected all {GATE_COUNT} gates passed, observed sequence {observed}"
    assert observed == sorted(observed), f"gate index went backwards: {observed}"
    assert rs.is_finished, "race must finish after the last gate"
    assert rs.race_finish_time_ns > 0
    assert rs.last_gate_race_time >= 0, "last_gate_race_time must update on a pass"
