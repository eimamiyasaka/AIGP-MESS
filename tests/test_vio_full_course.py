"""VisualInertialEstimator full-course hard gate (VQ2 Phase 4, plan2).

Flies the complete 8-gate fake_sim v3 course with the projective camera. The
sanctioned split (docs/vq2_handoff.md): the TRUTH CHANNEL flies the drone
(scripted guidance through the validated CascadeRateController, standing in
for the Phase 5 planner) while the estimator under test sees only what real
flight code would see — MAVLink snapshots and camera frames through the real
GateDetector and the real DetectionRelay plumbing — and is scored blind.

The gate: position error within the inner half-aperture (0.75 m) at EVERY
gate plane, with no divergence through a deliberate 1.5 s mid-leg vision
blackout. Error is measured gate-relative — local-frame absolute datum is
unobservable by construction (plan2 §1), and the error that decides whether
the aim point sits inside the aperture is

    || R_z(-yaw_est)(gate_est - p_est) - R_z(-yaw_true)(gate_true - p_true) ||

i.e. where the estimator believes the gate is relative to the drone, against
where it actually is, in each frame's own heading datum.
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
from aigp.comms.vision_bridge import VisionBridge
from aigp.control import CascadeRateController
from aigp.estimation import StateEstimate, VisualInertialEstimator
from aigp.perception import GateDetector
from aigp.pipeline import DetectionRelay
from aigp.planning import Setpoint
from aigp.state.vehicle_state import quat_to_rpy
from truthlink import TruthReceiver

REPO_ROOT = Path(__file__).resolve().parent.parent
FAKE_SIM = REPO_ROOT / "tools" / "fake_sim.py"

# Live-3391 conventions (config/default.toml) — fake_sim v3 mirrors them.
LIVE_CONTROL = {"rate_signs": [-1.0, -1.0, -1.0], "hover_thrust": 0.266}
LIVE_ESTIMATION = {"gyro_signs": [-1.0, -1.0, -1.0]}

GATE_TOL_M = 0.75            # inner half-aperture: the plan2 Phase 4 hard gate
LOOP_HZ = 90.0
COURSE_TIMEOUT_S = 150.0
BLACKOUT_AFTER_GATE = 1      # start the deliberate blackout on this crossing
BLACKOUT_S = 1.5


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _rotz(psi: float, v) -> tuple[float, float, float]:
    c, s = math.cos(psi), math.sin(psi)
    return (c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2])


def _truth_estimate(truth: TruthReceiver) -> StateEstimate:
    s = truth.state()
    if s is None:
        return StateEstimate(position=(0.0, 0.0, 0.0), velocity=(0.0, 0.0, 0.0),
                             attitude_rpy=(0.0, 0.0, 0.0), stale=True)
    q = tuple(s["quat"])
    return StateEstimate(position=tuple(s["pos"]), velocity=tuple(s["vel"]),
                         attitude_rpy=quat_to_rpy(q), attitude_quat=q,
                         angular_velocity=tuple(s["rates"]))


def _gate_relative_error(est: StateEstimate, truth_state: dict,
                         gates: list[dict]) -> float | None:
    """The scoring metric (module docstring). None when no anchor is held."""
    if est.gate_position is None or est.gate_index is None:
        return None
    if not 0 <= est.gate_index < len(gates):
        return None
    g_true = gates[est.gate_index]["centre"]
    rel_est = _rotz(-est.attitude_rpy[2],
                    tuple(g - p for g, p in zip(est.gate_position, est.position,
                                                strict=True)))
    psi_true = quat_to_rpy(tuple(truth_state["quat"]))[2]
    rel_true = _rotz(-psi_true,
                     tuple(g - p for g, p in zip(g_true, truth_state["pos"],
                                                 strict=True)))
    return math.dist(rel_est, rel_true)


@pytest.fixture
def camera_sim():
    """fake_sim --camera on free ports; yields (bridge, truth, cam_port)."""
    mav_port = _free_port()
    cam_port = _free_port()
    truth_port = _free_port()
    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet", "--camera",
         "--udp-url", f"udpout:127.0.0.1:{mav_port}",
         "--camera-port", str(cam_port),
         "--truth-port", str(truth_port)],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=str(REPO_ROOT),
    )
    try:
        with TruthReceiver(truth_port) as truth, MAVLinkBridge(
            f"udpin:127.0.0.1:{mav_port}", system_id=1, component_id=191,
        ) as bridge:
            yield bridge, truth, cam_port
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=1.0)


def test_full_course_gate_relative_error_within_aperture(camera_sim):
    bridge, truth, cam_port = camera_sim

    vio = VisualInertialEstimator(dict(LIVE_ESTIMATION))
    detector = GateDetector({}, attitude=vio.attitude_view())
    relay = DetectionRelay(detector)
    blackout_until = [0.0]

    def on_frame(frame_id, image, sim_time_ns):
        if time.monotonic() < blackout_until[0]:
            return
        relay.process(frame_id, image, sim_time_ns, bridge.latest())

    period = 1.0 / LOOP_HZ
    with VisionBridge(on_frame, host="127.0.0.1", port=cam_port):
        gates = truth.wait_gates(timeout=15.0)["gates"]
        n_gates = len(gates)

        # Countdown hold: no commands (false start is a DSQ), but the
        # estimator runs and may anchor gate 0 from the pad.
        deadline = time.monotonic() + 15.0
        est = None
        while time.monotonic() < deadline:
            snap = bridge.latest()
            est = vio.update(snap, relay.drain())
            rs = snap.race_status
            if 0 <= rs.race_start_boot_time_ms <= rs.sim_boot_time_ms:
                break
            time.sleep(period)
        rs = bridge.latest().race_status
        assert rs.race_start_boot_time_ms >= 0, "race never started"

        ctl = CascadeRateController(dict(LIVE_CONTROL))
        crossings: list[tuple[int, float | None, float | None]] = []
        prev_signed: float | None = None
        score_gate = 0                      # next gate plane to score
        guide_gate = -1                     # -1 = takeoff phase
        sigma_peak = 0.0
        last_metric: float | None = None
        last_fix_age: float | None = None
        deadline = time.monotonic() + COURSE_TIMEOUT_S

        while time.monotonic() < deadline and score_gate < n_gates:
            snap = bridge.latest()
            est = vio.update(snap, relay.drain())
            sigma_peak = max(sigma_peak, est.position_sigma_m)
            t_est = _truth_estimate(truth)
            s = truth.state()

            # ---- scoring ----------------------------------------------------
            # The metric is tracked continuously while the anchor serves the
            # gate being scored and the LAST value is taken at the plane: the
            # sim advances active_gate_index at the crossing and the 4 Hz race
            # status can trigger the estimator's (correct) handover before the
            # 60 Hz truth sampling sees the flip — scoring the post-handover
            # anchor would measure the wrong gate.
            if s is not None and est.gate_index == score_gate:
                metric = _gate_relative_error(est, s, gates)
                if metric is not None:
                    last_metric = metric
                    last_fix_age = est.fix_age_s
            if s is not None:
                c = gates[score_gate]["centre"]
                n = gates[score_gate]["normal"]
                signed = sum((p - ci) * ni for p, ci, ni
                             in zip(s["pos"], c, n, strict=True))
                if prev_signed is not None and prev_signed < 0.0 <= signed:
                    crossings.append((score_gate, last_metric, last_fix_age))
                    last_metric = None
                    if score_gate == BLACKOUT_AFTER_GATE:
                        blackout_until[0] = time.monotonic() + BLACKOUT_S
                    score_gate += 1
                    prev_signed = None
                else:
                    prev_signed = signed

            # ---- truth-guided flight (stands in for the Phase 5 planner):
            # approach point 4 m before each plane, through point 5 m past —
            # centred, near-perpendicular crossings at constant speed.
            if guide_gate < 0:
                sp = Setpoint(position=(0.0, 0.0, -2.0), yaw=-math.pi)
                if (math.dist(t_est.position, sp.position) < 0.4
                        and math.sqrt(sum(v * v for v in t_est.velocity)) < 0.4):
                    guide_gate = 0
            else:
                gi = min(guide_gate, n_gates - 1)
                c = gates[gi]["centre"]
                n = gates[gi]["normal"]
                signed = sum((p - ci) * ni for p, ci, ni
                             in zip(t_est.position, c, n, strict=True))
                if signed > 0.5 and guide_gate < n_gates:
                    guide_gate += 1
                    gi = min(guide_gate, n_gates - 1)
                    c = gates[gi]["centre"]
                    n = gates[gi]["normal"]
                    signed = sum((p - ci) * ni for p, ci, ni
                                 in zip(t_est.position, c, n, strict=True))
                if signed < -4.5:
                    target = tuple(ci - 4.0 * ni
                                   for ci, ni in zip(c, n, strict=True))
                else:
                    target = tuple(ci + 5.0 * ni
                                   for ci, ni in zip(c, n, strict=True))
                dx = c[0] - t_est.position[0]
                dy = c[1] - t_est.position[1]
                yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 2.5 \
                    else math.atan2(n[1], n[0])
                sp = Setpoint(position=target, yaw=yaw)
            if not t_est.stale:
                ctl.step(t_est, sp, bridge)

            time.sleep(period)

    # ---- the hard gate ---------------------------------------------------------
    assert len(crossings) == n_gates, (
        f"course incomplete: {len(crossings)}/{n_gates} gate planes crossed "
        f"(guide_gate={guide_gate}); crossings so far: {crossings}"
    )
    report = ", ".join(
        f"g{k}: {'None' if e is None else f'{e:.2f}m'}"
        f" (fix {fa if fa is None else round(fa, 2)}s)"
        for k, e, fa in crossings
    )
    print(f"\ncourse report (sigma peak {sigma_peak:.2f} m): {report}")
    for k, err, _fix_age in crossings:
        assert err is not None, f"no anchor held at gate {k} plane — {report}"
        assert err < GATE_TOL_M, (
            f"gate {k}: gate-relative error {err:.2f} m exceeds the "
            f"{GATE_TOL_M} m inner half-aperture — {report}"
        )
    # No divergence: drift uncertainty stayed bounded through the blackout.
    assert sigma_peak < 8.0, f"sigma diverged: peak {sigma_peak:.1f} m"
