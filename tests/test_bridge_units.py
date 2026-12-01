"""Unit tests for MAVLinkBridge details added for the Phase 0 probe.

These deliberately poke bridge internals (`_handle`, `_mav`) so the collision
callback and the rad/s extension-bit mask are covered without a network.
"""

from __future__ import annotations

import math

import pytest

from aigp.comms.mavlink_bridge import MAVLinkBridge
from aigp.state.vehicle_state import quat_to_rpy


class _FakeCollisionMsg:
    id = 1001
    threat_level = 2
    horizontal_minimum_delta = 3.5

    def get_type(self) -> str:
        return "COLLISION"


class _CapturingMav:
    """Stands in for the pymavlink connection; records set_attitude_target_send calls."""

    target_system = 1
    target_component = 1

    def __init__(self) -> None:
        self.calls: list[tuple] = []
        self.mav = self  # bridge sends via self._mav.mav.<method>

    def set_attitude_target_send(self, *args) -> None:
        self.calls.append(args)


def test_collision_callback_receives_parsed_fields():
    events: list[tuple[int, int, float]] = []
    bridge = MAVLinkBridge(
        "udpin:127.0.0.1:14550",
        on_collision=lambda cid, threat, impulse: events.append((cid, threat, impulse)),
    )
    bridge._handle(_FakeCollisionMsg())
    assert events == [(1001, 2, 3.5)]


def test_collision_callback_exception_does_not_propagate():
    def boom(cid, threat, impulse):
        raise RuntimeError("sink failed")

    bridge = MAVLinkBridge("udpin:127.0.0.1:14550", on_collision=boom)
    bridge._handle(_FakeCollisionMsg())  # must not raise into the rx path


def test_send_rates_type_mask_rads_flag():
    bridge = MAVLinkBridge("udpin:127.0.0.1:14550")
    bridge._mav = _CapturingMav()
    bridge.send_rates(0.0, 0.0, 0.5, 0.5)
    bridge.send_rates(0.0, 0.0, 0.5, 0.5, rads=False)
    masks = [call[3] for call in bridge._mav.calls]
    assert masks == [144, 128]


# ---- quat -> euler (state store helper) ------------------------------------
# Moved from the deleted VQ1 test_estimator.py: quat_to_rpy still backs the
# VehicleState attitude path and must stay correct near yaw = +/-pi, the regime
# where the 3390 sim's own euler stream flickered.

# Measured pad-rest odometry quaternion (docs/sim_findings.md, Session 2b).
SESSION_2B_QUAT = (0.001, -0.155, 0.000, -0.988)


def _euler_to_quat(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


@pytest.mark.parametrize(
    "rpy",
    [
        (0.0, 0.0, 0.0),
        (0.1, -0.2, 0.3),
        (-0.4, 0.25, -1.2),
        (0.0, -0.311, math.pi - 1e-4),
        (0.0, -0.311, -math.pi + 1e-4),
        (0.0, 0.311, -3.1406),
        (0.2, -0.1, 3.1406),
    ],
)
def test_quat_to_rpy_roundtrip(rpy):
    out = quat_to_rpy(_euler_to_quat(*rpy))
    assert out[0] == pytest.approx(rpy[0], abs=1e-5)
    assert out[1] == pytest.approx(rpy[1], abs=1e-5)
    dyaw = math.atan2(math.sin(out[2] - rpy[2]), math.cos(out[2] - rpy[2]))
    assert dyaw == pytest.approx(0.0, abs=1e-5)


def test_quat_to_rpy_session_2b_pad_pose():
    roll, pitch, yaw = quat_to_rpy(SESSION_2B_QUAT)
    assert roll == pytest.approx(0.0, abs=0.01)
    assert pitch == pytest.approx(-0.311, abs=0.005)
    assert abs(yaw) == pytest.approx(math.pi, abs=0.01)
