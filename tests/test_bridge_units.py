"""Unit tests for MAVLinkBridge details added for the Phase 0 probe.

These deliberately poke bridge internals (`_handle`, `_mav`) so the collision
callback and the rad/s extension-bit mask are covered without a network.
"""

from __future__ import annotations

from aigp.comms.mavlink_bridge import MAVLinkBridge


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
