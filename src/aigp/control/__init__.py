from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

from aigp.estimation import StateEstimate
from aigp.planning import Setpoint

if TYPE_CHECKING:
    from aigp.comms.mavlink_bridge import MAVLinkBridge


class Controller(Protocol):
    def step(
        self,
        estimate: StateEstimate,
        setpoint: Setpoint,
        bridge: MAVLinkBridge,
    ) -> None: ...


class NoOpController:
    """Forwards position setpoints directly to the bridge. No control law."""

    def step(
        self,
        estimate: StateEstimate,
        setpoint: Setpoint,
        bridge: MAVLinkBridge,
    ) -> None:
        x, y, z = setpoint.position
        bridge.send_position_ned(x, y, z, yaw=setpoint.yaw)
