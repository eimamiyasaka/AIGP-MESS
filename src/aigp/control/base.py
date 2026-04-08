"""Controller interface and a no-op default that just forwards setpoints."""

from __future__ import annotations

from typing import Protocol

from aigp.comms.link import Link
from aigp.estimation.base import StateEstimate
from aigp.planning.base import Setpoint


class Controller(Protocol):
    def step(self, state: StateEstimate, setpoint: Setpoint, link: Link) -> None: ...


class NoOpController:
    """Forwards the planner's setpoint to ``send_position_target_local_ned``.

    No actual control law — useful only as a wiring smoke test.
    """

    def step(self, state: StateEstimate, setpoint: Setpoint, link: Link) -> None:
        x, y, z = setpoint.position
        link.send_position_target_local_ned(x, y, z, yaw=setpoint.yaw)
