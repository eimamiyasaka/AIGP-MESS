from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import numpy as np

from aigp.state.vehicle_state import VehicleState


@dataclass(frozen=True)
class GateDetection:
    """Gate detection result in the camera frame.

    pose_camera_frame: (x, y, z, roll, pitch, yaw) relative to camera.
    confidence: 0–1 detection confidence.
    """
    pose_camera_frame: tuple[float, float, float, float, float, float]
    confidence: float


class Perception(Protocol):
    def process_frame(
        self,
        frame_id: int,
        image: np.ndarray,
        sim_time_ns: int,
        state: VehicleState,
    ) -> list[GateDetection]: ...


class NoOpPerception:
    def process_frame(
        self,
        frame_id: int,
        image: np.ndarray,
        sim_time_ns: int,
        state: VehicleState,
    ) -> list[GateDetection]:
        return []
