from __future__ import annotations

from typing import Protocol

import numpy as np

from aigp.perception.gate_detector import (
    R_CAMERA_FROM_BODY,
    GateDetection,
    GateDetector,
    body_vec_to_camera,
    camera_vec_to_body,
    pixel_ray,
    up_direction_in_image,
)
from aigp.perception.ribbon import RibbonEstimate, RibbonPerception, RibbonTracker
from aigp.state.vehicle_state import VehicleState

__all__ = [
    "R_CAMERA_FROM_BODY",
    "GateDetection",
    "GateDetector",
    "NoOpPerception",
    "Perception",
    "RibbonEstimate",
    "RibbonPerception",
    "RibbonTracker",
    "body_vec_to_camera",
    "camera_vec_to_body",
    "pixel_ray",
    "up_direction_in_image",
]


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
