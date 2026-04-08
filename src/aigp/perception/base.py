"""Perception interface and a no-op default.

Replace ``NoOpPerception`` in the pipeline with your real implementation.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from aigp.comms.telemetry import TelemetrySnapshot


@dataclass(frozen=True)
class GateDetection:
    """Single gate detection in the camera frame.

    Fields are intentionally minimal — extend when there's a real perception
    implementation that needs more.
    """

    # Relative pose: (x, y, z, roll, pitch, yaw) in the camera frame.
    pose_camera_frame: tuple[float, float, float, float, float, float]
    confidence: float


class Perception(Protocol):
    def process(self, telemetry: TelemetrySnapshot) -> list[GateDetection]: ...


class NoOpPerception:
    """Returns no detections. Used as the pipeline default until a real
    implementation lands."""

    def process(self, telemetry: TelemetrySnapshot) -> list[GateDetection]:
        return []
