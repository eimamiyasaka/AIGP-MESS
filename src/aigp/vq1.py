"""One-command VQ1 run wiring (plan v3, Phase 5) — THE VQ1 deliverable.

Assembles the full flight stack around :func:`aigp.pipeline.run_pipeline`:
``PoseTelemetryEstimator`` (Phase 2) + ``CascadeRateController`` (Phase 3) +
``WaypointPlanner`` (Phase 4) + ``VQ1Mission`` (Phase 5). Camera stays out of
the loop for VQ1 (perception no-op default).

A successful run ends with ``summary.json`` reporting
``stop_reason == "race_finished"``, ``gates_passed == 6`` and
``finished == true`` — zero keyboard input after launch. CLI wrapper:
``tools/run_vq1.py``.
"""

from __future__ import annotations

from pathlib import Path

from aigp.control import CascadeRateController
from aigp.estimation import PoseTelemetryEstimator
from aigp.mission import VQ1Mission
from aigp.pipeline import run_pipeline
from aigp.planning import WaypointPlanner
from aigp.settings import load_config

__all__ = ["run_vq1"]


def run_vq1(config_path: Path) -> Path:
    """Fly the VQ1 course once. Returns the run directory (with summary.json)."""
    config_path = Path(config_path)
    cfg = load_config(config_path)
    planner = WaypointPlanner(cfg.planning)
    controller = CascadeRateController(cfg.control)
    mission = VQ1Mission(
        cfg.mission,
        planner=planner,
        controller=controller,
        gates_total=cfg.planning.expected_gates,
    )
    return run_pipeline(
        config_path,
        estimator=PoseTelemetryEstimator(**cfg.estimation),
        planner=planner,
        controller=controller,
        mission=mission,
    )
