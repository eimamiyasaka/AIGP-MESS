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

import logging
from pathlib import Path

from aigp.control import CascadeRateController
from aigp.estimation import PoseTelemetryEstimator
from aigp.mission import VQ1Mission
from aigp.pipeline import run_pipeline
from aigp.planning import WaypointPlanner
from aigp.settings import load_config

log = logging.getLogger(__name__)

__all__ = ["run_vq1"]


def run_vq1(config_path: Path, *, reset_first: bool = False) -> Path:
    """Fly the VQ1 course once. Returns the run directory (with summary.json).

    ``reset_first`` sends ``MAVLINK_CMD_SIM_RESET`` once the link is up, before
    the mission's first tick. This is what makes the run genuinely
    one-command: the sim transmits track data (the gate map) only at race start
    and after a reset, so a client that merely connects mid-session never sees
    the map and would sit in bring-up until it times out. The reset is cheap
    (~2 s), respawns on the pad still armed, restarts the countdown (the
    mission then holds through it), and does not rewind ``active_gate_index``
    (both planner and mission count passes relative to the index they first
    observe). Off by default so the offline tests keep exercising the plain
    connect path.
    """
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
    def _reset(bridge) -> None:
        log.info("resetting the sim for a clean race start (track data is only "
                 "transmitted at race start / after a reset)")
        bridge.reset_sim()

    return run_pipeline(
        config_path,
        estimator=PoseTelemetryEstimator(**cfg.estimation),
        planner=planner,
        controller=controller,
        mission=mission,
        on_start=_reset if reset_first else None,
    )
