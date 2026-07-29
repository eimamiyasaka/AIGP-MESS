"""One-command VQ2 run wiring (plan2 Phase 6) — THE VQ2 flight entry point.

Assembles the full vision-only flight stack around
:func:`aigp.pipeline.run_pipeline`: ``VisualInertialEstimator`` (Phases 2+4)
fed by ``GateDetector`` (Phase 3) through the pipeline's ``DetectionRelay``,
``GateRelativePlanner`` (Phase 5) velocity guidance through the
``CascadeRateController``, all sequenced by ``VQ2Mission`` (Phase 6). Zero
keyboard input after launch. CLI wrapper: ``tools/run_vq2.py``.

Mode discipline (plan2 Phase 6 / fair play): ``training`` may reset the sim on
its own connection (``reset_first``, via the pipeline's ``on_start`` hook —
the hook exists for exactly this); ``competitive`` LOCKS the reset out —
requesting one raises rather than silently ignoring, because a Competitive
attempt with a self-reset is what a race director would scrutinise.
"""

from __future__ import annotations

import logging
from pathlib import Path

from aigp.control import CascadeRateController
from aigp.estimation import VisualInertialEstimator
from aigp.mission import MissionGatedPlanner, VQ2Mission
from aigp.mission.vq2 import TRAINING
from aigp.perception import GateDetector
from aigp.pipeline import run_pipeline
from aigp.planning import GateRelativePlanner
from aigp.settings import load_config

log = logging.getLogger(__name__)

__all__ = ["run_vq2"]


def run_vq2(config_path: Path, *, mode: str | None = None,
            reset_first: bool = False) -> Path:
    """Fly the VQ2 course once. Returns the run directory (with summary.json).

    ``mode`` overrides the config's ``[mission] mode``; ``reset_first`` sends
    ``MAVLINK_CMD_SIM_RESET`` once the link is up (Training only — raises in
    Competitive) to restart the countdown on our own connection.
    """
    config_path = Path(config_path)
    cfg = load_config(config_path)

    vio = VisualInertialEstimator(dict(cfg.estimation))
    detector = GateDetector(dict(cfg.perception), attitude=vio.attitude_view())
    planner = GateRelativePlanner(dict(cfg.planning))
    controller = CascadeRateController(dict(cfg.control))
    mission = VQ2Mission(dict(cfg.mission_dict), planner=planner,
                         controller=controller, mode=mode)

    if reset_first and mission.mode != TRAINING:
        raise ValueError(
            "sim reset is a Training-only tool and is locked out in "
            f"Competitive mode (mode={mission.mode!r})")

    def _reset(bridge) -> None:
        log.info("training mode: resetting the sim for a clean race start")
        bridge.reset_sim()

    return run_pipeline(
        config_path,
        perception=detector,
        estimator=vio,
        planner=MissionGatedPlanner(planner, mission),
        controller=controller,
        mission=mission,
        on_start=_reset if reset_first else None,
    )
