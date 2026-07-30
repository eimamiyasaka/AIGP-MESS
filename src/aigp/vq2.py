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
from aigp.perception import GateDetector, RibbonPerception, RibbonTracker
from aigp.pipeline import run_pipeline
from aigp.planning import GateRelativePlanner
from aigp.settings import load_config

log = logging.getLogger(__name__)

__all__ = ["run_vq2"]


class _FrameSavingPerception:
    """Debug wrapper: save every unique frame (the relay de-duplicates before
    us) in the probe corpus format ``frame_<id>_<sim_time_ns>.jpg`` — the
    same layout ``tools/eval_perception.py`` consumes — then delegate. Only
    called from the single vision thread, so no locking. Training-run
    diagnosis only; the disk cost is ~1 MB/s."""

    def __init__(self, inner, out_dir: Path) -> None:
        import cv2
        self._cv2 = cv2
        self._inner = inner
        self._dir = Path(out_dir)
        self._dir.mkdir(parents=True, exist_ok=True)

    def process_frame(self, frame_id, image, sim_time_ns, state):
        self._cv2.imwrite(
            str(self._dir / f"frame_{frame_id:08d}_{sim_time_ns}.jpg"), image)
        return self._inner.process_frame(frame_id, image, sim_time_ns, state)


def run_vq2(config_path: Path, *, mode: str | None = None,
            reset_first: bool = False,
            save_frames: Path | None = None) -> Path:
    """Fly the VQ2 course once. Returns the run directory (with summary.json).

    ``mode`` overrides the config's ``[mission] mode``; ``reset_first`` sends
    ``MAVLINK_CMD_SIM_RESET`` once the link is up (Training only — raises in
    Competitive) to restart the countdown on our own connection.
    ``save_frames`` (Training only, same rationale) writes every unique
    camera frame to that directory in the probe corpus format for post-run
    perception diagnosis.
    """
    config_path = Path(config_path)
    cfg = load_config(config_path)

    # Ribbon-primary transit wiring (sim_findings2 §13): one tracker, its
    # heading view shared by the planner (transit guidance / search seeding)
    # and the estimator (anchor-selection hint). The tracker runs on the
    # vision thread ahead of the detector via RibbonPerception.
    ribbon = RibbonTracker(dict(cfg.perception))
    # NOTE: the vio's anchor-selection hint (heading=) stays UNWIRED — with it
    # on, the hard-course gate-0 crossing measurably degraded (sim_findings2
    # §13.5), and the attempt-4 go/no-go replay passes without it (the height
    # veto is the decoy discriminator). Re-evaluate before wiring.
    vio = VisualInertialEstimator(dict(cfg.estimation))
    ribbon.bind_attitude(vio.corrected_attitude_view())
    detector = GateDetector(dict(cfg.perception), attitude=vio.attitude_view())
    planner = GateRelativePlanner(dict(cfg.planning),
                                  ribbon=ribbon.heading_view())
    controller = CascadeRateController(dict(cfg.control))
    mission = VQ2Mission(dict(cfg.mission_dict), planner=planner,
                         controller=controller, estimator=vio, mode=mode)

    if (reset_first or save_frames is not None) and mission.mode != TRAINING:
        raise ValueError(
            "sim resets and frame capture are Training-only tools and are "
            f"locked out in Competitive mode (mode={mission.mode!r})")

    perception = RibbonPerception(ribbon, detector)
    if save_frames is not None:
        perception = _FrameSavingPerception(perception, save_frames)

    def _reset(bridge) -> None:
        log.info("training mode: resetting the sim for a clean race start")
        bridge.reset_sim()

    return run_pipeline(
        config_path,
        perception=perception,
        estimator=vio,
        planner=MissionGatedPlanner(planner, mission),
        controller=controller,
        mission=mission,
        on_start=_reset if reset_first else None,
    )
