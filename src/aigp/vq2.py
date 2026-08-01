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
import time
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


def load_course_hints(
    path: Path,
) -> tuple[dict[str, list], dict[str, float], dict[str, float]]:
    """Parse config/course_hints.toml (course memory v1, sim_findings2
    §13.18 — self-measured from OUR OWN bundles by
    tools/build_course_hints.py, owner-approved fair play) into the
    (legs, vias, speeds) dicts the estimator/planner constructors consume. A
    missing file raises — a typo must not silently fly hint-less. ``speed``
    (hand-seeded, §13.23) caps BOTH the leg's pursuit speed and the previous
    gate's crossing speed — measured for the g3→4 leg, where the real gate 4
    was never even DETECTED at 4 m/s (all 7 historical crossings were at
    3 m/s) and slowing is the only lever that restores acquisition."""
    import tomllib

    gates = tomllib.loads(path.read_text(encoding="utf-8")).get("gates", {})
    legs = {k.lstrip("g"): v["leg"] for k, v in gates.items() if "leg" in v}
    vias = {k.lstrip("g"): float(v["via_cross_m"])
            for k, v in gates.items() if "via_cross_m" in v}
    speeds = {k.lstrip("g"): float(v["speed"])
              for k, v in gates.items() if "speed" in v}
    return legs, vias, speeds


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

    estimation = dict(cfg.estimation)
    planning = dict(cfg.planning)
    hints_file = cfg.mission_dict.get("course_hints_file")
    if hints_file:
        legs, vias, speeds = load_course_hints(Path(hints_file))
        estimation["course_hints_legs"] = legs
        planning["course_hints_via"] = vias
        planning["course_hints_legs"] = legs  # per-leg lineup geometry (§13.20)
        planning["course_hints_speed"] = speeds  # per-leg speed caps (§13.23)
        log.info("course hints: %d legs, %d via offsets, %d speed caps from %s",
                 len(legs), len(vias), len(speeds), hints_file)

    vio = VisualInertialEstimator(estimation)
    detector = GateDetector(dict(cfg.perception), attitude=vio.attitude_view())
    planner = GateRelativePlanner(planning)
    controller = CascadeRateController(dict(cfg.control))
    mission = VQ2Mission(dict(cfg.mission_dict), planner=planner,
                         controller=controller, estimator=vio, mode=mode)

    if (reset_first or save_frames is not None) and mission.mode != TRAINING:
        raise ValueError(
            "sim resets and frame capture are Training-only tools and are "
            f"locked out in Competitive mode (mode={mission.mode!r})")

    perception = detector if save_frames is None else \
        _FrameSavingPerception(detector, save_frames)

    def _reset(bridge) -> None:
        # A single reset is measurably unreliable when the previous run's
        # drone is lying against scenery (2026-08-01 evening: attempts
        # 66/69/71/72 each burned a bringup on an eaten reset —
        # race_start_boot_time_ms stayed -1/stale until a second reset).
        # Verify a FRESH countdown appears and re-send until it does.
        log.info("training mode: resetting the sim for a clean race start")
        for attempt in range(4):
            before = bridge.latest().race_status
            before_start = before.race_start_boot_time_ms if before else -1
            bridge.reset_sim()
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                rs = bridge.latest().race_status
                if (rs is not None and rs.race_start_boot_time_ms >= 0
                        and rs.sim_boot_time_ms < 10_000
                        and rs.race_start_boot_time_ms != before_start):
                    log.info("reset confirmed (attempt %d): start_ms=%d",
                             attempt + 1, rs.race_start_boot_time_ms)
                    return
                time.sleep(0.1)
            log.warning("reset attempt %d not confirmed — re-sending", attempt + 1)
        log.warning("reset never confirmed; proceeding (bringup will judge)")

    return run_pipeline(
        config_path,
        perception=perception,
        estimator=vio,
        planner=MissionGatedPlanner(planner, mission),
        controller=controller,
        mission=mission,
        on_start=_reset if reset_first else None,
    )
