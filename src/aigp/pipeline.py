"""End-to-end pipeline that wires the no-op subsystems together.

This is the keystone deliverable: any teammate can subclass one of the
``base.py`` Protocols and swap their implementation in here to immediately
see it running against the fake sim.
"""

from __future__ import annotations

import json
import logging
import time
from pathlib import Path

from aigp.comms.link import Link
from aigp.config import Config, load_config
from aigp.control.base import Controller, NoOpController
from aigp.estimation.base import Estimator, PassthroughEstimator
from aigp.logging_setup import JsonlWriter, configure_logging, make_run_dir
from aigp.mission.base import IdleMission, Mission
from aigp.perception.base import NoOpPerception, Perception
from aigp.planning.base import HoverPlanner, Planner

log = logging.getLogger(__name__)


def run_pipeline(
    config_path: Path,
    *,
    perception: Perception | None = None,
    estimator: Estimator | None = None,
    planner: Planner | None = None,
    controller: Controller | None = None,
    mission: Mission | None = None,
) -> Path:
    """Run the pipeline once. Returns the run directory.

    Subsystems default to the no-op implementations. Pass an instance to
    swap any of them with a real one.
    """
    config_path = Path(config_path)
    cfg: Config = load_config(config_path)

    run_dir = make_run_dir(Path(cfg.logging.runs_dir), config_source=config_path)
    configure_logging(run_dir, cfg.logging.level)
    log.info("run dir: %s", run_dir)

    perception = perception or NoOpPerception()
    estimator = estimator or PassthroughEstimator()
    planner = planner or HoverPlanner(
        cfg.planning.hover_x,
        cfg.planning.hover_y,
        cfg.planning.hover_z,
        cfg.planning.hover_yaw,
    )
    controller = controller or NoOpController()
    mission = mission or IdleMission(cfg.mission.max_seconds)

    period = 1.0 / max(cfg.link.command_rate_hz, 1.0)
    summary: dict = {"loops": 0, "stop_reason": None}

    telem_path = run_dir / "telemetry.jsonl"
    cmd_path = run_dir / "commands.jsonl"

    with JsonlWriter(telem_path) as telem_writer, JsonlWriter(cmd_path) as cmd_writer:
        with Link(cfg.link, telemetry_writer=telem_writer, commands_writer=cmd_writer) as link:
            log.info("pipeline running at %.1f Hz for up to %.1f s",
                     cfg.link.command_rate_hz, cfg.mission.max_seconds)
            next_t = time.monotonic()
            try:
                while True:
                    snap = link.latest()
                    detections = perception.process(snap)
                    state = estimator.update(snap, detections)
                    setpoint = planner.next_setpoint(state)
                    controller.step(state, setpoint, link)
                    summary["loops"] += 1

                    if not mission.tick(state):
                        summary["stop_reason"] = "mission_complete"
                        break

                    next_t += period
                    sleep_for = next_t - time.monotonic()
                    if sleep_for > 0:
                        time.sleep(sleep_for)
                    else:
                        next_t = time.monotonic()
            except KeyboardInterrupt:
                summary["stop_reason"] = "interrupted"
                log.info("interrupted")

            summary["metrics"] = link.metrics()

    summary_path = run_dir / "summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, default=str))
    log.info("wrote %s", summary_path)
    return run_dir
