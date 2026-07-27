from __future__ import annotations

import json
import logging
import time
from collections.abc import Callable
from pathlib import Path

from aigp.comms.mavlink_bridge import MAVLinkBridge
from aigp.comms.vision_bridge import VisionBridge
from aigp.control import Controller, NoOpController
from aigp.estimation import Estimator, PassthroughEstimator
from aigp.mission import Mission, RaceMission
from aigp.perception import NoOpPerception, Perception
from aigp.planning import HoverPlanner, Planner
from aigp.settings import load_config
from aigp.telemetry import JsonlWriter, configure_logging, make_run_dir

log = logging.getLogger(__name__)


def run_pipeline(
    config_path: Path,
    *,
    perception: Perception | None = None,
    estimator: Estimator | None = None,
    planner: Planner | None = None,
    controller: Controller | None = None,
    mission: Mission | None = None,
    on_start: Callable[[MAVLinkBridge], None] | None = None,
) -> Path:
    """Run the pipeline once. Returns the run directory.

    Each subsystem defaults to its no-op implementation. Pass an instance to
    replace any of them.

    A mission may additionally provide any of these OPTIONAL hooks (all
    duck-typed — absent on the no-op default; VQ1's mission used all of them
    and the Phase 6 ``VQ2Mission`` is expected to as well):

    - ``suppress_arm``: truthy → never send an arm command (the VQ auto-arms).
    - ``on_collision(id, threat_level, impulse)``: wired into the bridge.
    - ``override_setpoint(estimate, planner_setpoint)``: returns the setpoint
      the controller actually flies, or None to command NOTHING this loop
      (start discipline: any motion before race start is a DSQ).
    - ``stop_reason``: replaces the generic "mission_complete" in summary.json.
    - ``summary_fields()``: dict merged into summary.json.

    ``on_start(bridge)`` runs once, after the link is up and before the first
    loop — the hook for anything that must happen on THIS connection (the VQ
    run resets the sim here, because track data is only transmitted at race
    start / after a reset, so a client that resets before connecting misses
    the map).
    """
    config_path = Path(config_path)
    cfg = load_config(config_path)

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
    mission = mission or RaceMission(cfg.mission.max_seconds)

    period = 1.0 / max(cfg.link.command_rate_hz, 1.0)
    loops = 0
    stop_reason: str | None = None
    metrics: dict = {}

    telem_path = run_dir / "telemetry.jsonl"
    cmd_path = run_dir / "commands.jsonl"

    override_setpoint = getattr(mission, "override_setpoint", None)

    with JsonlWriter(telem_path) as telem_writer, JsonlWriter(cmd_path) as cmd_writer:
        with MAVLinkBridge(
            cfg.link.udp_url,
            system_id=cfg.link.system_id,
            component_id=cfg.link.component_id,
            heartbeat_hz=cfg.link.heartbeat_hz,
            telemetry_writer=telem_writer,
            commands_writer=cmd_writer,
            on_collision=getattr(mission, "on_collision", None),
        ) as bridge:

            def on_frame(frame_id: int, image, sim_time_ns: int) -> None:
                snap = bridge.latest()
                perception.process_frame(frame_id, image, sim_time_ns, snap)

            with VisionBridge(
                on_frame=on_frame,
                host=cfg.vision.host,
                port=cfg.vision.port,
            ):
                log.info("pipeline running at %.1f Hz for up to %.1f s",
                         cfg.link.command_rate_hz, cfg.mission.max_seconds)
                if not getattr(mission, "suppress_arm", False):
                    bridge.arm()
                if on_start is not None:
                    on_start(bridge)
                next_t = time.monotonic()

                try:
                    while True:
                        snap = bridge.latest()
                        estimate = estimator.update(snap, [])

                        if not mission.tick(estimate, snap):
                            stop_reason = (getattr(mission, "stop_reason", None)
                                           or "mission_complete")
                            break

                        setpoint = planner.next_setpoint(estimate, snap)
                        if override_setpoint is not None:
                            setpoint = override_setpoint(estimate, setpoint)
                        if setpoint is not None:
                            controller.step(estimate, setpoint, bridge)
                        loops += 1

                        next_t += period
                        sleep_for = next_t - time.monotonic()
                        if sleep_for > 0:
                            time.sleep(sleep_for)
                        else:
                            next_t = time.monotonic()

                except KeyboardInterrupt:
                    stop_reason = "interrupted"
                    log.info("interrupted")

            metrics = bridge.metrics()

    summary = {"loops": loops, "stop_reason": stop_reason, "metrics": metrics}
    summary_fields = getattr(mission, "summary_fields", None)
    if summary_fields is not None:
        summary.update(summary_fields())
    summary_path = run_dir / "summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, default=str))
    log.info("wrote %s", summary_path)
    return run_dir
