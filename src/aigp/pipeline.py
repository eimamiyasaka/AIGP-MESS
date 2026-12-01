from __future__ import annotations

import json
import logging
import threading
import time
from collections import deque
from collections.abc import Callable
from pathlib import Path

from aigp.comms.mavlink_bridge import MAVLinkBridge
from aigp.comms.vision_bridge import VisionBridge
from aigp.control import Controller, NoOpController
from aigp.estimation import Estimator, PassthroughEstimator
from aigp.mission import Mission, RaceMission
from aigp.perception import GateDetection, NoOpPerception, Perception
from aigp.planning import HoverPlanner, Planner
from aigp.settings import load_config
from aigp.state.vehicle_state import VehicleState
from aigp.telemetry import JsonlWriter, configure_logging, make_run_dir

log = logging.getLogger(__name__)


class DetectionRelay:
    """Thread-safe hand-off of detections from the vision thread to the loop.

    Two measured subtleties (docs/plan2.md Phase 4 prerequisite):

    * VisionBridge fires ``on_frame`` for BOTH transmissions of every frame
      (the reassembly entry is popped on completion, so the duplicate rebuilds
      and fires again). De-duplication happens HERE, before the detector runs,
      or every frame costs double detector latency and feeds the estimator
      duplicate corrections. A short id history (not just "last id") also
      absorbs out-of-order duplicates and survives a sim-restart id reset.
    * The loop must consume each detection exactly once: ``drain()`` empties
      the buffer (drain, don't peek). The buffer is bounded — if the loop
      stalls, oldest frames drop rather than backing up.
    """

    def __init__(self, perception: Perception, *, max_frames: int = 8) -> None:
        self._perception = perception
        self._lock = threading.Lock()
        self._pending: deque[list[GateDetection]] = deque(maxlen=max_frames)
        self._recent_ids: deque[int] = deque(maxlen=16)

    def process(self, frame_id: int, image, sim_time_ns: int,
                state: VehicleState) -> None:
        """Vision-thread side: run the detector once per unique frame."""
        with self._lock:
            if frame_id in self._recent_ids:
                return
            self._recent_ids.append(frame_id)
        detections = self._perception.process_frame(frame_id, image, sim_time_ns, state)
        if detections:
            with self._lock:
                self._pending.append(list(detections))

    def drain(self) -> list[GateDetection]:
        """Loop side: every buffered detection, each returned exactly once."""
        with self._lock:
            if not self._pending:
                return []
            out = [det for batch in self._pending for det in batch]
            self._pending.clear()
        return out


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
        float(cfg.planning.get("hover_x", 0.0)),
        float(cfg.planning.get("hover_y", 0.0)),
        float(cfg.planning.get("hover_z", -2.0)),
        float(cfg.planning.get("hover_yaw", 0.0)),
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

            relay = DetectionRelay(perception)

            def on_frame(frame_id: int, image, sim_time_ns: int) -> None:
                relay.process(frame_id, image, sim_time_ns, bridge.latest())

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
                        estimate = estimator.update(snap, relay.drain())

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
