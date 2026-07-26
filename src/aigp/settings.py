from __future__ import annotations

import tomllib
from dataclasses import dataclass, field
from pathlib import Path


@dataclass(frozen=True)
class LinkConfig:
    udp_url: str
    system_id: int
    component_id: int
    command_rate_hz: float
    heartbeat_hz: float = 2.0


@dataclass(frozen=True)
class VisionConfig:
    host: str
    port: int


@dataclass(frozen=True)
class FakeSimConfig:
    """Offline simulator config.

    Mirrors the *measured* ``AIGP_VQ1_3390`` (docs/sim_findings.md): full pose
    telemetry at the observed rates, rigid-body rate/thrust dynamics with no
    velocity damping, the real 6-gate map at race start / reset, and the race
    protocol (countdown, false-start DSQ, gate-plane advancement). All fields
    default so older/newer config files both load.
    """

    udp_url: str
    system_id: int = 1
    component_id: int = 1
    # Emit rates, Hz (measured on 3390 — sim_findings.md §1).
    heartbeat_hz: float = 10.0
    timesync_hz: float = 9.0
    attitude_hz: float = 115.0
    local_position_hz: float = 94.0
    odometry_hz: float = 73.0
    imu_hz: float = 95.0
    actuator_status_hz: float = 94.0
    race_status_hz: float = 4.0
    collision_hz: float = 90.0            # threat-1 spam rate while ground-scraping
    physics_hz: float = 120.0
    # Dynamics constants.
    hover_thrust: float = 0.25            # real value only known to be < 0.30
    rate_tau_s: float = 0.05              # body-rate first-order tracking lag
    yaw_rate_gain: float = 0.886          # measured 0.443 readback for 0.5 commanded
    legacy_rate_scale: float = -2.572     # type_mask 128 (bit 16 clear) scaling
    gravity: float = 9.81
    # Race protocol.
    race_prep_delay_s: float = 1.5        # boot -> session start (auto-arm + track data)
    countdown_s: float = 3.3              # session start/reset -> race_start_boot_time_ms
    # Synthetic camera (opt-in; the real sim's camera is the perception target,
    # so this is only a smoke-test substrate, off by default).
    camera_enabled: bool = False
    camera_host: str = "127.0.0.1"
    camera_port: int = 5600
    camera_hz: float = 30.0
    camera_width: int = 640
    camera_height: int = 360


@dataclass(frozen=True)
class LoggingConfig:
    level: str
    runs_dir: str


@dataclass(frozen=True)
class MissionConfig:
    """Mission knobs. ``max_seconds`` caps the generic no-op pipeline (the smoke
    tests depend on it staying small); the vq_* / lifecycle fields drive the
    Phase 5 :class:`aigp.mission.VQ1Mission` and all default so older config
    files load. The VQ run cap deliberately has its OWN field — the spec's
    8-minute budget counts from race start, not from process launch."""

    max_seconds: float
    # VQ1 run lifecycle (Phase 5).
    vq_time_cap_s: float = 470.0      # spec cap is 480 s from race start; keep margin
    start_margin_ms: int = 200        # extra hold after race_start_boot_time_ms (DSQ!)
    bringup_timeout_s: float = 60.0   # telemetry + race status + track data deadline
    takeoff_height_m: float = 2.0     # climb this far above the pad before racing
    takeoff_settle_s: float = 0.5     # hover-settle dwell before handing to the planner
    takeoff_timeout_s: float = 15.0   # proceed to the race anyway after this long
    finish_hold_s: float = 2.0        # hover after is_finished before stopping
    link_loss_s: float = 2.0          # sustained estimator staleness -> "link_loss"
    tumble_gyro_rad_s: float = 6.0    # persistent |gyro| above this -> recover to hover
    tumble_window_s: float = 0.3      # how long "persistent" is


@dataclass(frozen=True)
class PlanningConfig:
    """Planner knobs. hover_* feed the no-op HoverPlanner; the rest are the
    WaypointPlanner route geometry and per-leg speeds (all default so older
    config files load)."""

    hover_x: float
    hover_y: float
    hover_z: float
    hover_yaw: float
    # Route geometry [m].
    approach_dist_m: float = 4.0     # approach point this far before the gate plane
    exit_dist_m: float = 3.0         # exit point this far past it
    gate_aim_up_m: float = 0.5       # aim this far ABOVE gate centres (inner half-
    #                                  height is 0.75 m; gate 0's centre sits at
    #                                  ground level, so pure centres would scrape)
    capture_radius_m: float = 1.0    # waypoint arrival radius
    # Per-leg speed caps [m/s].
    cruise_speed: float = 3.0
    gate_speed: float = 1.5          # through the gate plane
    retry_speed: float = 0.8         # re-running a missed leg
    # Miss handling / map validation.
    max_retries: int = 2             # re-runs per gate before mission abort
    expected_gates: int = 6


@dataclass(frozen=True)
class Config:
    link: LinkConfig
    vision: VisionConfig
    fake_sim: FakeSimConfig
    logging: LoggingConfig
    mission: MissionConfig
    planning: PlanningConfig
    perception: dict = field(default_factory=dict)
    estimation: dict = field(default_factory=dict)
    control: dict = field(default_factory=dict)


_REQUIRED = ("link", "vision", "fake_sim", "logging", "mission", "planning")


def load_config(path: Path) -> Config:
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"config file not found: {path}")
    with path.open("rb") as f:
        raw = tomllib.load(f)
    missing = [s for s in _REQUIRED if s not in raw]
    if missing:
        raise ValueError(f"config {path} is missing sections: {missing}")
    try:
        return Config(
            link=LinkConfig(**raw["link"]),
            vision=VisionConfig(**raw["vision"]),
            fake_sim=FakeSimConfig(**raw["fake_sim"]),
            logging=LoggingConfig(**raw["logging"]),
            mission=MissionConfig(**raw["mission"]),
            planning=PlanningConfig(**raw["planning"]),
            perception=dict(raw.get("perception", {})),
            estimation=dict(raw.get("estimation", {})),
            control=dict(raw.get("control", {})),
        )
    except TypeError as e:
        raise ValueError(f"config {path} has bad fields: {e}") from e
