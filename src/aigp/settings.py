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
    """Offline simulator stub config.

    Mirrors ``AIGP_3379``: emits only the telemetry the real sim still publishes
    (IMU, race status, poseless track header, motor outputs) and integrates
    commanded motion. The disabled streams (attitude / local position / odometry)
    and the old canned-circle knobs are intentionally gone. All fields default so
    older/newer config files both load.
    """

    udp_url: str
    system_id: int = 1
    component_id: int = 1
    heartbeat_hz: float = 2.0
    imu_hz: float = 200.0
    race_status_hz: float = 5.0
    track_hz: float = 0.5
    physics_hz: float = 120.0
    # Commanded-motion model.
    start_altitude_m: float = -2.0        # NED D the drone spawns/holds at
    velocity_tau_s: float = 0.3           # first-order velocity lag
    position_gain: float = 1.0            # position error -> velocity (1/s)
    max_speed_mps: float = 5.0            # saturates commanded velocity
    capture_radius_m: float = 1.5         # lateral tolerance for a gate pass
    race_start_delay_s: float = 1.0       # race goes active this long after arming
    # Synthetic camera (opt-in; the real sim's camera is the perception target,
    # so this is only a smoke-test substrate, off by default).
    camera_enabled: bool = False
    camera_host: str = "127.0.0.1"
    camera_port: int = 5600
    camera_hz: float = 30.0
    camera_width: int = 640
    camera_height: int = 480


@dataclass(frozen=True)
class LoggingConfig:
    level: str
    runs_dir: str


@dataclass(frozen=True)
class MissionConfig:
    max_seconds: float


@dataclass(frozen=True)
class PlanningConfig:
    hover_x: float
    hover_y: float
    hover_z: float
    hover_yaw: float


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
