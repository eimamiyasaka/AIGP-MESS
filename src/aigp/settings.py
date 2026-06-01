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
    udp_url: str
    heartbeat_hz: float
    attitude_hz: float
    imu_hz: float
    odometry_hz: float
    circle_radius_m: float
    circle_speed_mps: float
    circle_altitude_m: float
    system_id: int
    component_id: int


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
