"""TOML-based configuration loader.

One section per subsystem. No env-var overlay, no CLI overlay, no merging.
If you need per-machine overrides, point ``load_config`` at a different file.
"""

from __future__ import annotations

import tomllib
from dataclasses import dataclass, field
from pathlib import Path


@dataclass(frozen=True)
class LinkConfig:
    udp_url: str
    heartbeat_hz: float
    command_rate_hz: float
    system_id: int
    component_id: int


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
    fake_sim: FakeSimConfig
    logging: LoggingConfig
    mission: MissionConfig
    planning: PlanningConfig
    # Sections we don't yet need fields for, kept as raw dicts for forward
    # compatibility while teammates flesh them out.
    perception: dict = field(default_factory=dict)
    estimation: dict = field(default_factory=dict)
    control: dict = field(default_factory=dict)


_REQUIRED_SECTIONS = (
    "link",
    "fake_sim",
    "logging",
    "mission",
    "planning",
    "perception",
    "estimation",
    "control",
)


def load_config(path: Path) -> Config:
    """Load and validate a TOML config file.

    Raises ``FileNotFoundError`` if the path doesn't exist and ``ValueError``
    if a required section or field is missing.
    """
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"config file not found: {path}")

    with path.open("rb") as f:
        raw = tomllib.load(f)

    missing = [s for s in _REQUIRED_SECTIONS if s not in raw]
    if missing:
        raise ValueError(f"config {path} is missing sections: {missing}")

    try:
        return Config(
            link=LinkConfig(**raw["link"]),
            fake_sim=FakeSimConfig(**raw["fake_sim"]),
            logging=LoggingConfig(**raw["logging"]),
            mission=MissionConfig(**raw["mission"]),
            planning=PlanningConfig(**raw["planning"]),
            perception=dict(raw["perception"]),
            estimation=dict(raw["estimation"]),
            control=dict(raw["control"]),
        )
    except TypeError as e:
        raise ValueError(f"config {path} has bad fields: {e}") from e
