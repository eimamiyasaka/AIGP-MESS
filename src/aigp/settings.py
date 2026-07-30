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

    Mirrors the *measured* ``AIGP_3391`` (docs/sim_findings2.md): only the
    surviving telemetry budget (no pose streams, no track data), left-handed
    rate/gyro export conventions, measured hover thrust, rigid-body dynamics
    with no velocity damping, the race protocol (countdown, false-start DSQ,
    gate-plane advancement), a projective synthetic camera, and a ground-truth
    side channel for offline tests. All fields default so older/newer config
    files both load.
    """

    udp_url: str
    system_id: int = 1
    component_id: int = 1
    # Emit rates, Hz (measured on 3391 — sim_findings2.md §1).
    heartbeat_hz: float = 10.0
    timesync_hz: float = 9.0
    imu_hz: float = 85.0
    actuator_status_hz: float = 94.0
    race_status_hz: float = 4.0
    collision_hz: float = 90.0            # threat-1 spam rate while ground-scraping
    physics_hz: float = 120.0
    # Dynamics constants (measured).
    hover_thrust: float = 0.266           # settled-hold value; 3391 bracket 0.257-0.272
    rate_tau_s: float = 0.05              # body-rate first-order tracking lag
    yaw_rate_gain: float = 0.886          # measured 0.443 readback for 0.5 commanded
    legacy_rate_scale: float = -2.572     # type_mask 128 (bit 16 clear) scaling
    gravity: float = 9.81
    # Race protocol.
    race_prep_delay_s: float = 1.5        # boot -> session start (auto-arm)
    countdown_s: float = 3.3              # session start/reset -> race_start_boot_time_ms
    # Synthetic camera (opt-in; projective render of the course, every frame twice).
    camera_enabled: bool = False
    camera_host: str = "127.0.0.1"
    camera_port: int = 5600
    camera_hz: float = 30.0
    camera_width: int = 640
    camera_height: int = 360
    # Ground-truth side channel (tests/dev only — flight code must never read it).
    truth_port: int = 5601
    truth_hz: float = 60.0
    # Course layout: "default" (8 gates) or "hard" (the live gate-3->4 stall
    # geometry — blind ~110 deg turn + 30 m leg, ribbon-only acquisition).
    course: str = "default"


@dataclass(frozen=True)
class LoggingConfig:
    level: str
    runs_dir: str


@dataclass(frozen=True)
class MissionConfig:
    """Mission knobs. ``max_seconds`` caps the generic no-op pipeline (the smoke
    tests depend on it staying small). The Phase 6 :class:`VQ2Mission` carries
    its own race cap and lifecycle knobs — those live in the same ``[mission]``
    TOML section but flow through :attr:`Config.mission_dict` as a plain dict
    (house style: code defaults for every key), so this dataclass stays
    pipeline-only."""

    max_seconds: float


@dataclass(frozen=True)
class Config:
    link: LinkConfig
    vision: VisionConfig
    fake_sim: FakeSimConfig
    logging: LoggingConfig
    mission: MissionConfig
    # The FULL raw [mission] section (including max_seconds) as a plain dict —
    # VQ2Mission's constructor input, same pass-through pattern as the
    # subsystem sections below.
    mission_dict: dict = field(default_factory=dict)
    # planning is a pass-through dict like the other subsystem sections:
    # hover_* feed the no-op HoverPlanner (pipeline defaults); everything else
    # belongs to GateRelativePlanner, which has code defaults for every key.
    planning: dict = field(default_factory=dict)
    perception: dict = field(default_factory=dict)
    estimation: dict = field(default_factory=dict)
    control: dict = field(default_factory=dict)


_REQUIRED = ("link", "vision", "fake_sim", "logging", "mission")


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
            mission=MissionConfig(
                max_seconds=float(raw["mission"].get("max_seconds", 10.0)),
            ),
            mission_dict=dict(raw["mission"]),
            planning=dict(raw.get("planning", {})),
            perception=dict(raw.get("perception", {})),
            estimation=dict(raw.get("estimation", {})),
            control=dict(raw.get("control", {})),
        )
    except TypeError as e:
        raise ValueError(f"config {path} has bad fields: {e}") from e
