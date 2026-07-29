from __future__ import annotations

from pathlib import Path

import pytest

from aigp.settings import Config, load_config

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CFG = REPO_ROOT / "config" / "default.toml"


def test_loads_default_config():
    cfg = load_config(DEFAULT_CFG)
    assert isinstance(cfg, Config)
    assert cfg.link.udp_url.startswith("udpin:")
    assert 50.0 <= cfg.link.command_rate_hz <= 120.0
    assert cfg.link.heartbeat_hz >= 2.0
    assert cfg.vision.port == 5600
    assert cfg.fake_sim.udp_url.startswith("udpout:")
    assert cfg.mission.max_seconds > 0
    assert cfg.planning["hover_z"] < 0  # NED altitude is negative-down


def test_missing_file_raises():
    with pytest.raises(FileNotFoundError):
        load_config(Path("does/not/exist.toml"))


def test_missing_section_raises(tmp_path: Path):
    bad = tmp_path / "bad.toml"
    bad.write_text('[link]\nudp_url = "udpin:127.0.0.1:14550"\n')
    with pytest.raises(ValueError, match="missing sections"):
        load_config(bad)
