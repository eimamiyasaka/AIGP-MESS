"""Smoke test: run the no-op pipeline against fake_sim end-to-end."""

from __future__ import annotations

import json
import socket
import subprocess
import sys
import tomllib
from contextlib import closing
from pathlib import Path

import pytest

from aigp.pipeline import run_pipeline

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CFG = REPO_ROOT / "config" / "default.toml"
FAKE_SIM = REPO_ROOT / "tools" / "fake_sim.py"


def _free_port() -> int:
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _make_test_config(tmp_path: Path, port: int, runs_dir: Path) -> Path:
    raw = tomllib.loads(DEFAULT_CFG.read_text())
    raw["link"]["udp_url"] = f"udpin:127.0.0.1:{port}"
    raw["fake_sim"]["udp_url"] = f"udpout:127.0.0.1:{port}"
    raw["logging"]["runs_dir"] = str(runs_dir)
    raw["mission"]["max_seconds"] = 2.0
    # Re-emit with a tiny TOML writer (stdlib has no dump for write).
    out = tmp_path / "test_config.toml"
    out.write_text(_dump_toml(raw))
    return out


def _dump_toml(d: dict) -> str:
    """Minimal TOML emitter sufficient for our flat sectioned config."""
    lines: list[str] = []
    for section, body in d.items():
        lines.append(f"[{section}]")
        if isinstance(body, dict):
            for k, v in body.items():
                lines.append(f"{k} = {_format_value(v)}")
        lines.append("")
    return "\n".join(lines)


def _format_value(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return repr(v)
    if isinstance(v, str):
        escaped = v.replace("\\", "\\\\").replace('"', '\\"')
        return f'"{escaped}"'
    raise TypeError(f"unsupported toml value: {type(v).__name__}")


@pytest.fixture
def fake_sim_and_config(tmp_path):
    port = _free_port()
    runs_dir = tmp_path / "runs"
    cfg_path = _make_test_config(tmp_path, port, runs_dir)
    proc = subprocess.Popen(
        [sys.executable, str(FAKE_SIM), "--quiet",
         "--config", str(cfg_path)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        cwd=str(REPO_ROOT),
    )
    try:
        yield cfg_path, runs_dir
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=1.0)


def test_pipeline_runs_and_writes_artifacts(fake_sim_and_config):
    cfg_path, runs_dir = fake_sim_and_config
    run_dir = run_pipeline(cfg_path)

    assert run_dir.exists()
    assert (run_dir / "run.log").is_file()
    assert (run_dir / "telemetry.jsonl").is_file()
    assert (run_dir / "commands.jsonl").is_file()
    assert (run_dir / "summary.json").is_file()
    assert (run_dir / "config.toml").is_file()

    summary = json.loads((run_dir / "summary.json").read_text())
    assert summary["loops"] > 0
    assert summary["stop_reason"] == "mission_complete"

    # Telemetry file should contain at least one decoded record.
    telem_lines = (run_dir / "telemetry.jsonl").read_text().splitlines()
    assert len(telem_lines) > 0
    first = json.loads(telem_lines[0])
    assert "type" in first and "msg" in first

    # Commands file should contain at least one record (NoOpController fires
    # every loop iteration).
    cmd_lines = (run_dir / "commands.jsonl").read_text().splitlines()
    assert len(cmd_lines) > 0
