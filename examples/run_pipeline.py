"""Run the no-op pipeline against the fake sim.

Usage:
    # terminal A
    uv run python tools/fake_sim.py
    # terminal B
    uv run python examples/run_pipeline.py
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from aigp.pipeline import run_pipeline  # noqa: E402


def main() -> int:
    run_dir = run_pipeline(Path("config/default.toml"))
    print(f"run complete: {run_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
