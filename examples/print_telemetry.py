"""Connect to a running fake_sim, print telemetry snapshots once a second.

Usage:
    # terminal A
    uv run python tools/fake_sim.py
    # terminal B
    uv run python examples/print_telemetry.py
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from aigp.comms.link import Link  # noqa: E402
from aigp.config import load_config  # noqa: E402


def main() -> int:
    cfg = load_config(Path("config/default.toml"))
    with Link(cfg.link) as link:
        for _ in range(10):
            snap = link.latest()
            metrics = link.metrics()
            print(f"snap: {snap}")
            print(f"metrics: {metrics}")
            print("-" * 60)
            time.sleep(1.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
