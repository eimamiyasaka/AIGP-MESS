from __future__ import annotations

from pathlib import Path

from aigp.pipeline import run_pipeline


def main() -> int:
    run_dir = run_pipeline(Path("config/default.toml"))
    print(f"run complete: {run_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
