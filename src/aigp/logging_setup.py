"""Per-run logging and JSONL artifact writers.

The convention: every pipeline run gets its own directory under ``runs/``,
named after a UTC timestamp. Inside it we drop:

  - ``run.log``        plain-text log of everything that happened
  - ``telemetry.jsonl`` one decoded MAVLink message per line
  - ``commands.jsonl``  one outbound command per line
  - ``config.toml``     snapshot of the config the run was launched with
  - ``summary.json``    written by the pipeline on shutdown

Stdlib only.
"""

from __future__ import annotations

import json
import logging
import shutil
import threading
from datetime import UTC, datetime
from pathlib import Path
from typing import Any


def make_run_dir(runs_root: Path, config_source: Path | None = None) -> Path:
    """Create ``runs/<utc-timestamp>/`` and snapshot the config into it.

    Returns the new directory.
    """
    runs_root = Path(runs_root)
    runs_root.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ")
    run_dir = runs_root / stamp
    # If two runs land on the same second, append a counter.
    counter = 1
    while run_dir.exists():
        run_dir = runs_root / f"{stamp}_{counter}"
        counter += 1
    run_dir.mkdir(parents=True)

    if config_source is not None and Path(config_source).is_file():
        shutil.copy2(config_source, run_dir / "config.toml")

    return run_dir


def configure_logging(run_dir: Path, level: str = "INFO") -> None:
    """Wire stdlib logging to both stderr and ``run_dir/run.log``."""
    log_path = Path(run_dir) / "run.log"
    formatter = logging.Formatter(
        fmt="%(asctime)s %(levelname)-7s %(name)-24s %(message)s",
        datefmt="%Y-%m-%dT%H:%M:%S",
    )
    file_handler = logging.FileHandler(log_path, encoding="utf-8")
    file_handler.setFormatter(formatter)
    stream_handler = logging.StreamHandler()
    stream_handler.setFormatter(formatter)

    root = logging.getLogger()
    # Reset any prior handlers so repeated calls in the same process don't pile up.
    for h in list(root.handlers):
        root.removeHandler(h)
    root.setLevel(level.upper())
    root.addHandler(file_handler)
    root.addHandler(stream_handler)


class JsonlWriter:
    """Append-only JSONL writer with thread-safe ``write``.

    Use as a context manager so the file handle is closed on exit.
    """

    def __init__(self, path: Path) -> None:
        self._path = Path(path)
        self._lock = threading.Lock()
        self._fh: Any = None

    def __enter__(self) -> JsonlWriter:
        self._fh = self._path.open("a", encoding="utf-8")
        return self

    def __exit__(self, *exc: object) -> None:
        if self._fh is not None:
            self._fh.flush()
            self._fh.close()
            self._fh = None

    def write(self, record: dict[str, Any]) -> None:
        if self._fh is None:
            return
        line = json.dumps(record, separators=(",", ":"), default=_json_default)
        with self._lock:
            self._fh.write(line)
            self._fh.write("\n")


def _json_default(obj: Any) -> Any:
    if isinstance(obj, (bytes, bytearray)):
        return obj.hex()
    raise TypeError(f"not JSON serializable: {type(obj).__name__}")
