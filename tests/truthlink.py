"""Receiver for fake_sim's ground-truth UDP side channel (tests/dev ONLY).

fake_sim v3 mirrors the 3391 telemetry budget — no pose streams — so offline
tests score estimators, controllers, and detectors against this side channel
instead. Flight code must NEVER read it: the real sim has no such channel and
depending on it would be both broken and against the fair-play rules.

Packets are single JSON objects keyed by "t":
  {"t": "state", "boot_ms", "pos", "vel", "quat", "rates", "armed"}   ~60 Hz
  {"t": "frame", "frame_id", "sim_time_ns", "pos", "vel", "quat"}     per frame
  {"t": "gates", "outer_m", "inner_m", "gates": [{id, centre, normal}]}  ~1 Hz
"""

from __future__ import annotations

import json
import socket
import threading
import time
from collections import OrderedDict


class TruthReceiver:
    """Background listener keeping the latest truth of each kind."""

    def __init__(self, port: int, host: str = "127.0.0.1",
                 frame_history: int = 256) -> None:
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((host, port))
        self._sock.settimeout(0.2)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._state: dict | None = None
        self._gates: dict | None = None
        self._frames: OrderedDict[int, dict] = OrderedDict()
        self._frame_history = frame_history
        self._thread = threading.Thread(target=self._loop, name="truth-rx", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                data, _ = self._sock.recvfrom(65535)
            except (TimeoutError, OSError):
                continue
            try:
                obj = json.loads(data.decode())
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            kind = obj.get("t")
            with self._lock:
                if kind == "state":
                    self._state = obj
                elif kind == "gates":
                    self._gates = obj
                elif kind == "frame":
                    self._frames[obj["frame_id"]] = obj
                    while len(self._frames) > self._frame_history:
                        self._frames.popitem(last=False)

    # ---- accessors ---------------------------------------------------------

    def state(self) -> dict | None:
        with self._lock:
            return self._state

    def gates(self) -> dict | None:
        with self._lock:
            return self._gates

    def frame(self, frame_id: int) -> dict | None:
        with self._lock:
            return self._frames.get(frame_id)

    def wait_state(self, timeout: float = 10.0) -> dict:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            s = self.state()
            if s is not None:
                return s
            time.sleep(0.02)
        raise TimeoutError("no truth state received")

    def wait_gates(self, timeout: float = 10.0) -> dict:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            g = self.gates()
            if g is not None:
                return g
            time.sleep(0.02)
        raise TimeoutError("no truth gate map received")

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
        self._sock.close()

    def __enter__(self) -> TruthReceiver:
        return self

    def __exit__(self, *exc) -> None:
        self.close()
