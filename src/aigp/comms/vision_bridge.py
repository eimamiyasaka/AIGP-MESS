from __future__ import annotations

import logging
import socket
import struct
import threading
from collections.abc import Callable

import cv2
import numpy as np

log = logging.getLogger(__name__)

_HEADER_FMT = "<IHHIIQ"
_HEADER_SZ = struct.calcsize(_HEADER_FMT)
_MAX_UDP = 65536


class VisionBridge:
    """Receives FPV camera frames from the simulator over raw UDP port 5600.

    The simulator streams chunked JPEG packets. This class reassembles them
    and calls ``on_frame(frame_id, image, sim_time_ns)`` for each completed
    frame. ``image`` is an HxWx3 BGR numpy array.

    Use as a context manager.
    """

    def __init__(
        self,
        on_frame: Callable[[int, np.ndarray, int], None],
        host: str = "0.0.0.0",
        port: int = 5600,
    ) -> None:
        self._on_frame = on_frame
        self._host = host
        self._port = port
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def __enter__(self) -> VisionBridge:
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._loop, name="aigp-vision", daemon=True
        )
        self._thread.start()
        return self

    def __exit__(self, *exc: object) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def _loop(self) -> None:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind((self._host, self._port))
        except OSError as e:
            log.warning("vision bridge failed to bind %s:%d: %s", self._host, self._port, e)
            return

        sock.settimeout(0.5)
        log.info("vision bridge listening on %s:%d", self._host, self._port)
        frames: dict[int, dict] = {}

        while not self._stop.is_set():
            try:
                packet, _ = sock.recvfrom(_MAX_UDP)
            except TimeoutError:
                continue
            except OSError as e:
                log.warning("vision socket error: %s", e)
                break

            if len(packet) < _HEADER_SZ:
                continue

            frame_id, chunk_id, total_chunks, _jpeg_sz, _payload_sz, sim_time_ns = \
                struct.unpack(_HEADER_FMT, packet[:_HEADER_SZ])
            payload = packet[_HEADER_SZ:]

            if frame_id not in frames:
                frames[frame_id] = {"chunks": {}, "total": total_chunks, "time": sim_time_ns}
            frames[frame_id]["chunks"][chunk_id] = payload

            entry = frames[frame_id]
            if len(entry["chunks"]) == total_chunks:
                frames.pop(frame_id)
                # A completed frame supersedes any older ones still missing
                # chunks; evict them so the dict cannot grow without bound.
                stale = [fid for fid in frames if fid < frame_id]
                for fid in stale:
                    del frames[fid]
                if stale:
                    log.debug("evicted %d stale incomplete frame(s)", len(stale))
                jpeg = bytearray()
                complete = True
                for i in range(total_chunks):
                    chunk = entry["chunks"].get(i)
                    if chunk is None:
                        log.debug("dropped incomplete frame %d (missing chunk %d)", frame_id, i)
                        complete = False
                        break
                    jpeg.extend(chunk)

                if complete:
                    arr = np.frombuffer(jpeg, dtype=np.uint8)
                    image = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if image is not None:
                        try:
                            self._on_frame(frame_id, image, entry["time"])
                        except Exception:
                            log.exception("on_frame raised for frame %d", frame_id)
                    else:
                        log.debug("failed to decode JPEG for frame %d", frame_id)

        sock.close()
