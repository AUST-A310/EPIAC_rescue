"""Archive selected raw RGB exposures outside the control loop, matched by both camera clocks."""

from __future__ import annotations

import struct
import time
import zlib
from hashlib import sha256
from pathlib import Path
from queue import Empty, Full, Queue
from threading import Event, Thread


class RawFrameRing:
    """Fixed shared RGB frames. Neither capture nor UART waits for another process' lock."""

    def __init__(self, ctx, width, height, slots=6):
        if not all(type(n) is int and n > 0 for n in (width, height, slots)):
            raise ValueError("frame dimensions and ring size must be positive integers")
        size = width * height * 3
        slots = min(slots, (32 * 1024 * 1024) // size)
        if not slots:
            raise ValueError("one raw camera exposure exceeds the 32 MiB ring")
        self.width, self.height, self.size, self.slots = width, height, size, slots
        self.pixels = ctx.RawArray("B", size * slots)
        self.ids = ctx.RawArray("q", [-1] * slots)
        self.stamps = ctx.RawArray("q", slots)
        self.locks = [ctx.Lock() for _ in range(slots)]

    def publish(self, captured):
        index = captured.frame_id % self.slots
        lock = self.locks[index]
        if not lock.acquire(False):
            return
        try:
            # The camera driver may reuse its native buffer on the very next acquisition.
            rgb = captured.rgb()
            if rgb.shape != (self.height, self.width, 3) or rgb.dtype.name != "uint8":
                return
            view = memoryview(rgb).cast("B")
            off = index * self.size
            memoryview(self.pixels).cast("B")[off : off + self.size] = view
            self.ids[index], self.stamps[index] = (
                captured.frame_id,
                captured.captured_ms,
            )
        finally:
            lock.release()

    def read(self, frame_id, stamp):
        index = frame_id % self.slots
        # The archive thread may wait briefly for the producer. UART never calls this function.
        lock = self.locks[index]
        if not lock.acquire(timeout=0.020):
            return None
        try:
            if self.ids[index] != frame_id or self.stamps[index] != stamp:
                return None
            off = index * self.size
            return bytes(memoryview(self.pixels).cast("B")[off : off + self.size])
        finally:
            lock.release()


def _png(width, height, rgb):
    def chunk(kind, data):
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data))
        )

    step = width * 3
    if len(rgb) != step * height:
        raise ValueError("non-packed raw frame")
    scan = b"".join(b"\x00" + rgb[k : k + step] for k in range(0, len(rgb), step))
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(scan, 1))
        + chunk(b"IEND", b"")
    )


def image_name(frame_id, stamp):
    return f"{frame_id:08d}-{stamp}.png"


def evidence_dir(log_path):
    path = Path(log_path)
    return path.with_name(path.name + ".frames")


class FrameEvidence:
    """Journal callback. Enqueue only phase transitions and the two endpoints of a visit."""

    def __init__(self, log_path, write, ring, *, capacity=12):
        if type(capacity) is not int or capacity < 1:
            raise ValueError("archive queue capacity must be positive")
        self.directory = evidence_dir(log_path)
        self.write, self.ring = write, ring
        self.pending = Queue(maxsize=capacity)
        self.done = Event()
        self.phase = None
        self.thread = None

    def __enter__(self):
        if self.ring is not None:
            self.directory.mkdir(exist_ok=False)
            self.thread = Thread(
                target=self._archive, name="raw-keyframes", daemon=True
            )
            self.thread.start()
        return self

    def _receipt(self, status, frame, stamp, reason, **details):
        self.write(
            {
                "event": "frame_evidence",
                "now_ms": time.monotonic_ns() // 1000000,
                "frame_id": frame,
                "captured_ms": stamp,
                "role": reason,
                "status": status,
                **details,
            }
        )

    def _request(self, frame, stamp, reason):
        if type(frame) is not int or frame < 0 or type(stamp) is not int or stamp < 0:
            return
        try:
            self.pending.put_nowait((frame, stamp, reason))
        except Full:
            self._receipt("queue_full", frame, stamp, reason)

    def record(self, row):
        self.write(row)
        if self.ring is None:
            return
        event = row.get("event")
        if event in ("decision", "start_lane_decision"):
            phase = "start_lane" if event == "start_lane_decision" else row.get("phase")
            if phase != self.phase and phase:
                self.phase = phase
                s = row["scene"]
                self._request(s["frame_id"], s["captured_ms"], "phase_" + phase)
        elif event == "rehearsal_visit":
            v = row["visit"]
            for endpoint in ("item", "gate"):
                self._request(
                    v.get(endpoint + "_frame_id"), v.get(endpoint + "_ms"), endpoint
                )

    def _archive(self):
        while not self.done.is_set() or not self.pending.empty():
            try:
                frame, stamp, reason = self.pending.get(timeout=0.05)
            except Empty:
                continue
            dest = self.directory / image_name(frame, stamp)
            try:
                if dest.exists():
                    payload = dest.read_bytes()
                else:
                    raw = self.ring.read(frame, stamp)
                    if raw is None:
                        self._receipt("frame_unavailable", frame, stamp, reason)
                        continue
                    payload = _png(self.ring.width, self.ring.height, raw)
                    tmp = dest.with_suffix(".partial")
                    with tmp.open("wb") as stream:
                        stream.write(payload)
                    tmp.replace(dest)
                self._receipt(
                    "saved", frame, stamp, reason, sha256=sha256(payload).hexdigest()
                )
            except (OSError, ValueError) as exc:
                self._receipt(
                    "write_error", frame, stamp, reason, error=type(exc).__name__
                )

    def __exit__(self, *_):
        self.done.set()
        if self.thread is not None:
            self.thread.join(timeout=2.0)
            if self.thread.is_alive():
                self.write(
                    {
                        "event": "frame_archive_incomplete",
                        "now_ms": time.monotonic_ns() // 1000000,
                    }
                )
