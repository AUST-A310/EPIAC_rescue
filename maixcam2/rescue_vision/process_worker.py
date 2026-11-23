"""Isolate native camera/NPU calls from the UART owner's Python interpreter."""

from __future__ import annotations

import multiprocessing as mp
import pickle
import traceback

from .evidence import RawFrameRing
from .types import Scene


def _publish(storage, size, version, lock, packet):
    if len(packet) > len(storage):
        raise ValueError(
            f"scene exceeds single slot capacity ({len(packet)} > {len(storage)})"
        )
    with lock:
        memoryview(storage).cast("B")[: len(packet)] = packet
        size.value = len(packet)
        version.value += 1


def _produce(factory, storage, length, version, lock, stop, raw_frames):
    source = None
    try:
        source = factory()
        while not stop.is_set():
            if raw_frames is None:
                scene = source.read()
            else:
                capture = source.read_image()
                if capture is None:
                    scene = None
                else:
                    raw_frames.publish(capture)
                    scene = source.detect(capture)
                    if (scene.frame_id, scene.captured_ms) != (
                        capture.frame_id,
                        capture.captured_ms,
                    ):
                        raise ValueError(
                            "detector returned a different exposure from the raw camera"
                        )
            if scene is not None and not isinstance(scene, Scene):
                raise TypeError("vision source must return Scene or None")
            # Private, same-application process; the slot never accepts external wire/file bytes.
            _publish(
                storage,
                length,
                version,
                lock,
                pickle.dumps(("frame", scene), protocol=4),
            )
            if scene is None:
                stop.wait(0.002)
    except Exception:
        detail = traceback.format_exc()[-2000:]
        _publish(
            storage, length, version, lock, pickle.dumps(("error", detail), protocol=4)
        )
        raise
    finally:
        if source is not None and hasattr(source, "close"):
            source.close()


class VisionWorker:
    """Spawn before connecting the C board. The child creates and closes the camera and model.

    Each new acquisition overwrites a bounded shared slot. The foreground never waits on
    inference or the producer's lock. A native hang can be terminated without touching UART.
    """

    def __init__(self, source_factory, *, capacity_bytes=2_097_152, evidence_size=None):
        if type(capacity_bytes) is not int or capacity_bytes < 4096:
            raise ValueError("shared slot must be at least 4096 bytes")
        ctx = mp.get_context("spawn")
        self.raw_frames = RawFrameRing(ctx, *evidence_size) if evidence_size else None
        self._storage = ctx.RawArray("B", capacity_bytes)
        self._size, self._version = ctx.RawValue("I", 0), ctx.RawValue("Q", 0)
        self._lock, self._stop = ctx.Lock(), ctx.Event()
        self._cached = None
        self._seen_version = 0
        self._process = ctx.Process(
            target=_produce,
            name="rescue-perception",
            daemon=True,
            args=(
                source_factory,
                self._storage,
                self._size,
                self._version,
                self._lock,
                self._stop,
                self.raw_frames,
            ),
        )

    def latest(self):
        if self._process.pid is None:
            raise RuntimeError("enter the vision worker before reading frames")
        packet = None
        if self._lock.acquire(False):
            try:
                if self._seen_version != self._version.value:
                    packet = bytes(
                        memoryview(self._storage).cast("B")[: self._size.value]
                    )
                    self._seen_version = self._version.value
            finally:
                self._lock.release()
        if packet is not None:
            kind, payload = pickle.loads(packet)
            if kind == "error":
                raise RuntimeError(f"perception process failed:\n{payload}")
            self._cached = payload
        if self._process.exitcode is not None:
            raise RuntimeError(f"perception exited with code {self._process.exitcode}")
        return self._cached

    def __enter__(self):
        self._process.start()
        return self

    def __exit__(self, *_):
        self._stop.set()
        self._process.join(timeout=0.5)
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=0.5)
        if self._process.is_alive():
            self._process.kill()
            self._process.join(timeout=0.5)
        if not self._process.is_alive():
            self._process.close()
