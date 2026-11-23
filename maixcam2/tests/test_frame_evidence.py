import json
import multiprocessing
import tempfile
import time
import unittest
from functools import partial
from pathlib import Path
from threading import Event

import numpy as np
from rescue_vision.evidence import FrameEvidence, RawFrameRing, evidence_dir, image_name
from rescue_vision.process_worker import VisionWorker
from rescue_vision.round_report import summarize
from rescue_vision.types import Scene


class _Capture:
    def __init__(self, i, stamp):
        self.frame_id, self.captured_ms = i, stamp

    def rgb(self):
        return np.full((8, 10, 3), (self.frame_id, 17, 63), np.uint8)


class _Camera:
    def __init__(self, release):
        self.release = release
        self.i = 0

    def read_image(self):
        if self.i:
            self.release.wait(0.02)
            return None
        self.i += 1
        return _Capture(23, 4567)

    def detect(self, capture):
        return Scene(capture.frame_id, capture.captured_ms, 10, 8, ())


class Evidence(unittest.TestCase):
    def test_exact_raw_png_and_independent_visit_report(self):
        import cv2

        ctx = multiprocessing.get_context("spawn")
        cache = RawFrameRing(ctx, 10, 8, 2)
        cache.publish(_Capture(7, 1000))
        cache.publish(_Capture(8, 1040))
        events = [
            {"event": "connected", "mode": "rehearse", "source": "board"},
            {"event": "match_state", "state": 2, "now_ms": 990},
        ]
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "run.jsonl"
            with FrameEvidence(path, events.append, cache) as archive:
                archive.record(
                    {
                        "event": "decision",
                        "phase": "observe_gate",
                        "now_ms": 1004,
                        "scene": {"frame_id": 7, "captured_ms": 1000},
                    }
                )
                archive.record(
                    {
                        "event": "decision",
                        "phase": "observe_gate",
                        "now_ms": 1020,
                        "scene": {"frame_id": 99, "captured_ms": 1016},
                    }
                )
                visit = {
                    "label": "green",
                    "item_frame_id": 7,
                    "item_ms": 1000,
                    "gate_frame_id": 8,
                    "gate_ms": 1040,
                }
                archive.record(
                    {"event": "rehearsal_visit", "now_ms": 1044, "visit": visit}
                )
            events.append({"event": "end_log", "dropped": 0})
            path.write_text("".join(json.dumps(e) + "\n" for e in events))
            result = summarize(path)["visits"][0]["raw_evidence"]
            for label, i in (("item", 7), ("gate", 8)):
                self.assertEqual(result[label]["status"], "saved")
                data = cv2.imread(result[label]["path"])
                np.testing.assert_array_equal(data[:, :, ::-1], _Capture(i, 0).rgb())
            self.assertFalse((evidence_dir(path) / image_name(99, 1016)).exists())
            Path(result["item"]["path"]).unlink()
            Path(result["gate"]["path"]).write_bytes(b"not a PNG file")
            result = summarize(path)["visits"][0]["raw_evidence"]
            self.assertEqual(result["item"]["status"], "file_missing")
            self.assertEqual(result["gate"]["status"], "file_mismatch")

    def test_ring_overwrite_and_same_id_wrong_timestamp_never_substitute(self):
        cache = RawFrameRing(multiprocessing.get_context("spawn"), 10, 8, 2)
        cache.publish(_Capture(7, 1000))
        cache.publish(_Capture(9, 1080))
        self.assertIsNone(cache.read(7, 1000))
        self.assertIsNone(cache.read(9, 1000))
        events = []
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "trace"
            with FrameEvidence(path, events.append, cache) as archive:
                archive.record(
                    {
                        "event": "decision",
                        "phase": "observe_item",
                        "scene": {"frame_id": 7, "captured_ms": 1000},
                    }
                )
        self.assertTrue(any(e.get("status") == "frame_unavailable" for e in events))

    def test_full_archive_queue_returns_without_blocking_control(self):
        busy, release = Event(), Event()

        class Slow:
            def read(self, frame, stamp):
                busy.set()
                release.wait(2)

        with tempfile.TemporaryDirectory() as temp:
            events = []
            with FrameEvidence(
                Path(temp) / "trace", events.append, Slow(), capacity=1
            ) as archive:

                def post(i):
                    archive.record(
                        {
                            "event": "decision",
                            "phase": f"phase_{i}",
                            "scene": {"frame_id": i, "captured_ms": 1000 + i},
                        }
                    )

                post(1)
                self.assertTrue(busy.wait(1))
                post(2)
                post(3)
                self.assertTrue(any(e.get("status") == "queue_full" for e in events))
                release.set()

    def test_spawned_worker_shares_original_exposure_id_and_rgb(self):
        release = multiprocessing.get_context("spawn").Event()
        with VisionWorker(partial(_Camera, release), evidence_size=(10, 8)) as worker:
            deadline = time.monotonic() + 4
            frame = None
            while frame is None and time.monotonic() < deadline:
                frame = worker.latest()
                time.sleep(0.002)
            self.assertIsNotNone(frame)
            self.assertEqual((frame.frame_id, frame.captured_ms), (23, 4567))
            self.assertEqual(
                worker.raw_frames.read(23, 4567), _Capture(23, 4567).rgb().tobytes()
            )
            release.set()
