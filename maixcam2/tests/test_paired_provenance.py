"""Verify lineage across both AX modes and the OpenCV export, including old independent runs."""

import json
import sys
import tempfile
import unittest
from hashlib import sha256
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np

from rescue_vision.offline import model_identity
from rescue_vision.types import LABELS

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "training"))
from compile_ax import compile_job
from evaluate_instances import evaluate, score_frame, summarize


def fake_build(command, **kwargs):
    folder = Path(command[command.index("--output_dir") + 1])
    folder.mkdir()
    (folder / "compiled.axmodel").write_bytes(folder.name.encode())


class PairedProvenanceTests(unittest.TestCase):
    def test_cpu_and_both_ax_binaries_carry_the_checked_source(self):
        with tempfile.TemporaryDirectory() as temp:
            job = Path(temp)
            graph = job / "rescue.onnx"
            graph.write_bytes(b"five raw outputs")
            (job / "classes.json").write_text(json.dumps(LABELS[:-1]))
            (job / "outputs.json").write_text("{}")
            pt = sha256(b"original checkpoint").hexdigest()
            origin = {
                "source_pt_sha256": pt,
                "source_onnx_sha256": sha256(graph.read_bytes()).hexdigest(),
            }
            self.assertIsNone(model_identity(graph, "onnx_cpu")[1])
            (job / "provenance.json").write_text(json.dumps(origin))
            self.assertEqual(model_identity(graph, "onnx_cpu")[1], pt)
            with patch("compile_ax.subprocess.run", side_effect=fake_build):
                deploy = compile_job(job)
            mud = deploy / "rescue.mud"
            self.assertEqual(model_identity(mud, "yolo11_seg")[1], pt)
            (deploy / "rescue_vnpu.axmodel").write_bytes(b"from another compilation")
            with self.assertRaisesRegex(ValueError, "differs"):
                model_identity(mud, "yolo11_seg")
            graph.write_bytes(b"wrong ONNX")
            with self.assertRaisesRegex(ValueError, "differs"):
                model_identity(graph, "onnx_cpu")

    def test_pt_raw_mask_count_is_unavailable_after_public_api_filter(self):
        frame = score_frame([], [], 0.5)
        self.assertIsNone(
            summarize([frame], captures_raw=False)["classes"]["green"][
                "empty_raw_masks"
            ]
        )
        self.assertEqual(summarize([frame])["classes"]["green"]["empty_raw_masks"], 0)

    def test_empty_raw_masks_and_old_reports(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            folder = root / "run"
            folder.mkdir()
            sample = root / "images/test/s1/frame.png"
            sample.parent.mkdir(parents=True)
            cv2.imwrite(str(sample), np.ones((32, 32, 3), dtype=np.uint8))
            ann = root / "labels/test/s1/frame.txt"
            ann.parent.mkdir(parents=True)
            ann.write_text("0 .1 .1 .4 .1 .4 .5")
            digest = sha256(sample.read_bytes()).hexdigest()
            key = {"session": "s1", "image": "frame.png", "sha256": digest}
            (root / "split-report.json").write_text(
                json.dumps({"test": {"native_size": [32, 32], "frames": [key]}})
            )
            cv2.imwrite(str(folder / "empty.png"), np.zeros((4, 4), np.uint8))
            info = {"conf": 0.35, "iou": 0.45, "mask_threshold": 127}
            frame = {
                **key,
                "size": [32, 32],
                "backend": "yolo11_seg",
                "inference": info,
                "instances": [
                    {
                        "label": "green",
                        "score": 0.8,
                        "xywh": [1, 1, 4, 4],
                        "mask": "empty.png",
                    }
                ],
            }
            report_file = folder / "instances.jsonl"
            report_file.write_text(json.dumps(frame))
            weights = root / "other.pt"
            weights.write_bytes(b"unrelated checkpoint")
            summary = evaluate(root, folder)["results"]["yolo11_seg"]
            green = summary["overall"]["classes"]["green"]
            self.assertEqual(
                (green["tp"], green["fp"], green["fn"], green["empty_raw_masks"]),
                (0, 0, 1, 1),
            )
            self.assertEqual(
                summary["review_frames"][0]["errors"]["green"]["empty_raw_masks"], 1
            )
            with self.assertRaisesRegex(ValueError, "no source PT"):
                evaluate(root, folder, weights=weights)
            info["source_pt_sha256"] = sha256(b"source checkpoint").hexdigest()
            report_file.write_text(json.dumps(frame))
            with self.assertRaisesRegex(ValueError, "differs"):
                evaluate(root, folder, weights=weights)
