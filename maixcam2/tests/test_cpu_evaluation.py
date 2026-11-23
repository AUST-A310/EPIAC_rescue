"""Regression tests for observation-only CPU fallback and held-out instance accounting."""

import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image

from rescue_vision.ax_segment import read_onnx_package
from rescue_vision.perception import validate_vision
from rescue_vision.types import LABELS

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "training"))
from dataset import check_image
from evaluate_instances import score_frame, summarize


class CpuEvaluationTests(unittest.TestCase):
    def test_separate_instances_cannot_be_credited_as_two_by_a_merged_mask(self):
        a = np.zeros((24, 32), bool)
        a[4:12, 2:10] = True
        b = np.zeros_like(a)
        b[4:12, 10:18] = True
        frame = score_frame(
            [("green", a), ("green", b), ("hazard", b)],
            [("green", 0.9, a | b), ("free", 0.8, b)],
            0.5,
        )
        result = summarize([frame])
        self.assertEqual(result["classes"]["green"]["tp"], 1)
        self.assertEqual(result["classes"]["green"]["fn"], 1)
        self.assertEqual(result["classes"]["green"]["merged_predictions"], 1)
        self.assertEqual(result["classes"]["hazard"]["recall"], 0.0)
        self.assertEqual(result["hazard_pixels_predicted_free"], 64)

    def test_capture_can_use_empty_template_but_cpu_cannot_move_the_vehicle(self):
        for mode in ("align", "rehearse", "match"):
            with self.assertRaisesRegex(ValueError, "onnx_cpu"):
                validate_vision({"backend": "onnx_cpu"}, mode=mode)
        cfg = validate_vision(
            {"backend": "yolo11_seg", "model": "missing", "camera_lag_ms": None},
            mode="capture",
        )
        self.assertEqual(cfg["backend"], "lab")
        self.assertEqual(cfg["camera_lag_ms"], 0)
        self.assertNotIn("model", cfg)
        with self.assertRaisesRegex(ValueError, "gain"):
            validate_vision({"gain": False})
        with self.assertRaisesRegex(ValueError, "measure"):
            validate_vision({"backend": "lab"}, mode="align")

    def test_dimension_and_colour_contract_are_checked_without_hardware(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            model = root / "rescue.onnx"
            model.write_bytes(b"shape manifest check")
            (root / "classes.json").write_text(json.dumps(LABELS[:-1]))
            shapes = {
                "stride8": [1, 74, 8, 12],
                "stride16": [1, 74, 4, 6],
                "stride32": [1, 74, 2, 3],
                "prototype": [1, 32, 16, 24],
                "coefficients": [1, 32, 126],
            }
            (root / "outputs.json").write_text(json.dumps(shapes))
            self.assertEqual(read_onnx_package(model, 96, 64), LABELS[:-1])
            with self.assertRaisesRegex(ValueError, "unexpected"):
                read_onnx_package(model, 64, 96)
            path = root / "frame.png"
            Image.new("RGB", (96, 64)).save(path)
            check_image(path, (96, 64))
            with self.assertRaisesRegex(ValueError, "expected native"):
                check_image(path, (384, 288))
            path.write_bytes(b"damaged")
            with self.assertRaisesRegex(ValueError, "cannot decode"):
                check_image(path, (96, 64))
