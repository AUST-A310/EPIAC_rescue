import sys
import tempfile
import unittest
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "training"))
from dataset import prepare
from export_ax import build_config


class TrainingDataTests(unittest.TestCase):
    def test_polygons_group_split_and_leakage(self):
        with tempfile.TemporaryDirectory() as t:
            root = Path(t)
            spec = {k: [k] for k in ("train", "val", "test")}
            for i, k in enumerate(spec):
                for sub in ("images", "labels"):
                    (root / k / sub).mkdir(parents=True)
                Image.new("RGB", (384, 288), (i * 60, 0, 0)).save(
                    root / k / "images/1.jpg"
                )
                (root / k / "labels/1.txt").write_text("0 0.2 0.2 0.4 0.2 0.4 0.4")
            out = root / "ready"
            self.assertEqual(prepare(root, spec, out)["test"]["instances"]["green"], 1)
            (root / "test/images/1.jpg").write_bytes(
                (root / "train/images/1.jpg").read_bytes()
            )
            with self.assertRaisesRegex(ValueError, "leaked"):
                prepare(root, spec, root / "bad")
            self.assertFalse((root / "bad").exists())
            (root / "test/labels/1.txt").write_text("0 .5 .5 .2 .2")
            with self.assertRaises(ValueError):
                prepare(root, spec, root / "bad")

    def test_ax_segmentation_layout(self):
        cfg = build_config("NPU1", 30)
        outputs = cfg["output_processors"]
        self.assertEqual(len(outputs), 5)
        self.assertEqual(
            outputs[-1], {"tensor_name": "coefficients", "dst_perm": [0, 2, 1]}
        )
        self.assertTrue(all(o["dst_perm"] == [0, 2, 3, 1] for o in outputs[:-1]))
