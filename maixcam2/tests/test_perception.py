"""Exercise actual LAB conversion and contour extraction with deterministic input pixels."""

import json
import types
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

import cv2
import numpy as np

from rescue_vision.colour import evaluate_masks
from rescue_vision.colour import main as colour_main
from rescue_vision.offline import main as offline_main
from rescue_vision.perception import (
    MODEL_LABELS,
    CapturedImage,
    LabDetector,
    LivePerception,
    YoloDetector,
    calibrate_lab,
    lab_masks,
    mask_detections,
    open_perception,
    paint_overlay,
)
from rescue_vision.types import Scene


class MaixImage:
    def __init__(self, pixels):
        self.pixels = pixels

    def width(self):
        return self.pixels.shape[1]

    def height(self):
        return self.pixels.shape[0]

    def to_bytes(self):
        return self.pixels.tobytes()


def network(items):
    return types.SimpleNamespace(
        labels=MODEL_LABELS,
        detect=lambda img, **kwargs: items,
        input_width=lambda: 80,
        input_height=lambda: 64,
        input_format=lambda: "rgb",
    )


def obj(label, data, x, y):
    return types.SimpleNamespace(
        class_id=MODEL_LABELS.index(label),
        score=0.91,
        x=x,
        y=y,
        w=data.shape[1],
        h=data.shape[0],
        seg_mask=(data > 127).astype(np.uint8),
    )


def yolo(items, thresholds=None):
    return YoloDetector(
        network(items),
        conf=0.35,
        iou=0.45,
        min_pixels=5,
        mask_threshold=127,
        thresholds=thresholds or {},
        min_lab_fraction=0.5,
    )


def make_mud(path):
    path.write_text(
        "[basic]\ntype=axmodel\nmodel_npu=full.axmodel\nmodel_vnpu=virtual.axmodel\n"
        "[extra]\nmodel_type=yolo11\ntype=seg\ninput_type=rgb\nmean=0,0,0\n"
        "scale=.00392,.00392,.00392\nlabels=" + ",".join(MODEL_LABELS) + "\n"
    )
    for file in ("full.axmodel", "virtual.axmodel"):
        (path.parent / file).write_bytes(b"fixture")


def raw_network():
    layers = {
        f"head{s}": np.full((1, 64 // s, 96 // s, 74), -30.0, np.float32)
        for s in (8, 16, 32)
    }
    layers["coeff"] = np.zeros((1, 126, 32), np.float32)
    layers["proto"] = np.ones((1, 16, 24, 32), np.float32)
    layers["proto"][0, 6:8, 8:10, 0] = -2
    head = layers["head8"][0, 3, 4]
    head[64] = 9
    head[[2, 18, 34, 50]] = 10
    layers["coeff"][0, 3 * 12 + 4, 0] = 1
    net = Mock()
    net.extra_info_labels.return_value = MODEL_LABELS
    net.inputs_info.return_value = [
        types.SimpleNamespace(name="images", shape=(1, 64, 96, 3))
    ]
    net.outputs_info.return_value = [
        types.SimpleNamespace(name=k, shape=v.shape) for k, v in layers.items()
    ]
    net.forward_image.return_value = {
        name: types.SimpleNamespace(dtype=lambda: "f32", pixels=v)
        for name, v in layers.items()
    }
    return net


class PerceptionTest(unittest.TestCase):
    def setUp(self):
        self.rgb = np.zeros((64, 80, 3), dtype=np.uint8)
        self.rgb[21:36, 30:50] = (0, 210, 0)
        self.cap = CapturedImage(11, 307, MaixImage(self.rgb))

    def test_roi_calibration_and_lab_roundtrip(self):
        bounds = calibrate_lab([self.rgb, self.rgb], (32, 22, 9, 7))
        mask = lab_masks(self.rgb, {"green": bounds})["green"]
        self.assertEqual(cv2.countNonZero(mask), 20 * 15)
        detector = LabDetector({"green": bounds})
        scene = detector.detect(self.cap)
        self.assertEqual((scene.frame_id, scene.captured_ms), (11, 307))
        (target,) = scene.detections
        self.assertEqual((target.label, target.precise), ("green", False))
        self.assertEqual(max(v for _, v in target.foot), 35)
        self.assertLess(
            min(v for _, v in target.outline), min(v for _, v in target.foot)
        )
        self.assertEqual(Scene.from_dict(scene.as_dict()), scene)
        original = self.rgb.copy()
        self.assertFalse(
            np.array_equal(paint_overlay(self.cap.rgb(), scene.detections), original)
        )
        np.testing.assert_array_equal(self.rgb, original)
        for roi in ((-1, 0, 5, 5), (25, 60, 100, 30)):
            with self.assertRaises(ValueError):
                calibrate_lab([self.rgb], roi)
        with self.assertRaises(ValueError):
            calibrate_lab([], (0, 0, 5, 5))

    def test_uses_local_mask_with_frame_offset_and_preserves_zone_concavity(self):
        local = np.full((16, 20), 220, dtype=np.uint8)
        local[:8, 8:12] = 24  # A notch open to exterior.
        result = yolo([obj("red_supply", local, 12, 9)]).detect(self.cap)
        (zone,) = result.detections
        self.assertTrue(zone.precise)
        self.assertEqual(zone.outline, zone.foot)
        polygon = np.array(zone.outline, np.float32)
        self.assertGreater(cv2.pointPolygonTest(polygon, (17, 13), False), 0)
        self.assertLess(cv2.pointPolygonTest(polygon, (22, 12), False), 0)
        self.assertEqual(
            (min(x for x, y in zone.outline), min(y for x, y in zone.outline)), (12, 9)
        )

    def test_missing_mask_invalid_geometry_and_out_of_range_class_fail(self):
        blob = obj("green", np.ones((10, 8), np.uint8) * 255, 10, 10)
        for name, value in (("seg_mask", None), ("class_id", -1), ("x", 79)):
            with (
                self.subTest(name=name),
                patch.object(blob, name, value),
                self.assertRaises(ValueError),
            ):
                yolo([blob]).detect(self.cap)
        with self.assertRaises(ValueError):
            yolo([]).detect(CapturedImage(1, 1, MaixImage(self.rgb[:, :60])))

    def test_holes_and_fragmented_or_cut_off_objects_never_certify_completion(self):
        local = np.full((30, 32), 255, np.uint8)
        local[10:14, 11:18] = 0
        self.assertFalse(
            yolo([obj("red_supply", local, 4, 5)])
            .detect(self.cap)
            .detections[0]
            .precise
        )
        for label in ("green", "core", "injured", "hazard"):
            clipped = yolo([obj(label, local, 0, 10)]).detect(self.cap).detections
            self.assertTrue(all(not d.precise for d in clipped))
        local[10:15, :] = 0
        self.assertTrue(
            all(
                not d.precise
                for d in yolo([obj("green", local, 10, 10)]).detect(self.cap).detections
            )
        )

    def test_free_floor_tiles_never_mark_a_hole_clear(self):
        floor = np.full((48, 64), 255, np.uint8)
        floor[15:26, 10:33] = 0
        detections = mask_detections(
            "free",
            0.9,
            floor,
            (5, 4),
            (80, 64),
            precise=True,
            single_instance=True,
            min_pixels=5,
        )
        claimed = np.zeros_like(floor)
        for d in detections:
            self.assertTrue(d.precise)
            (x0, y0), _, (x1, y1), _ = d.outline
            claimed[
                int(np.ceil(y0 - 4)) : int(np.floor(y1 - 4)) + 1,
                int(np.ceil(x0 - 5)) : int(np.floor(x1 - 5)) + 1,
            ] = 1
        self.assertGreater(claimed.sum(), 1000)
        self.assertFalse((claimed & (floor == 0)).any())

    def test_conflicting_instance_masks_do_not_claim_single_piece(self):
        local = np.full((10, 10), 255, np.uint8)
        scene = yolo([obj("core", local, 4, 8), obj("green", local, 6, 9)]).detect(
            self.cap
        )
        self.assertEqual([d.precise for d in scene.detections], [False, False])

    def test_material_colour_disagreement_and_missed_hazard(self):
        green = calibrate_lab([self.rgb], (32, 22, 9, 7))
        local = np.full((10, 10), 240, np.uint8)
        # The model says green in a black area. A calibrated hazard threshold identifies a second blob.
        scene = yolo(
            [obj("green", local, 4, 10)], {"green": green, "hazard": green}
        ).detect(self.cap)
        self.assertEqual(
            [(d.label, d.precise) for d in scene.detections],
            [("green", False), ("hazard", False)],
        )
        found = yolo([obj("green", local, 32, 22)], {"green": green}).detect(self.cap)
        self.assertTrue(found.detections[0].precise)

    def test_capture_timestamp_precedes_read_and_never_restamps_inference(self):
        t = [400]
        cam = Mock()

        def read(block, block_ms):
            self.assertTrue(block)
            self.assertEqual(block_ms, 90)
            t[0] += 18
            return self.cap.image

        cam.read.side_effect = read
        live = LivePerception(
            cam,
            LabDetector({}),
            camera_lag_ms=25,
            read_timeout_ms=90,
            clock=lambda: t[0],
        )
        frame = live.read_image()
        self.assertEqual(frame.captured_ms, 375)
        t[0] += 88
        self.assertEqual(live.detect(frame).captured_ms, 375)
        self.assertEqual(live.read().frame_id, 2)
        live.close()
        cam.close.assert_called_once()
        with self.assertRaises(RuntimeError):
            live.read()
        bgr = CapturedImage(0, 0, MaixImage(self.rgb[:, :, ::-1]), bgr=True)
        np.testing.assert_array_equal(bgr.rgb(), self.rgb)

    def test_real_factory_contract_with_patched_maix_module(self):
        fmt = types.SimpleNamespace(FMT_RGB888="rgb", FMT_BGR888="bgr")
        maix = types.SimpleNamespace(
            camera=Mock(), image=types.SimpleNamespace(Format=fmt), nn=Mock()
        )
        maix.nn.NN.return_value = raw_network()
        with TemporaryDirectory() as tmp, patch.dict("sys.modules", {"maix": maix}):
            path = Path(tmp) / "rescue.mud"
            make_mud(path)
            cfg = {"backend": "yolo11_seg", "model": path, "width": 96, "height": 64}
            with open_perception(cfg):
                maix.nn.NN.assert_called_with(model=str(path), dual_buff=False)
                maix.camera.Camera.assert_called_with(96, 64, "rgb", fps=30, buff_num=1)
            path.write_text(
                path.read_text().replace("input_type=rgb", "input_type=bgr")
            )
            with open_perception(cfg) as live:
                self.assertTrue(live.bgr)
                maix.camera.Camera.assert_called_with(96, 64, "bgr", fps=30, buff_num=1)
            path.write_text(
                "[basic]\ntype=axmodel\n[extra]\nmodel_type=yolo11\ntype=detector\n"
            )
            with self.assertRaisesRegex(ValueError, "seg"):
                open_perception(cfg)

    def test_offline_ax_stills_use_original_mask_and_open_no_camera_or_uart(self):
        fmt = types.SimpleNamespace(FMT_RGB888="rgb", FMT_BGR888="bgr")
        images = types.SimpleNamespace(
            Format=fmt,
            load=Mock(return_value=MaixImage(np.zeros((64, 96, 3), np.uint8))),
        )
        maix = types.SimpleNamespace(camera=Mock(), image=images, nn=Mock())
        maix.tensor = types.SimpleNamespace(
            DType=types.SimpleNamespace(FLOAT32="f32"),
            tensor_to_numpy_float32=lambda t, copy=False: t.pixels,
        )
        maix.nn.NN.return_value = raw_network()
        with TemporaryDirectory() as tmp, patch.dict("sys.modules", {"maix": maix}):
            root = Path(tmp)
            make_mud(root / "rescue.mud")
            cfg = {
                "backend": "yolo11_seg",
                "model": "rescue.mud",
                "width": 96,
                "height": 64,
            }
            (root / "test.json").write_text(json.dumps({"vision": cfg}))
            cv2.imwrite(str(root / "real-scene.jpg"), np.zeros((64, 96, 3), np.uint8))
            dst = root / "held-out"
            offline_main(
                [str(root / "test.json"), str(dst), str(root / "real-scene.jpg")]
            )
            images.load.assert_called_once_with(
                str(root / "real-scene.jpg"), format="rgb"
            )
            maix.camera.Camera.assert_not_called()
            found = cv2.imread(
                str(dst / "0000-real-scene-green.png"), cv2.IMREAD_GRAYSCALE
            )
            self.assertEqual(found.shape, (64, 96))
            self.assertEqual(found[26, 34], 0)
            self.assertEqual(found[32, 44], 255)
            self.assertEqual(found[5, 5], 0)
            maix.nn.NN.return_value.forward_image.assert_called_once()
            neg = cv2.imread(
                str(dst / "0000-real-scene-hazard.png"), cv2.IMREAD_GRAYSCALE
            )
            self.assertFalse(neg.any())
            scene = Scene.from_dict(json.loads((dst / "scenes.jsonl").read_text()))
            self.assertEqual(scene.captured_ms, 0)
            self.assertFalse(scene.detections[0].precise)
            # A Maix tensor converter takes a raw pointer. Reject an unexpected native dtype first.
            maix.nn.NN.return_value.forward_image.return_value["head8"].dtype = lambda: (
                "i8"
            )
            with self.assertRaisesRegex(ValueError, "dequantized"):
                offline_main(
                    [
                        str(root / "test.json"),
                        str(root / "invalid-type"),
                        str(root / "real-scene.jpg"),
                    ]
                )

    def test_saved_images_share_live_colour_pipeline(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            img = root / "scene.png"
            self.assertTrue(
                cv2.imwrite(str(img), cv2.cvtColor(self.rgb, cv2.COLOR_RGB2BGR))
            )
            out = StringIO()
            with redirect_stdout(out):
                colour_main(
                    [
                        "sample",
                        "--label",
                        "green",
                        "--roi",
                        "32",
                        "22",
                        "9",
                        "7",
                        str(img),
                    ]
                )
            bounds = root / "bounds.json"
            bounds.write_text(out.getvalue())
            dst = root / "previews"
            colour_main(
                ["preview", "--thresholds", str(bounds), "--output", str(dst), str(img)]
            )
            self.assertEqual(
                cv2.countNonZero(cv2.imread(str(dst / "0000-scene-green.png"), 0)), 300
            )
            row = json.loads((dst / "scenes.jsonl").read_text())
            self.assertEqual(row["detections"][0]["label"], "green")
            self.assertFalse(row["detections"][0]["precise"])
            self.assertTrue((dst / "0000-scene-overlay.png").is_file())

    def test_mask_evaluation_preserves_empty_frames_and_rejects_missing_truth(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            pred, truth = root / "model", root / "hand"
            pred.mkdir()
            truth.mkdir()
            for name, p, t in (
                ("first", [255, 255, 0], [0, 255, 255]),
                ("miss", [0, 0, 0], [255, 0, 0]),
                ("empty", [255, 0, 0], [0, 0, 0]),
            ):
                (pred / (name + "-overlay.png")).touch()
                self.assertTrue(
                    cv2.imwrite(str(pred / (name + "-hazard.png")), np.uint8([p]))
                )
                self.assertTrue(
                    cv2.imwrite(str(truth / (name + "-hazard.png")), np.uint8([t]))
                )
                for d in (pred, truth):
                    self.assertTrue(
                        cv2.imwrite(
                            str(d / (name + "-core.png")), np.zeros((1, 3), np.uint8)
                        )
                    )
            report = evaluate_masks(pred, truth, ["hazard", "core"])
            self.assertEqual(
                (
                    report["hazard"]["tp_pixels"],
                    report["hazard"]["fp_pixels"],
                    report["hazard"]["fn_pixels"],
                ),
                (1, 2, 2),
            )
            self.assertAlmostEqual(report["hazard"]["iou"], 0.2)
            self.assertEqual(report["hazard"]["missed_frames"], ["miss"])
            self.assertEqual(report["hazard"]["false_positive_empty_frames"], ["empty"])
            self.assertIsNone(report["core"]["iou"])
            with self.assertRaisesRegex(ValueError, "missing binary mask"):
                evaluate_masks(pred, truth, ["green"])


if __name__ == "__main__":
    unittest.main()
