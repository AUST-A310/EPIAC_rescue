"""Model-output contract and overlapping instance geometry; no device or trained model required."""

import unittest
from unittest.mock import Mock

import numpy as np

from rescue_vision.ax_segment import OnnxSegment, decode, tensor_layout
from rescue_vision.offline import RGBImage


def arrays():
    width, height = 96, 64
    data = {
        f"stride{s}": np.full((1, height // s, width // s, 74), -35.0, np.float32)
        for s in (8, 16, 32)
    }
    data["prototype"] = np.zeros((1, 16, 24, 32), np.float32)
    data["coefficients"] = np.zeros((1, 126, 32), np.float32)
    x = np.arange(24)
    data["prototype"][0, :, :, 0] = x - 8
    data["prototype"][0, :, :, 1] = 2 * (7 - x)
    for col, class_id, score, lft, rgt, weights in (
        (4, 0, 7, 2, 2, [1, 1]),
        (5, 4, 6, 3, 1, [1, 0]),
        (3, 0, 5, 1, 3, [1, 0]),
    ):
        head = data["stride8"][0, 3, col]
        head[64 + class_id] = score
        head[[lft, 16 + 2, 32 + rgt, 48 + 2]] = 20
        data["coefficients"][0, 3 * 12 + col, :2] = weights
    return data


class RawSegTest(unittest.TestCase):
    def test_overlapping_boxes_keep_independent_masks_in_either_score_order(self):
        raw = arrays()
        unchanged = raw["prototype"].copy()
        raw["prototype"].flags.writeable = False
        first = decode(raw, 96, 64, 10, 0.5, 0.45, 127)
        self.assertEqual([d.class_id for d in first], [0, 4])
        self.assertEqual(
            (first[0].x, first[0].y, first[0].w, first[0].h), (20, 12, 32, 32)
        )
        self.assertFalse(np.array_equal(first[0].seg_mask, first[1].seg_mask))
        raw["stride8"][0, 3, 5, 68] = 9
        second = decode(raw, 96, 64, 10, 0.5, 0.45, 127)
        self.assertEqual([d.class_id for d in second], [4, 0])
        for a, b in zip(first, reversed(second)):
            np.testing.assert_array_equal(a.seg_mask, b.seg_mask)
        np.testing.assert_array_equal(unchanged, raw["prototype"])

    def test_cpu_transposes_named_raw_outputs_and_feeds_normalized_rgb_to_shared_decoder(
        self,
    ):
        raw = arrays()
        net = OnnxSegment.__new__(OnnxSegment)
        net.width, net.height, net.labels = 96, 64, tuple(range(10))
        net.names = tuple(raw)
        net.net = Mock()
        net.net.forward.return_value = [
            v.transpose(0, 2, 1) if k == "coefficients" else v.transpose(0, 3, 1, 2)
            for k, v in raw.items()
        ]
        rgb = np.zeros((64, 96, 3), np.uint8)
        rgb[:] = [16, 64, 128]
        results = net.detect(
            RGBImage(rgb), conf_th=0.5, iou_th=0.45, mask_threshold=127
        )
        self.assertEqual([obj.class_id for obj in results], [0, 4])
        batch, input_name = net.net.setInput.call_args.args
        self.assertEqual(input_name, "images")
        self.assertEqual(batch.shape, (1, 3, 64, 96))
        np.testing.assert_allclose(batch[0, :, 0, 0], np.asarray([16, 64, 128]) / 255)
        expected = decode(raw, 96, 64, 10, 0.5, 0.45, 127)
        for instance, reference in zip(results, expected):
            np.testing.assert_array_equal(instance.seg_mask, reference.seg_mask)

    def test_permuted_native_names_and_singleton_coefficient_axis(self):
        raw = arrays()
        raw["coefficients"] = raw["coefficients"][..., None]
        info = [(str(i), raw[k].shape) for i, k in enumerate(reversed(raw))]
        mapping = tensor_layout(info, 96, 64, 10)
        self.assertEqual(mapping["coefficients"], "0")
        self.assertEqual(len(decode(raw, 96, 64, 10, 0.5, 0.45, 127)), 2)
        with self.assertRaises(ValueError):
            tensor_layout(info[:-1], 96, 64, 10)
        raw["stride16"], raw["stride32"] = raw["stride32"], raw["stride16"]
        with self.assertRaisesRegex(ValueError, "declared shapes"):
            decode(raw, 96, 64, 10, 0.5, 0.45, 127)

    def test_corrupt_numeric_output_fails_instead_of_reporting_clear_scene(self):
        raw = arrays()
        raw["coefficients"][0, 0, 0] = np.nan
        with self.assertRaisesRegex(ValueError, "finite"):
            decode(raw, 96, 64, 10, 0.5, 0.45, 127)
        raw["coefficients"] = np.zeros((1, 32, 126), np.float32)
        with self.assertRaises(ValueError):
            decode(raw, 96, 64, 10, 0.5, 0.45, 127)


if __name__ == "__main__":
    unittest.main()
