"""Decode the five AX620E YOLO11-seg outputs exported by training/export_ax.py.

All probabilities, boxes and mask coefficients use the same stride-major anchor index.
The prototype tensor is read-only throughout inference, including overlapping instances.
"""

from __future__ import annotations

import configparser
import math
from dataclasses import dataclass
from pathlib import Path

from .types import LABELS


def read_mud(path):
    """Validate the project model descriptor and both deployed AX binaries without opening hardware."""
    path = Path(path)
    cfg = configparser.ConfigParser(interpolation=None)
    with path.open(encoding="utf-8") as stream:
        cfg.read_file(stream)
    if (
        cfg.get("basic", "type", fallback="") != "axmodel"
        or cfg.get("extra", "model_type", fallback="") != "yolo11"
        or cfg.get("extra", "type", fallback="") != "seg"
    ):
        raise ValueError("MaixCAM2 requires a YOLO11-seg AXMODEL MUD")
    if cfg.get("extra", "input_type", fallback="") not in ("rgb", "bgr"):
        raise ValueError("expected RGB888/BGR888 model input")
    labels = tuple(
        s.strip() for s in cfg.get("extra", "labels", fallback="").split(",")
    )
    if labels not in (LABELS[:-1], LABELS):
        raise ValueError("MUD labels differ from training class order")
    for key in ("mean", "scale"):
        values = [float(v) for v in cfg.get("extra", key, fallback="").split(",")]
        if (
            len(values) != 3
            or not all(map(math.isfinite, values))
            or (key == "scale" and min(values) <= 0)
        ):
            raise ValueError(
                f"MUD {key} needs three finite channel values with positive scale"
            )
    paths = [
        path.parent / cfg.get("basic", k, fallback="")
        for k in ("model_npu", "model_vnpu")
    ]
    if paths[0].resolve() == paths[1].resolve():
        raise ValueError("MUD needs separate NPU2 and NPU1 binaries")
    for model in paths:
        if (
            model.suffix.lower() != ".axmodel"
            or not model.is_file()
            or model.stat().st_size <= 0
        ):
            raise ValueError(f"missing or empty MUD AX binary: {model}")
    return cfg


@dataclass(frozen=True)
class Instance:
    class_id: int
    score: float
    x: int
    y: int
    w: int
    h: int
    seg_mask: object  # Local 2-D uint8 foreground, indexed [row, column].


def tensor_layout(names_shapes, width, height, classes):
    """Match output metadata by shape. AX compiler names may differ from the original ONNX."""
    if min(width, height) < 32 or width % 32 or height % 32:
        raise ValueError("raw segmentation requires input dimensions divisible by 32")
    shapes = {
        (1, height // s, width // s, 64 + classes): f"stride{s}" for s in (8, 16, 32)
    }
    anchors = sum((height // s) * (width // s) for s in (8, 16, 32))
    shapes[(1, height // 4, width // 4, 32)] = "prototype"
    shapes[(1, anchors, 32)] = shapes[(1, anchors, 32, 1)] = "coefficients"
    resolved = {}
    for name, shape in names_shapes:
        kind = shapes.get(tuple(shape))
        if kind is None or kind in resolved or name in resolved.values():
            raise ValueError(
                f"unexpected or ambiguous AX segmentation output {name} {shape}"
            )
        resolved[kind] = name
    if len(resolved) != 5:
        raise ValueError(
            "expected three NHWC heads, one NHWC prototype and per-anchor coefficients"
        )
    return resolved


def _sigmoid(values):
    import numpy as np

    return 1.0 / (1.0 + np.exp(-np.clip(values, -80, 80)))


def _candidates(arrays, classes, conf):
    """Translate surviving anchor-centred DFL boxes to full-resolution float xyxy before NMS."""
    import numpy as np

    boxes, ids, scores, anchors = [], [], [], []
    offset = 0
    for stride in (8, 16, 32):
        head = arrays[f"stride{stride}"][0]
        height, width = head.shape[:2]
        raw = head.reshape(-1, 64 + classes)
        labels = raw[:, 64:].argmax(axis=1)
        strengths = _sigmoid(raw[np.arange(len(labels)), 64 + labels])
        keep = np.flatnonzero(strengths > conf)
        if keep.size:
            dfl = raw[keep, :64].reshape(-1, 4, 16)
            distribution = np.exp(dfl - dfl.max(axis=2, keepdims=True))
            distance = (
                distribution @ np.arange(16, dtype=np.float32)
            ) / distribution.sum(axis=2)
            centers = (
                np.stack((keep % width, keep // width), axis=1).astype(np.float32) + 0.5
            )
            xyxy = (
                np.concatenate(
                    (centers - distance[:, :2], centers + distance[:, 2:]), axis=1
                )
                * stride
            )
            boxes.append(xyxy)
            ids.append(labels[keep])
            scores.append(strengths[keep])
            anchors.append(keep + offset)
        offset += width * height
    if not boxes:
        return None
    return tuple(np.concatenate(parts) for parts in (boxes, ids, scores, anchors))


def _class_nms(boxes, classes, scores, iou):
    """Suppress only same-class boxes. Equal scores preserve original anchor order."""
    import numpy as np

    area = np.prod(boxes[:, 2:] - boxes[:, :2], axis=1)
    order = np.argsort(-scores, kind="stable")
    kept = []
    while order.size:
        i, rest = order[0], order[1:]
        kept.append(i)
        if len(kept) > 128:
            raise ValueError(
                "more than 128 independent scene instances; reassess model and threshold"
            )
        overlap = np.maximum(
            0.0,
            np.minimum(boxes[i, 2:], boxes[rest, 2:])
            - np.maximum(boxes[i, :2], boxes[rest, :2]),
        )
        intersection = overlap.prod(axis=1)
        union = np.maximum(
            area[i] + area[rest] - intersection, np.finfo(np.float32).tiny
        )
        order = rest[(classes[rest] != classes[i]) | (intersection <= iou * union)]
    return kept


def decode(arrays, width, height, classes, conf, iou, mask_threshold):
    """Decode AX-layout float arrays. Native-resolution bilinear mask logits are cropped per box."""
    import cv2
    import numpy as np

    checked = tensor_layout(
        ((name, arr.shape) for name, arr in arrays.items()), width, height, classes
    )
    if any(role != name for role, name in checked.items()):
        raise ValueError("AX outputs differ from declared shapes")
    if any(
        arr.dtype != np.float32 or not np.isfinite(arr).all() for arr in arrays.values()
    ):
        raise ValueError("expected finite, dequantized float32 model outputs")
    chosen = _candidates(arrays, classes, conf)
    if chosen is None:
        return []
    boxes, class_ids, scores, anchors = chosen
    proto = arrays["prototype"][0]
    weights = arrays["coefficients"].reshape(-1, 32)
    # Map the configurable 8-bit probability threshold to logits. At 127 the cut is exactly 0.
    probability = (mask_threshold + 0.5) / 255
    threshold = math.log(probability / (1 - probability))
    result = []
    for i in _class_nms(boxes, class_ids, scores, iou):
        xa, ya, xb, yb = np.ceil(
            np.clip(boxes[i], [0, 0, 0, 0], [width, height, width, height])
        ).astype(int)
        if xa >= xb or ya >= yb:
            continue
        # Each dot product returns a new plane. In-place accumulation corrupts nested masks.
        logits = np.einsum("hwc,c->hw", proto, weights[anchors[i]], optimize=False)
        full = cv2.resize(logits, (width, height), interpolation=cv2.INTER_LINEAR)
        local = (full[ya:yb, xa:xb] > threshold).astype(np.uint8)
        result.append(
            Instance(
                int(class_ids[i]),
                float(scores[i]),
                int(xa),
                int(ya),
                int(xb - xa),
                int(yb - ya),
                local,
            )
        )
    return result


class AxSegment:
    """Synchronous Maix NN entry point. Keep tensor owners alive until all masks are decoded."""

    def __init__(self, network, width, height, descriptor):
        self.network = network
        self.width, self.height = width, height
        self.labels = tuple(network.extra_info_labels())
        self.mean = [float(v) for v in descriptor["extra"]["mean"].split(",")]
        self.scale = [float(v) for v in descriptor["extra"]["scale"].split(",")]
        if self.labels != tuple(
            s.strip() for s in descriptor["extra"]["labels"].split(",")
        ):
            raise ValueError("loaded NN labels differ from the validated descriptor")
        inputs = network.inputs_info()
        if len(inputs) != 1 or tuple(inputs[0].shape) not in (
            (1, height, width, 3),
            (1, 3, height, width),
        ):
            raise ValueError("AX input shape differs from camera configuration")
        self.layout = tensor_layout(
            ((layer.name, layer.shape) for layer in network.outputs_info()),
            width,
            height,
            len(self.labels),
        )

    def input_width(self):
        return self.width

    def input_height(self):
        return self.height

    def detect(self, image, *, conf_th, iou_th, mask_threshold):
        from maix import tensor

        outputs = self.network.forward_image(
            image, self.mean, self.scale, copy_result=False
        )
        if outputs is None or set(outputs.keys()) != set(self.layout.values()):
            raise ValueError(
                "Maix forward did not return the expected five outputs for this frame"
            )
        arrays = {}
        for role, name in self.layout.items():
            native = outputs[name]
            # The Maix converter reinterprets a pointer. Check the native element type before taking a view.
            if native.dtype() != tensor.DType.FLOAT32:
                raise ValueError(f"{name} needs dequantized Maix FLOAT32 output")
            arrays[role] = tensor.tensor_to_numpy_float32(native, copy=False)
        return decode(
            arrays,
            self.width,
            self.height,
            len(self.labels),
            conf_th,
            iou_th,
            mask_threshold,
        )
