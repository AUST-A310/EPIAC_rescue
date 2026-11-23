"""MaixCAM2 acquisition, calibrated colour masks and YOLO11 instance masks.

Only the camera factory imports MaixPy. The mask routines are shared by live images,
saved RGB frames and tests on a workstation. Coordinates are (u right, v down)
in the original calibrated camera image; thresholds use CIE L*, a*, b*.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, replace
from pathlib import Path

from .types import LABELS as SCENE_LABELS
from .types import Detection, Scene

MATERIALS = ("green", "core", "injured", "hazard")
REGIONS = ("red_supply", "red_medical", "blue_supply", "blue_medical")
MODEL_LABELS = (*MATERIALS, *REGIONS, "opponent", "free")
LABELS = frozenset(SCENE_LABELS)


def _uint8_rgb(rgb):
    import numpy as np

    if (
        not isinstance(rgb, np.ndarray)
        or rgb.dtype != np.uint8
        or rgb.ndim != 3
        or rgb.shape[2] != 3
    ):
        raise ValueError("expected an H x W x 3 uint8 RGB image")
    return rgb


def _integer(value, lo, hi, name):
    if type(value) is not int or not lo <= value <= hi:
        raise ValueError(f"{name} must be an integer in [{lo}, {hi}]")
    return value


def _fraction(value, name):
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not 0 < value <= 1
    ):
        raise ValueError(f"{name} must be in (0, 1]")
    return float(value)


def _lab_threshold(value):
    if len(value) != 6:
        raise ValueError("expected six LAB bounds: Lmin,Lmax,amin,amax,bmin,bmax")
    for pos, lo, hi in ((0, 0, 100), (2, -128, 127), (4, -128, 127)):
        _integer(value[pos], lo, hi, "LAB lower bound")
        _integer(value[pos + 1], value[pos], hi, "LAB upper bound")
    return tuple(value)


def calibrate_lab(images_rgb, roi, *, quantiles=(0.03, 0.97), padding=(3, 4, 4)):
    """Pool native-scale LAB pixels in an (x,y,width,height) ROI across registered RGB frames.

    Choose an ROI fully inside one material. This estimates bounds from the pooled distribution,
    so a single unusual pixel does not determine the range. Returns six inclusive integers.
    """
    import cv2
    import numpy as np

    if len(roi) != 4 or any(type(v) is not int for v in roi):
        raise ValueError("ROI must contain four pixel integers")
    x, y, w, h = roi
    if x < 0 or y < 0 or w < 1 or h < 1 or not (0 <= quantiles[0] < quantiles[1] <= 1):
        raise ValueError("invalid ROI or quantiles")
    if len(padding) != 3 or any(type(v) is not int or v < 0 for v in padding):
        raise ValueError("padding must contain three nonnegative integers")
    samples = []
    for image in images_rgb:
        rgb = _uint8_rgb(image)
        if x + w > rgb.shape[1] or y + h > rgb.shape[0]:
            raise ValueError("ROI outside calibration image")
        roi_lab = cv2.cvtColor(rgb[y : y + h, x : x + w], cv2.COLOR_RGB2LAB)
        samples.append(roi_lab.reshape(-1, 3))
    if not samples:
        raise ValueError("supply calibration frames")
    low, high = np.quantile(np.concatenate(samples), quantiles, axis=0)

    def physical(channels):
        return (channels[0] * 100 / 255, channels[1] - 128, channels[2] - 128)

    bounds = []
    for a, b, p, (minimum, maximum) in zip(
        physical(low), physical(high), padding, ((0, 100), (-128, 127), (-128, 127))
    ):
        bounds.extend((max(minimum, math.floor(a - p)), min(maximum, math.ceil(b + p))))
    return bounds


def lab_masks(rgb, thresholds):
    """Return contiguous uint8 masks (0 or 255) keyed by the configured class names."""
    import cv2

    if not thresholds:
        return {}
    lab = cv2.cvtColor(_uint8_rgb(rgb), cv2.COLOR_RGB2LAB)
    result = {}
    for label, values in thresholds.items():
        if label not in LABELS:
            raise ValueError(f"unknown LAB class {label!r}")
        l0, l1, a0, a1, b0, b1 = _lab_threshold(values)
        result[label] = cv2.inRange(
            lab,
            (math.ceil(l0 * 255 / 100), a0 + 128, b0 + 128),
            (math.floor(l1 * 255 / 100), a1 + 128, b1 + 128),
        )
    return result


def _rect(x, y, w, h):
    return (
        (float(x), float(y)),
        (float(x + w - 1), float(y)),
        (float(x + w - 1), float(y + h - 1)),
        (float(x), float(y + h - 1)),
    )


def _polygon(contour, x, y):
    return tuple(
        (float(px + x), float(py + y)) for px, py in contour.reshape(-1, 2).tolist()
    )


def _free_rectangles(mask, xy, cell=8):
    """Decompose holed free space into rectangles containing only foreground pixels.

    Collinear tile runs are merged vertically. Boundary fragments narrower than one tile
    remain unobserved. This representation never fills a hole with assumed free floor.
    """
    import numpy as np

    h, w = mask.shape
    rows, cols = h // cell, w // cell
    if not rows or not cols:
        return
    tiles = (
        mask[: rows * cell, : cols * cell]
        .reshape(rows, cell, cols, cell)
        .all(axis=(1, 3))
    )
    active = {}
    for row in range(rows + 1):
        spans = set()
        if row < rows:
            edges = np.flatnonzero(np.diff(np.pad(tiles[row].astype(np.int8), 1)))
            spans = set(zip(edges[::2].tolist(), edges[1::2].tolist()))
        for span in sorted(active.keys() - spans):
            start = active.pop(span)
            left, right = span
            # Pixel centres represent half-pixel cells. Adjacent rectangles meet exactly.
            x0, y0 = (
                max(0.0, xy[0] + cell * left - 0.5),
                max(0.0, xy[1] + cell * start - 0.5),
            )
            x1, y1 = xy[0] + cell * right - 0.5, xy[1] + cell * row - 0.5
            yield ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
        for span in spans:
            active.setdefault(span, row)


def _lower_contact(binary, contour, xy):
    """Return the observed lowest band of the silhouette; actual piece depth is metric calibration."""
    import cv2

    x, y, w, h = cv2.boundingRect(contour)
    height = min(h, max(3, math.ceil(h * 0.2)))
    top = y + h - height
    band = binary[top : y + h, x : x + w]
    pieces = cv2.findContours(band, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    if len(pieces) != 1 or cv2.contourArea(pieces[0]) <= 0:
        return ()
    return _polygon(pieces[0], xy[0] + x, xy[1] + top)


def mask_detections(
    label, score, binary, xy, frame_size, *, precise, single_instance, min_pixels
):
    """Convert a local instance or class mask into original-image polygons.

    Class masks can contain several physical pieces. A split NPU instance, a hole in a semantic
    zone, a clipped piece, or a degenerate contact patch cannot certify identity and capture.
    """
    import cv2
    import numpy as np

    fw, fh = frame_size
    ox, oy = xy
    if label not in LABELS or not math.isfinite(score) or not 0 <= score <= 1:
        raise ValueError("invalid label or score")
    if (
        not isinstance(binary, np.ndarray)
        or binary.ndim != 2
        or binary.dtype != np.uint8
        or ox < 0
        or oy < 0
        or ox + binary.shape[1] > fw
        or oy + binary.shape[0] > fh
    ):
        raise ValueError("mask geometry outside frame")
    contours, hierarchy = cv2.findContours(
        binary, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE
    )
    if hierarchy is None:
        return []
    exterior = [i for i, node in enumerate(hierarchy[0]) if node[3] < 0]
    # Exact contours can be very long on textured edges. For free floor, tile the actual mask
    # when it has holes or costly edges. For objects leave these observations uncertified.
    if label == "free" and any(
        hierarchy[0][i][2] >= 0 or len(contours[i]) > 256 for i in exterior
    ):
        return [
            Detection(label, score, ring, ring, precise)
            for ring in _free_rectangles(binary, xy)
        ]
    results = []
    for i in exterior:
        c = contours[i]
        x, y, w, h = cv2.boundingRect(c)
        if w < 2 or h < 2 or cv2.contourArea(c) < min_pixels:
            if single_instance and label != "free" and min(binary.shape) >= 2:
                # Even a tiny/fragmented predicted hazard remains an uncertain obstacle.
                ring = _rect(ox, oy, binary.shape[1], binary.shape[0])
                results.append(Detection("unknown", score, ring, ring, False))
            continue
        ring = _polygon(c, ox, oy) if len(c) <= 256 else _rect(ox + x, oy + y, w, h)
        clipped = ox + x < 1 or oy + y < 1 or ox + x + w >= fw or oy + y + h >= fh
        certain = (
            precise
            and len(c) <= 256
            and hierarchy[0][i][2] < 0
            and (not single_instance or len(exterior) == 1)
            and (label == "free" or not clipped)
        )
        if label in REGIONS or label == "free":
            foot = ring
        else:
            foot = _lower_contact(binary, c, xy)
            if not foot:
                foot, certain = ring, False
        # Contour hierarchy comparisons return numpy.bool_; scenes cross JSON/IPC as Python primitives.
        results.append(Detection(label, float(score), ring, foot, bool(certain)))
    return results


@dataclass(frozen=True)
class CapturedImage:
    """Image handle and conservative host-clock estimate of its acquisition time."""

    frame_id: int
    captured_ms: int
    image: object
    bgr: bool = False

    def rgb(self):
        import numpy as np

        w, h = self.image.width(), self.image.height()
        # MaixPy to_bytes() defaults to an independent packed copy. No pointer views into the ISP.
        arr = np.frombuffer(self.image.to_bytes(), dtype=np.uint8).reshape(h, w, 3)
        return arr[:, :, ::-1].copy() if self.bgr else arr

    def save_jpeg(self, path, quality=95):
        path = Path(path)
        if path.suffix.lower() not in (".jpg", ".jpeg"):
            raise ValueError("use .jpg or .jpeg")
        if int(self.image.save(str(path), _integer(quality, 1, 100, "quality"))) != 0:
            raise OSError(f"camera could not save {path}")


class LabDetector:
    """Pixel-accurate LAB contours for colour tuning and observation, with no identity authority."""

    def __init__(self, thresholds, min_pixels=12):
        self.thresholds = {k: _lab_threshold(v) for k, v in thresholds.items()}
        if set(self.thresholds) - LABELS:
            raise ValueError("unrecognized LAB label")
        self.min_pixels = _integer(min_pixels, 1, 1000000, "min_pixels")

    def detect(self, capture):
        rgb = capture.rgb()
        h, w = rgb.shape[:2]
        objects = []
        for name, mask in lab_masks(rgb, self.thresholds).items():
            objects.extend(
                mask_detections(
                    name,
                    1.0,
                    mask,
                    (0, 0),
                    (w, h),
                    precise=False,
                    single_instance=False,
                    min_pixels=self.min_pixels,
                )
            )
        return Scene(capture.frame_id, capture.captured_ms, w, h, tuple(objects))


class YoloDetector:
    """Filter the raw AX results; each instance and its pixel mask belong to the current frame."""

    def __init__(
        self,
        network,
        *,
        conf,
        iou,
        min_pixels,
        mask_threshold,
        thresholds,
        min_lab_fraction,
    ):
        self.network = network
        self.labels = tuple(network.labels)
        if set(self.labels) != set(MODEL_LABELS) and set(self.labels) != LABELS:
            raise ValueError(
                f"model needs competition labels {MODEL_LABELS} (unknown optional); got {self.labels}"
            )
        if len(set(self.labels)) != len(self.labels):
            raise ValueError("duplicate model labels")
        self.conf = _fraction(conf, "conf")
        self.iou = _fraction(iou, "iou")
        self.mask_threshold = _integer(mask_threshold, 0, 254, "mask_threshold")
        self.min_pixels = _integer(min_pixels, 1, 1000000, "min_pixels")
        self.thresholds = {k: _lab_threshold(v) for k, v in thresholds.items()}
        if set(self.thresholds) - set(MATERIALS):
            raise ValueError("YOLO colour corroboration uses material classes only")
        self.min_lab_fraction = _fraction(min_lab_fraction, "min_lab_fraction")

    def detect(self, capture, *, pixel_masks=None, instance_masks=None):
        """Optionally retain raw instance masks and per-class unions for paired evaluation."""
        import numpy as np

        fw, fh = capture.image.width(), capture.image.height()
        if (fw, fh) != (self.network.input_width(), self.network.input_height()):
            raise ValueError(
                "frame/model size mismatch; calibration uses native camera coordinates"
            )
        checks = lab_masks(capture.rgb(), self.thresholds) if self.thresholds else {}
        if pixel_masks is not None:
            if len(pixel_masks):
                raise ValueError("pass an empty mapping for this frame's pixel masks")
            pixel_masks.update(
                (name, np.zeros((fh, fw), np.uint8)) for name in self.labels
            )
        remaining_hazards = checks["hazard"].copy() if "hazard" in checks else None
        objects = []
        # One bit per occupied pixel; conflicting instance masks cannot certify a single object.
        occupied = np.zeros((fh, fw), np.uint8)
        conflict = np.zeros_like(occupied)
        instances = []
        for obj in self.network.detect(
            capture.image,
            conf_th=self.conf,
            iou_th=self.iou,
            mask_threshold=self.mask_threshold,
        ):
            idx = obj.class_id
            if not 0 <= idx < len(self.labels):
                raise ValueError("model returned class outside label table")
            name = self.labels[idx]
            x, y, w, h = obj.x, obj.y, obj.w, obj.h
            if x < 0 or y < 0 or w < 1 or h < 1 or x + w > fw or y + h > fh:
                raise ValueError("invalid instance geometry")
            binary = obj.seg_mask
            if (
                not isinstance(binary, np.ndarray)
                or binary.dtype != np.uint8
                or binary.shape != (h, w)
            ):
                raise ValueError("missing or misaligned local instance mask")
            if instance_masks is not None:
                instance_masks.append(obj)
            if pixel_masks is not None:
                pixel_masks[name][y : y + h, x : x + w] |= binary * 255
            area = np.count_nonzero(binary)
            if not area:
                if name != "free" and min(w, h) > 1:
                    ring = _rect(x, y, w, h)
                    objects.append(Detection("unknown", obj.score, ring, ring, False))
                continue
            certain = True
            if name in checks:
                lab = checks[name][y : y + h, x : x + w]
                certain = (
                    np.count_nonzero((lab != 0) & (binary != 0))
                    >= self.min_lab_fraction * area
                )
            if name == "hazard" and remaining_hazards is not None:
                remaining_hazards[y : y + h, x : x + w][binary != 0] = 0
            start = len(objects)
            objects.extend(
                mask_detections(
                    name,
                    obj.score,
                    binary,
                    (x, y),
                    (fw, fh),
                    precise=certain,
                    single_instance=True,
                    min_pixels=self.min_pixels,
                )
            )
            if name not in (*REGIONS, "free"):
                local = occupied[y : y + h, x : x + w]
                conflict[y : y + h, x : x + w] |= local & binary
                local |= binary
                instances.append((x, y, binary, range(start, len(objects))))
        for x, y, binary, indices in instances:
            h, w = binary.shape
            overlap = np.count_nonzero(conflict[y : y + h, x : x + w] & binary)
            if overlap > 0.05 * np.count_nonzero(binary):
                for i in indices:
                    objects[i] = replace(objects[i], precise=False)
        if remaining_hazards is not None:
            # A chromatic hazard missing from the NPU remains a precautionary obstacle.
            objects.extend(
                mask_detections(
                    "hazard",
                    1.0,
                    remaining_hazards,
                    (0, 0),
                    (fw, fh),
                    precise=False,
                    single_instance=False,
                    min_pixels=self.min_pixels,
                )
            )
        return Scene(capture.frame_id, capture.captured_ms, fw, fh, tuple(objects))


def paint_overlay(rgb, detections):
    """Return an independent RGB preview; outlines and contact patches use distinct colours."""
    import cv2
    import numpy as np

    out = _uint8_rgb(rgb).copy()
    for d in detections:
        ring = np.rint(d.outline).astype(np.int32)
        contact = np.rint(d.foot).astype(np.int32)
        cv2.polylines(
            out, [ring], True, (45, 240, 45) if d.precise else (255, 160, 20), 1
        )
        if d.foot != d.outline:
            cv2.polylines(out, [contact], True, (40, 170, 255), 1)
        x, y = ring[0].tolist()
        cv2.putText(
            out,
            d.label,
            (x, max(10, y)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.35,
            (255, 255, 255),
            1,
        )
    return out


class LivePerception:
    """Read has bounded camera wait. Measure complete inference latency on the mounted camera."""

    def __init__(
        self, cam, detector, *, camera_lag_ms, read_timeout_ms, bgr=False, clock=None
    ):
        self.camera, self.detector = cam, detector
        self.lag_ms = _integer(camera_lag_ms, 0, 1000, "camera_lag_ms")
        self.timeout = _integer(read_timeout_ms, 1, 1000, "read_timeout_ms")
        self.bgr = bgr
        self.clock = clock or (lambda: time.monotonic_ns() // 1000000)
        self.frame_id = 0

    def read_image(self):
        if self.camera is None:
            raise RuntimeError("camera closed")
        timestamp = self.clock() - self.lag_ms
        image = self.camera.read(block=True, block_ms=self.timeout)
        if image is None:
            return None
        self.frame_id += 1
        return CapturedImage(self.frame_id, timestamp, image, self.bgr)

    def detect(self, captured):
        return self.detector.detect(captured)

    def read(self):
        captured = self.read_image()
        return self.detect(captured) if captured is not None else None

    def close(self):
        if self.camera is not None:
            self.camera.close()
            self.camera = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def validate_vision(config, *, mode="observe"):
    """Check camera settings before opening peripherals. Capture has no detector dependency."""
    if mode not in {"capture", "observe", "offline", "align", "rehearse", "match"}:
        raise ValueError(f"unknown vision mode {mode!r}")
    if not isinstance(config, dict):
        raise ValueError("vision must be a JSON object")
    cfg = dict(config)
    backend = cfg.get("backend", "lab")
    if mode == "capture":
        backend = cfg["backend"] = "lab"
        cfg["lab_thresholds"] = {}
        cfg.pop("model", None)
    if backend not in {"lab", "yolo11_seg", "onnx_cpu"}:
        raise ValueError(f"unknown perception backend {backend!r}")
    if mode in {"align", "rehearse", "match"} and backend == "onnx_cpu":
        raise ValueError("onnx_cpu supports only observation and offline evaluation")
    if mode in {"rehearse", "match"} and backend != "yolo11_seg":
        raise ValueError("ground missions require yolo11_seg")
    w = _integer(cfg.get("width", 384), 16, 2560, "width")
    h = _integer(cfg.get("height", 288), 16, 1440, "height")
    if backend != "lab" and (min(w, h) < 32 or w % 32 or h % 32):
        raise ValueError("model input width and height must be multiples of 32")
    _integer(cfg.get("fps", 30), 1, 120, "fps")
    _integer(cfg.get("read_timeout_ms", 80), 1, 1000, "read_timeout_ms")
    if cfg.get("camera_lag_ms") is None:
        if mode in {"align", "match", "rehearse"}:
            raise ValueError("measure camera_lag_ms before movement")
        cfg["camera_lag_ms"] = 0
    _integer(cfg["camera_lag_ms"], 0, 1000, "camera_lag_ms")
    for name in ("exposure_us", "gain"):
        if name in cfg:
            _integer(cfg[name], 1, 1000000, name)
    if "wb_gains" in cfg:
        gains = cfg["wb_gains"]
        if (
            not isinstance(gains, (list, tuple))
            or len(gains) != 4
            or any(
                isinstance(v, bool)
                or not isinstance(v, (int, float))
                or not 0 <= v <= 1
                for v in gains
            )
        ):
            raise ValueError("wb_gains needs four gains in [0,1]")
    thresholds = cfg.get("lab_thresholds", {})
    if not isinstance(thresholds, dict) or set(thresholds) - (
        LABELS if backend == "lab" else set(MATERIALS)
    ):
        raise ValueError("unknown LAB threshold class")
    for value in thresholds.values():
        if not isinstance(value, (list, tuple)):
            raise ValueError("LAB threshold must be a six-element sequence")
        _lab_threshold(value)
    _integer(cfg.get("min_pixels", 12), 1, 1000000, "min_pixels")
    for name, default in (("conf", 0.35), ("iou", 0.45), ("min_lab_fraction", 0.45)):
        _fraction(cfg.get(name, default), name)
    _integer(cfg.get("mask_threshold", 127), 0, 254, "mask_threshold")
    if backend != "lab":
        if not cfg.get("model"):
            raise ValueError(f"{backend} needs a model file")
        filename = Path(cfg["model"])
        if backend == "yolo11_seg":
            from .ax_segment import read_mud

            read_mud(filename)
        else:
            from .ax_segment import read_onnx_package

            read_onnx_package(filename, w, h)
    return cfg


def _filtered(network, cfg):
    return YoloDetector(
        network,
        conf=cfg.get("conf", 0.35),
        iou=cfg.get("iou", 0.45),
        min_pixels=cfg.get("min_pixels", 12),
        mask_threshold=cfg.get("mask_threshold", 127),
        thresholds=cfg.get("lab_thresholds", {}),
        min_lab_fraction=cfg.get("min_lab_fraction", 0.45),
    )


def open_detector(config):
    """Return detector and wire colour (rgb/bgr), requiring Maix only for an AX NPU."""
    backend = config.get("backend", "lab")
    w, h = config.get("width", 384), config.get("height", 288)
    if backend == "lab":
        return LabDetector(
            config.get("lab_thresholds", {}), config.get("min_pixels", 12)
        ), "rgb"
    if backend == "onnx_cpu":
        from .ax_segment import OnnxSegment

        return _filtered(OnnxSegment(config["model"], w, h), config), "rgb"
    if backend != "yolo11_seg":
        raise ValueError(f"unknown perception backend {backend!r}")
    from maix import nn

    from .ax_segment import AxSegment, read_mud

    filename = Path(config["model"])
    descriptor = read_mud(filename)
    network = AxSegment(nn.NN(model=str(filename), dual_buff=False), w, h, descriptor)
    return _filtered(network, config), descriptor["extra"]["input_type"]


def open_perception(config, *, mode="observe"):
    """Open one native-size camera in the color order expected by its selected backend."""
    from maix import camera, image

    config = validate_vision(config, mode=mode)
    detector, colour = open_detector(config)
    fmt = image.Format.FMT_BGR888 if colour == "bgr" else image.Format.FMT_RGB888
    w, h = config.get("width", 384), config.get("height", 288)
    fps = _integer(config.get("fps", 30), 1, 120, "fps")
    cam = camera.Camera(w, h, fmt, fps=fps, buff_num=1)
    try:
        if "exposure_us" in config:
            cam.exposure(_integer(config["exposure_us"], 1, 1000000, "exposure_us"))
        if "gain" in config:
            cam.gain(_integer(config["gain"], 1, 1000000, "gain"))
        if "wb_gains" in config:
            gains = config["wb_gains"]
            if len(gains) != 4 or any(
                not isinstance(v, (float, int)) or not 0 <= v <= 1 for v in gains
            ):
                raise ValueError("wb_gains needs R,Gr,Gb,B gains in [0,1]")
            cam.awb_mode(camera.AwbMode.Manual)
            cam.set_wb_gain(gains)
        return LivePerception(
            cam,
            detector,
            bgr=fmt == image.Format.FMT_BGR888,
            camera_lag_ms=config.get("camera_lag_ms", 0),
            read_timeout_ms=config.get("read_timeout_ms", 80),
        )
    except Exception:
        cam.close()
        raise
