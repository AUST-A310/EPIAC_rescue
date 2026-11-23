"""Calibrate/inspect the same colour segmentation used by MaixCAM2, using real captured images."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .perception import LABELS, calibrate_lab, lab_masks, mask_detections, paint_overlay
from .types import Scene


def _rgb(path):
    import cv2

    bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError(f"could not read {path}")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def _write(path, array):
    import cv2

    if not cv2.imwrite(str(path), array):
        raise OSError(f"could not write {path}")


def _binary_mask(path):
    import cv2
    import numpy as np

    if not path.is_file():
        raise ValueError(
            f"missing binary mask {path}; an explicitly labelled empty frame needs a black PNG"
        )
    mask = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if (
        mask is None
        or mask.ndim != 2
        or mask.dtype != np.uint8
        or not np.all((mask == 0) | (mask == 255))
    ):
        raise ValueError(
            f"{path} must be an 8-bit single-channel PNG using only 0 and 255"
        )
    return mask != 0


def evaluate_masks(predictions, truth, labels):
    """Compare a saved preview with human-labelled binary masks; no score for absent denominators."""
    import numpy as np

    if predictions.resolve() == truth.resolve():
        raise ValueError("use a separate human-annotated truth directory")
    scenes = sorted(
        p.name[: -len("-overlay.png")] for p in predictions.glob("*-overlay.png")
    )
    if (
        not scenes
        or not labels
        or len(set(labels)) != len(labels)
        or set(labels) - LABELS
    ):
        raise ValueError(
            "supply a populated preview directory and distinct known labels"
        )
    report = {}
    for label in labels:
        tp = fp = fn = 0
        missed_frames, false_positive_empty_frames = [], []
        for stem in scenes:
            filename = f"{stem}-{label}.png"
            predicted = _binary_mask(predictions / filename)
            actual = _binary_mask(truth / filename)
            if predicted.shape != actual.shape:
                raise ValueError(f"{filename}: prediction and annotation shapes differ")
            overlap = int(np.count_nonzero(predicted & actual))
            positives, marked = int(actual.sum()), int(predicted.sum())
            tp += overlap
            fp += marked - overlap
            fn += positives - overlap
            if positives and not overlap:
                missed_frames.append(stem)
            if marked and not positives:
                false_positive_empty_frames.append(stem)
        report[label] = {
            "frames": len(scenes),
            "tp_pixels": tp,
            "fp_pixels": fp,
            "fn_pixels": fn,
            "iou": tp / (tp + fp + fn) if tp + fp + fn else None,
            "precision": tp / (tp + fp) if tp + fp else None,
            "recall": tp / (tp + fn) if tp + fn else None,
            "missed_frames": missed_frames,
            "false_positive_empty_frames": false_positive_empty_frames,
        }
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_subparsers(dest="command", required=True)
    sample = action.add_parser(
        "sample", help="estimate six LAB bounds from the same ROI in one or more images"
    )
    sample.add_argument("--label", choices=sorted(LABELS), required=True)
    sample.add_argument(
        "--roi", type=int, nargs=4, metavar=("X", "Y", "W", "H"), required=True
    )
    sample.add_argument("images", nargs="+", type=Path)
    preview = action.add_parser(
        "preview", help="save colour masks, outline overlays and offline JSONL"
    )
    preview.add_argument(
        "--thresholds",
        required=True,
        type=Path,
        help="JSON mapping label to six LAB bounds",
    )
    preview.add_argument(
        "--output", required=True, type=Path, help="new output directory"
    )
    preview.add_argument("--min-pixels", type=int, default=12)
    preview.add_argument("images", nargs="+", type=Path)
    evaluate = action.add_parser(
        "evaluate", help="compare labelled 0/255 PNG masks to a colour preview"
    )
    evaluate.add_argument("--predictions", type=Path, required=True)
    evaluate.add_argument("--truth", type=Path, required=True)
    evaluate.add_argument("--labels", choices=sorted(LABELS), nargs="+", required=True)
    args = parser.parse_args(argv)
    if args.command == "sample":
        bounds = calibrate_lab((_rgb(path) for path in args.images), args.roi)
        print(json.dumps({args.label: bounds}, ensure_ascii=False))
        return
    if args.command == "evaluate":
        report = evaluate_masks(args.predictions, args.truth, args.labels)
        print(json.dumps(report, indent=2, ensure_ascii=False))
        return
    import cv2

    thresholds = json.loads(args.thresholds.read_text(encoding="utf-8"))
    if args.min_pixels < 1 or not thresholds:
        parser.error("preview needs at least one class and a positive minimum area")
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / "scenes.jsonl").open("x", encoding="utf-8") as scenes:
        for idx, path in enumerate(args.images):
            rgb = _rgb(path)
            height, width = rgb.shape[:2]
            prefix = f"{idx:04d}-{path.stem}"
            detections = []
            for name, mask in lab_masks(rgb, thresholds).items():
                _write(args.output / f"{prefix}-{name}.png", mask)
                detections.extend(
                    mask_detections(
                        name,
                        1.0,
                        mask,
                        (0, 0),
                        (width, height),
                        precise=False,
                        single_instance=False,
                        min_pixels=args.min_pixels,
                    )
                )
            overlay = cv2.cvtColor(paint_overlay(rgb, detections), cv2.COLOR_RGB2BGR)
            _write(args.output / f"{prefix}-overlay.png", overlay)
            # Saved pictures carry no trustworthy Maix monotonic exposure time; always offline.
            scene = Scene(idx, 0, width, height, tuple(detections))
            scenes.write(json.dumps(scene.as_dict(), separators=(",", ":")) + "\n")


if __name__ == "__main__":
    main()
