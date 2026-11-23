"""Evaluate saved native-size images with the board AX NPU or the OpenCV CPU backend."""

from __future__ import annotations

import argparse
import json
import re
from hashlib import sha256
from pathlib import Path

from .perception import CapturedImage, open_detector, paint_overlay, validate_vision


class RGBImage:
    """Packed RGB image interface shared by workstation/offline and board cameras."""

    def __init__(self, rgb):
        self.pixels = rgb

    def width(self):
        return self.pixels.shape[1]

    def height(self):
        return self.pixels.shape[0]

    def to_bytes(self):
        return self.pixels.tobytes()


def _load(path, backend, colour):
    if backend == "yolo11_seg":
        from maix import image

        fmt = image.Format.FMT_BGR888 if colour == "bgr" else image.Format.FMT_RGB888
        native = image.load(str(path), format=fmt)
    else:
        import cv2

        pixels = cv2.imread(str(path), cv2.IMREAD_COLOR)
        native = (
            None
            if pixels is None
            else RGBImage(cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB))
        )
    if native is None:
        raise ValueError(f"could not decode {path}")
    return native


def model_identity(model, backend):
    """Return hashes for the deployed package and verify its source if the exporter recorded one."""
    from .ax_segment import read_mud

    files = [model]
    expected = {}
    if backend == "yolo11_seg":
        descriptor = read_mud(model)
        extra = descriptor["extra"]
        keys = ("source_pt_sha256", "source_onnx_sha256", "npu_sha256", "vnpu_sha256")
        origin = {key: extra[key] for key in keys if key in extra} or None
        for name in ("npu", "vnpu"):
            file = model.parent / descriptor["basic"][f"model_{name}"]
            files.append(file)
            expected[f"{name}_sha256"] = file.name
    else:
        files.extend(model.with_name(name) for name in ("classes.json", "outputs.json"))
        meta = model.with_name("provenance.json")
        keys = ("source_pt_sha256", "source_onnx_sha256")
        origin = None
        if meta.is_file():
            origin = json.loads(meta.read_text())
            if not isinstance(origin, dict):
                raise ValueError("invalid source fingerprint document")
            files.append(meta)
        expected["source_onnx_sha256"] = model.name
    hashes = {file.name: sha256(file.read_bytes()).hexdigest() for file in files}
    if origin is None:
        return hashes, None
    if (
        not isinstance(origin, dict)
        or set(origin) != set(keys)
        or not all(
            isinstance(value, str) and re.fullmatch("[0-9a-f]{64}", value)
            for value in origin.values()
        )
    ):
        raise ValueError("incomplete source fingerprint in deployed model")
    if any(origin[key] != hashes[filename] for key, filename in expected.items()):
        raise ValueError("deployed model data differs from its source fingerprint")
    return hashes, origin["source_pt_sha256"]


def evaluate_images(vision, images, destination, session=None):
    """Save raw per-instance local masks with source identity, class unions and filtered scenes."""
    import cv2

    vision = validate_vision(vision, mode="offline")
    backend = vision.get("backend")
    if backend not in {"yolo11_seg", "onnx_cpu"}:
        raise ValueError("saved-image model evaluation requires yolo11_seg or onnx_cpu")
    detector, colour = open_detector(vision)
    model = Path(vision["model"])
    model_hashes, source_pt = model_identity(model, backend)
    inference = {
        "model_sha256": model_hashes,
        "source_pt_sha256": source_pt,
        "conf": detector.conf,
        "iou": detector.iou,
        "mask_threshold": detector.mask_threshold,
    }
    destination.mkdir(parents=True, exist_ok=False)
    with (
        (destination / "scenes.jsonl").open("x", encoding="utf-8") as log,
        (destination / "instances.jsonl").open("x", encoding="utf-8") as index,
    ):
        for idx, path in enumerate(images):
            native = _load(path, backend, colour)
            frame = CapturedImage(idx, 0, native, colour == "bgr")
            masks, instances = {}, []
            scene = detector.detect(frame, pixel_masks=masks, instance_masks=instances)
            stem = f"{idx:04d}-{path.stem}"
            rgb = paint_overlay(frame.rgb(), scene.detections)
            files = [(f"{stem}-{name}.png", pixels) for name, pixels in masks.items()]
            files.append((f"{stem}-overlay.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)))
            records = []
            for number, obj in enumerate(instances):
                file = f"{stem}-instance-{number:03d}.png"
                files.append((file, obj.seg_mask * 255))
                records.append(
                    {
                        "label": detector.labels[obj.class_id],
                        "score": obj.score,
                        "xywh": [obj.x, obj.y, obj.w, obj.h],
                        "mask": file,
                    }
                )
            for filename, pixels in files:
                if not cv2.imwrite(str(destination / filename), pixels):
                    raise OSError(f"could not write {filename}")
            key = session or (
                path.parent.parent.name
                if path.parent.name == "images"
                else path.parent.name
            )
            row = {
                "session": key,
                "image": path.name,
                "sha256": sha256(path.read_bytes()).hexdigest(),
                "size": [scene.width, scene.height],
                "backend": backend,
                "inference": inference,
                "instances": records,
            }
            index.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
            log.write(
                json.dumps(scene.as_dict(), ensure_ascii=False, allow_nan=False) + "\n"
            )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", type=Path)
    parser.add_argument("output", type=Path, help="new output directory")
    parser.add_argument("images", type=Path, nargs="+")
    parser.add_argument("--session", help="capture session ID for all supplied images")
    args = parser.parse_args(argv)
    vision = dict(json.loads(args.profile.read_text(encoding="utf-8"))["vision"])
    if "model" in vision:
        vision["model"] = str((args.profile.parent / vision["model"]).resolve())
    evaluate_images(vision, args.images, args.output, args.session)


if __name__ == "__main__":
    main()
