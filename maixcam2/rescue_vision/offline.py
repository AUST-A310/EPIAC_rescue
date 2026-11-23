"""Run the deployed AX model against saved native-size images on MaixCAM2, without camera or UART."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from .perception import CapturedImage, open_detector, paint_overlay


def evaluate_images(vision, images, destination):
    """Save per-class raw mask unions and the corresponding post-filtered Scene for each still image."""
    import cv2
    from maix import image

    if vision.get("backend") != "yolo11_seg":
        raise ValueError(
            "saved-image NPU evaluation needs the yolo11_seg model profile"
        )
    detector, fmt = open_detector(vision)
    destination.mkdir(parents=True, exist_ok=False)
    with (destination / "scenes.jsonl").open("x", encoding="utf-8") as log:
        for idx, path in enumerate(images):
            native = image.load(str(path), format=fmt)
            if native is None:
                raise ValueError(f"could not decode {path}")
            frame = CapturedImage(idx, 0, native, fmt == image.Format.FMT_BGR888)
            masks = {}
            scene = detector.detect(frame, pixel_masks=masks)
            stem = f"{idx:04d}-{path.stem}"
            rgb = paint_overlay(frame.rgb(), scene.detections)
            files = [(f"{stem}-{name}.png", pixels) for name, pixels in masks.items()]
            files.append((f"{stem}-overlay.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)))
            for filename, pixels in files:
                if not cv2.imwrite(str(destination / filename), pixels):
                    raise OSError(f"could not write {filename}")
            log.write(
                json.dumps(scene.as_dict(), ensure_ascii=False, allow_nan=False) + "\n"
            )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", type=Path)
    parser.add_argument("output", type=Path, help="new output directory")
    parser.add_argument("images", type=Path, nargs="+")
    args = parser.parse_args(argv)
    vision = dict(json.loads(args.profile.read_text(encoding="utf-8"))["vision"])
    if "model" in vision:
        vision["model"] = str((args.profile.parent / vision["model"]).resolve())
    evaluate_images(vision, args.images, args.output)


if __name__ == "__main__":
    main()
