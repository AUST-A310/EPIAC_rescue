"""Score held-out, session-grouped polygons against individual PT and deployed masks."""

import argparse
import json
from hashlib import sha256
from pathlib import Path

import cv2
import numpy as np
from dataset import CLASSES, check_image, read_polygons


def truth_masks(path, width, height):
    read_polygons(path)
    masks = []
    for line in path.read_text().splitlines():
        if line.strip():
            cls, *xy = line.split()
            points = np.asarray(xy, float).reshape(-1, 2) * [width, height]
            points = np.clip(np.rint(points), [0, 0], [width - 1, height - 1]).astype(
                np.int32
            )
            mask = cv2.fillPoly(np.zeros((height, width), np.uint8), [points], 1)
            masks.append((CLASSES[int(cls)], mask.astype(bool)))
    return masks


def load_predictions(folder, row, width, height):
    result = []
    if row["size"] != [width, height]:
        raise ValueError("recorded mask dimensions differ from the native image")
    for rec in row["instances"]:
        x, y, w, h = rec["xywh"]
        if (
            any(type(v) != int for v in (x, y, w, h))
            or min(x, y) < 0
            or min(w, h) < 1
            or x + w > width
            or y + h > height
        ):
            raise ValueError("invalid prediction rectangle")
        name = rec["mask"]
        if not isinstance(name, str) or Path(name).name != name:
            raise ValueError("prediction mask must reference a sibling file")
        local = cv2.imread(str(folder / name), cv2.IMREAD_GRAYSCALE)
        if local is None or local.shape != (h, w):
            raise ValueError(f"missing or misaligned saved mask {name}")
        if rec["label"] not in CLASSES or not 0 <= rec["score"] <= 1:
            raise ValueError("invalid predicted label or score")
        mask = np.zeros((height, width), dtype=bool)
        mask[y : y + h, x : x + w] = local != 0
        result.append((rec["label"], float(rec["score"]), mask))
    return result


def score_frame(truth, predicted, threshold):
    """Within each class, match descending-confidence predictions once to the best unused truth."""
    scores = {}
    for label in CLASSES:
        refs = [m for name, m in truth if name == label]
        all_pred = [(p, m) for name, p, m in predicted if name == label]
        # Ultralytics excludes empty masks before returning an instance. Keep the same
        # count for AX; record its empty raw candidates separately for review.
        pred = sorted(((p, m) for p, m in all_pred if m.any()), key=lambda a: -a[0])
        used, overlaps = set(), []
        merges = 0
        for _, mask in pred:
            intersections = [np.count_nonzero(mask & ref) for ref in refs]
            # Count predictions covering at least half each of two separate annotated instances.
            if (
                sum(
                    2 * n >= max(1, np.count_nonzero(r))
                    for n, r in zip(intersections, refs)
                )
                >= 2
            ):
                merges += 1
            candidates = [
                (n / max(1, np.count_nonzero(mask | refs[i])), i)
                for i, n in enumerate(intersections)
                if i not in used
            ]
            if candidates:
                best, i = max(candidates)
                if best >= threshold:
                    used.add(i)
                    overlaps.append(best)
        scores[label] = {
            "tp": len(used),
            "fp": len(pred) - len(used),
            "fn": len(refs) - len(used),
            "matched_iou_sum": sum(overlaps),
            "merged_predictions": merges,
            "empty_raw_masks": len(all_pred) - len(pred),
        }
    danger = [m for name, m in truth if name == "hazard"]
    free = [m for name, _, m in predicted if name == "free"]
    overlap = (
        sum(int(np.count_nonzero(mask & np.logical_or.reduce(free))) for mask in danger)
        if free
        else 0
    )
    return {
        "classes": scores,
        "hazard_pixels": sum(int(np.count_nonzero(m)) for m in danger),
        "hazard_pixels_predicted_free": overlap,
    }


def summarize(rows, *, captures_raw=True):
    result = {}
    for label in CLASSES:
        sums = {
            k: sum(row["classes"][label][k] for row in rows)
            for k in (
                "tp",
                "fp",
                "fn",
                "matched_iou_sum",
                "merged_predictions",
                "empty_raw_masks",
            )
        }
        tp, fp, fn = (sums[k] for k in ("tp", "fp", "fn"))
        iou = sums.pop("matched_iou_sum")
        if not captures_raw:
            sums["empty_raw_masks"] = (
                None  # Ultralytics.predict has already discarded these candidates.
            )
        result[label] = {
            **sums,
            "precision": tp / (tp + fp) if tp + fp else None,
            "recall": tp / (tp + fn) if tp + fn else None,
            "mean_matched_iou": iou / tp if tp else None,
        }
    return {
        "frames": len(rows),
        "classes": result,
        "hazard_pixels": sum(r["hazard_pixels"] for r in rows),
        "hazard_pixels_predicted_free": sum(
            r["hazard_pixels_predicted_free"] for r in rows
        ),
    }


def pt_predictions(model, path, width, height, conf, iou):
    if tuple(model.names[i] for i in range(len(model.names))) != CLASSES:
        raise ValueError("PT class order differs from the dataset")
    result = model.predict(
        str(path),
        imgsz=(height, width),
        retina_masks=True,
        verbose=False,
        conf=conf,
        iou=iou,
        device="cpu",
    )[0]
    if len(result.boxes) == 0:
        return []
    masks = result.masks.data.cpu().numpy()
    if masks.shape != (len(result.boxes), height, width):
        raise ValueError("PT masks are not native-sized per-instance masks")
    return [
        (CLASSES[int(cid)], float(score), mask.astype(bool))
        for cid, score, mask in zip(
            result.boxes.cls.cpu().numpy(), result.boxes.conf.cpu().numpy(), masks
        )
    ]


def evaluate(dataset, folder, *, threshold=0.5, weights=None, conf=None, iou=None):
    """Require exactly the held-out manifest, matching source checksum and one backend per report."""
    if not 0 < threshold <= 1:
        raise ValueError("mask IoU threshold must be in (0,1]")
    split = json.loads((dataset / "split-report.json").read_text())["test"]
    width, height = split["native_size"]
    reference = {(r["session"], r["image"]): r["sha256"] for r in split["frames"]}
    rows = [
        json.loads(line)
        for line in (folder / "instances.jsonl").read_text().splitlines()
    ]
    by_frame = {(r["session"], r["image"]): r for r in rows}
    if not by_frame or len(by_frame) != len(rows) or set(by_frame) != set(reference):
        raise ValueError(
            "expected exactly one inference record for every held-out session image"
        )
    backends = {r["backend"] for r in rows}
    if len(backends) != 1 or not backends <= {"yolo11_seg", "onnx_cpu"}:
        raise ValueError("each paired report needs a single known backend")
    backend = next(iter(backends))
    metadata = rows[0]["inference"]
    if any(r["inference"] != metadata for r in rows):
        raise ValueError(
            "predictions from different models or thresholds cannot be pooled"
        )
    if (conf is not None and conf != metadata["conf"]) or (
        iou is not None and iou != metadata["iou"]
    ):
        raise ValueError(
            "PT confidence and NMS IoU must match the saved prediction profile"
        )
    conf, iou = metadata["conf"], metadata["iou"]
    model = None
    if weights and metadata["mask_threshold"] != 127:
        raise ValueError("paired PT masks require a board mask_threshold of 127")
    pt_digest = None
    if weights:
        pt_digest = sha256(weights.read_bytes()).hexdigest()
        if not metadata.get("source_pt_sha256"):
            raise ValueError(
                "model has no source PT fingerprint; omit --weights for standalone scoring"
            )
        if pt_digest != metadata["source_pt_sha256"]:
            raise ValueError("supplied PT differs from the deployed model source")
        from ultralytics import YOLO

        model = YOLO(str(weights))
    grouped = {backend: {}}
    if model is not None:
        grouped["pt"] = {}
    cases = {engine: [] for engine in grouped}
    for (session, filename), expected in sorted(reference.items()):
        path = dataset / "images" / "test" / session / filename
        row = by_frame[(session, filename)]
        if (
            row["sha256"] != expected
            or sha256(path.read_bytes()).hexdigest() != expected
        ):
            raise ValueError(
                f"{session}/{filename}: expected identical encoded input images"
            )
        check_image(path, (width, height))
        annotation = dataset / "labels" / "test" / session / (path.stem + ".txt")
        truth = truth_masks(annotation, width, height)
        sources = {backend: load_predictions(folder, row, width, height)}
        if model is not None:
            sources["pt"] = pt_predictions(model, path, width, height, conf, iou)
        for engine, preds in sources.items():
            frame = score_frame(truth, preds, threshold)
            grouped[engine].setdefault(session, []).append(frame)
            errors = {
                label: {
                    key: counts[key]
                    for key in ("fp", "fn", "merged_predictions", "empty_raw_masks")
                    if counts[key]
                }
                for label, counts in frame["classes"].items()
                if any(
                    counts[k]
                    for k in ("fp", "fn", "merged_predictions", "empty_raw_masks")
                )
            }
            if errors or frame["hazard_pixels_predicted_free"]:
                cases[engine].append(
                    {
                        "session": session,
                        "image": filename,
                        "errors": errors,
                        "hazard_pixels_predicted_free": frame[
                            "hazard_pixels_predicted_free"
                        ],
                    }
                )
    return {
        "mask_match_iou": threshold,
        "inference": metadata,
        "pt_sha256": pt_digest,
        "pt_conf": conf,
        "pt_nms_iou": iou,
        "results": {
            engine: {
                "overall": summarize(
                    [r for grp in groups.values() for r in grp],
                    captures_raw=engine != "pt",
                ),
                "sessions": {
                    key: summarize(value, captures_raw=engine != "pt")
                    for key, value in groups.items()
                },
                "review_frames": cases[engine],
            }
            for engine, groups in grouped.items()
        },
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("prepared_dataset", type=Path)
    p.add_argument("predictions", type=Path)
    p.add_argument(
        "--weights", type=Path, help="also evaluate the original PT on identical images"
    )
    p.add_argument("--mask-iou", type=float, default=0.5)
    p.add_argument("--conf", type=float, help="PT confidence; match board profile")
    p.add_argument("--iou", type=float, help="PT NMS IoU; match board profile")
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    report = evaluate(
        a.prepared_dataset,
        a.predictions,
        threshold=a.mask_iou,
        weights=a.weights,
        conf=a.conf,
        iou=a.iou,
    )
    with a.output.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
