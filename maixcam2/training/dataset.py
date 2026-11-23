"""Build an Ultralytics segmentation dataset from whole, explicitly assigned recording sessions."""

import argparse
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import shutil
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rescue_vision.types import LABELS

CLASSES = LABELS[
    :-1
]  # Unknown is the runtime fallback, not a required annotated class.


def read_polygons(path):
    labels = []
    for number, line in enumerate(path.read_text().splitlines(), 1):
        cols = line.split()
        if not cols:
            continue
        cls = int(cols[0])
        values = [float(v) for v in cols[1:]]
        points = list(zip(values[::2], values[1::2]))
        area2 = sum(
            x * p[1] - y * p[0] for (x, y), p in zip(points, points[1:] + points[:1])
        )
        if (
            not 0 <= cls < len(CLASSES)
            or len(values) % 2
            or len(set(points)) < 3
            or not all(math.isfinite(v) and 0 <= v <= 1 for v in values)
            or abs(area2) < 1e-10
        ):
            raise ValueError(
                f"{path}:{number}: expected class and normalized polygon (u,v) pairs"
            )
        labels.append(cls)
    return labels


def prepare(root, splits, output):
    root, output = Path(root).resolve(), Path(output).resolve()
    if output.exists():
        raise FileExistsError(f"choose a new output directory: {output}")
    if set(splits) != {"train", "val", "test"} or any(
        not isinstance(v, list) or not v for v in splits.values()
    ):
        raise ValueError(
            "each of train, val, test needs a nonempty list of session names"
        )
    sessions = [n for v in splits.values() for n in v]
    if any(
        not isinstance(s, str) or s in ("", ".", "..") or Path(s).name != s
        for s in sessions
    ):
        raise ValueError("invalid session name")
    if len(sessions) != len(set(sessions)):
        raise ValueError("each session belongs to exactly one split")
    output.parent.mkdir(parents=True, exist_ok=True)
    report, seen = {}, {}
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        out = Path(tmp) / "dataset"
        for split, names in splits.items():
            images, labels = out / "images" / split, out / "labels" / split
            images.mkdir(parents=True)
            labels.mkdir(parents=True)
            counts, files = Counter(), 0
            for session in names:
                src = root / session
                inputs = sorted(
                    p
                    for p in (src / "images").iterdir()
                    if p.suffix.lower() in {".jpeg", ".jpg", ".png"}
                )
                if not inputs:
                    raise ValueError(f"no images in session {session}")
                if len(inputs) != len({p.stem for p in inputs}):
                    raise ValueError(f"duplicate image stem in {session}")
                (images / session).mkdir()
                (labels / session).mkdir()
                for image in inputs:
                    ann = src / "labels" / (image.stem + ".txt")
                    if not ann.is_file():
                        raise ValueError(
                            f"missing annotation {ann}; use an empty file for a verified negative"
                        )
                    counts.update(read_polygons(ann))
                    files += 1
                    digest = sha256(image.read_bytes()).hexdigest()
                    if seen.setdefault(digest, split) != split:
                        raise ValueError(
                            f"identical image leaked across splits: {image}"
                        )
                    shutil.copyfile(image, images / session / image.name)
                    shutil.copyfile(ann, labels / session / ann.name)
            report[split] = {
                "sessions": names,
                "images": files,
                "instances": {c: counts[i] for i, c in enumerate(CLASSES)},
            }
        # JSON string/list literals are valid YAML; keep paths usable with non-ASCII and spaces.
        (out / "dataset.yaml").write_text(
            "path: "
            + json.dumps(str(output))
            + "\ntrain: images/train\nval: images/val\ntest: images/test\nnames: "
            + json.dumps(CLASSES)
            + "\n"
        )
        (out / "split-report.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2) + "\n"
        )
        out.rename(output)
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("sessions", type=Path)
    p.add_argument("split_json", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    print(
        json.dumps(
            prepare(
                args.sessions, json.loads(args.split_json.read_text()), args.output
            ),
            indent=2,
        )
    )
