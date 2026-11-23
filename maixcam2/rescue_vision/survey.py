"""Ground survey editor and calibration evidence. All image coordinates refer to the saved original."""

import json
import os
import tempfile
from base64 import b64encode
from hashlib import sha256
from math import hypot
from pathlib import Path

from .geometry import fit_ground
from .profiles import _json


def point_editor(args):
    import cv2

    image = cv2.imread(str(args.image))
    if image is None or args.image.suffix.lower() not in (".jpg", ".jpeg", ".png"):
        raise ValueError("select an original JPEG or PNG calibration frame")
    h, w = image.shape[:2]
    mime = "image/png" if args.image.suffix.lower() == ".png" else "image/jpeg"
    payload = {
        "src": "data:"
        + mime
        + ";base64,"
        + b64encode(args.image.read_bytes()).decode(),
        "image_sha256": sha256(args.image.read_bytes()).hexdigest(),
        "image_size": [w, h],
    }
    page = (
        Path(__file__).resolve().parents[1] / "assets" / "ground-editor.html"
    ).read_text()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf8") as fp:
        fp.write(page.replace("/*IMAGE_DATA*/", json.dumps(payload)))
    print(args.output)


def fit_and_report(points, destination, *, report_dir=None, image_path=None):
    data = _json(points)
    model = fit_ground(data)
    ground = model.as_dict()
    for key in ("mount_id", "image_sha256"):
        if data.get(key):
            ground[key] = data[key]
    if destination.exists() or (report_dir is not None and report_dir.exists()):
        raise FileExistsError("select new output paths for the calibration and report")
    annotations = data.get("check_regions")
    if annotations is not None and (
        len(annotations) != len(data["check"])
        or any(a not in ("near", "center", "gate") for a in annotations)
    ):
        raise ValueError(
            "check_regions must identify each check point as near, center or gate"
        )
    rows = []
    overlay = None
    if image_path is not None:
        import cv2

        overlay = cv2.imread(str(image_path))
        if overlay is None or tuple(overlay.shape[1::-1]) != model.image_size:
            raise ValueError("original image does not match calibration resolution")
        if (
            data.get("image_sha256")
            and sha256(image_path.read_bytes()).hexdigest() != data["image_sha256"]
        ):
            raise ValueError("original image differs from the clicked frame")
    for kind in ("fit", "check"):
        for i, (u, v, x, y) in enumerate(data[kind], start=1):
            xx, yy = model((u, v))
            mm = 1000 * hypot(x - xx, y - yy)
            region = annotations[i - 1] if kind == "check" and annotations else None
            rows.append(
                {
                    "role": kind,
                    "index": i,
                    "region": region,
                    "pixel": [u, v],
                    "survey_m": [x, y],
                    "projected_m": [xx, yy],
                    "residual_mm": mm,
                }
            )
            if overlay is not None:
                xy = int(u), int(v)
                color = (0, 220, 0) if kind == "fit" else (20, 175, 255)
                cv2.drawMarker(overlay, xy, color, cv2.MARKER_CROSS, 8)
                cv2.putText(
                    overlay,
                    f"{kind[0]}{i}:{mm:.1f}",
                    xy,
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.35,
                    color,
                    1,
                )
    coverage = {
        r: [row["residual_mm"] for row in rows if row["region"] == r]
        for r in ("near", "center", "gate")
    }
    report = {
        "mount_id": ground.get("mount_id"),
        "image_size": model.image_size,
        "check_max_mm": 1000 * model.validation_max_error_m,
        "check_rms_mm": 1000 * model.validation_rms_m,
        "regions": {
            k: {"n": len(v), "max_mm": max(v) if v else None}
            for k, v in coverage.items()
        },
        "points": rows,
    }
    ground["check_regions"] = {k: len(v) for k, v in coverage.items()}
    if report_dir is not None:
        report_dir.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=report_dir.parent) as tmp:
            package = Path(tmp) / "report"
            package.mkdir()
            (package / "residuals.json").write_text(
                json.dumps(report, ensure_ascii=False, indent=2) + "\n"
            )
            if overlay is not None and not cv2.imwrite(
                str(package / "points.png"), overlay
            ):
                raise OSError("cannot save calibration overlay")
            os.rename(package, report_dir)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("x", encoding="utf8") as fp:
        json.dump(ground, fp, indent=2)
    return report


def prepare_field(args):
    """Assemble user measurements, surveyed ground, actual board identity and installed model."""
    from .profiles import _match_parts, _vision

    cfg = _json(args.measurements)
    manifest = _json(args.board)
    mode = cfg["mode"]
    if manifest.get("mode") != {"rehearse": "rehearsal", "match": "match"}.get(
        mode, False
    ):
        raise ValueError("firmware manifest purpose differs from requested field mode")
    ground = _json(args.ground)
    if not ground.get("mount_id") or ground["mount_id"] != cfg["vision"].get(
        "mount_id"
    ):
        raise ValueError(
            "use the same surveyed camera mount ID on the ground map and measured profile"
        )
    if not all(
        ground.get("check_regions", {}).get(r, 0) > 0
        for r in ("near", "center", "gate")
    ):
        raise ValueError(
            "measure independent checkpoints at the nose, central array and gate"
        )
    cfg["runtime"]["expected_profile_sha256"] = manifest["profile_sha256"]
    cfg["ground"] = os.path.relpath(args.ground.resolve(), args.output.parent.resolve())
    cfg["vision"]["model"] = os.path.relpath(
        args.model.resolve(), args.output.parent.resolve()
    )
    _match_parts(cfg, args.output, _vision(cfg, args.output), mode)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf8") as f:
        json.dump(cfg, f, ensure_ascii=False, indent=2)
    print(args.output)
