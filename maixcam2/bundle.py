"""Build a self-contained Maix app. Optional field profiles include their exact ground and model files."""

import argparse
import json
import subprocess
from hashlib import sha256
from io import StringIO
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

from rescue_vision.ax_segment import read_mud

ROOT = Path(__file__).resolve().parent
PREFIX = "rescue-maixcam2/"


def _field_files(path):
    profile = json.loads(path.read_text(encoding="utf8"))
    mode = profile.get("mode", "match")
    if mode not in ("rehearse", "match"):
        raise ValueError("expected a prepared field profile")
    from rescue_vision.profiles import _match_parts, _vision

    _match_parts(profile, path, _vision(profile, path), mode)
    mud = (path.parent / profile["vision"]["model"]).resolve()
    ground = (path.parent / profile["ground"]).resolve()
    profile["ground"] = f"../ground/{mode}.json"
    return {
        **_model_files(mud, profile, mode),
        f"ground/{mode}.json": ground.read_bytes(),
    }


def _model_files(mud, profile, mode):
    descriptor = read_mud(mud)
    files = {}
    for key in ("model_npu", "model_vnpu"):
        src = mud.parent / descriptor["basic"][key]
        # The descriptor is rewritten so trained packages never depend on the Mac directory tree.
        name = f"{key}.axmodel"
        files[f"models/{mode}/{name}"] = src.read_bytes()
        descriptor["basic"][key] = name
    contents = StringIO()
    descriptor.write(contents)
    files[f"models/{mode}/rescue.mud"] = contents.getvalue().encode()
    profile["vision"]["model"] = f"../models/{mode}/rescue.mud"
    files[f"config/{mode}.json"] = (
        json.dumps(profile, ensure_ascii=False, indent=2) + "\n"
    ).encode()
    return files


def build(output, fields=(), *, observe_model=None, image_size=(384, 288)):
    """Add an observation-only trained model before field geometry is available."""
    root = ROOT
    app = [
        root / n for n in ("main.py", "launch.json", "README.md", "config/bench.json")
    ]
    for name, pattern in (
        ("rescue_vision", "*.py"),
        ("docs", "*.md"),
        ("assets", "*.html"),
        ("training", "*.py"),
        ("training", "requirements.txt"),
        ("config", "*.template.json"),
        ("examples/replay", "*.py"),
    ):
        app.extend(sorted((root / name).glob(pattern)))
    sdk = sorted((root.parent / "firmware/cboard/host").glob("*.py"))
    if not any(p.name == "delivery.py" for p in sdk):
        raise ValueError("matching C-board SDK missing")
    files = {str(p.relative_to(root)): p.read_bytes() for p in app}
    files.update({"rescue_cboard/" + p.name: p.read_bytes() for p in sdk})
    license_file = root.parent / "LICENSE"
    if license_file.is_file():
        files["LICENSE"] = license_file.read_bytes()
    if observe_model is not None:
        from rescue_vision.perception import validate_vision

        w, h = image_size
        vision = {
            "backend": "yolo11_seg",
            "model": str(observe_model),
            "width": w,
            "height": h,
            "fps": 30,
            "camera_lag_ms": None,
        }
        validate_vision(vision, mode="observe")
        files.update(
            _model_files(
                observe_model, {"mode": "observe", "vision": vision}, "observe"
            )
        )
    for path in fields:
        bound = _field_files(path)
        if files.keys() & bound.keys():
            raise ValueError("only one prepared profile per operating mode")
        files.update(bound)
    # MaixVision opens a passive preview of the model that travelled with this kit.
    for name in ("observe", "rehearse", "match"):
        config = f"config/{name}.json"
        if config in files:
            launcher = json.loads(files["launch.json"])
            launcher["args"][1] = config
            files["launch.json"] = (json.dumps(launcher, indent=2) + "\n").encode()
            break
    rev = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=root,
        text=True,
        capture_output=True,
        check=False,
    )
    manifest = {
        "format": 1,
        "revision": rev.stdout.strip() if rev.returncode == 0 else None,
        "sha256": {k: sha256(v).hexdigest() for k, v in sorted(files.items())},
    }
    files["release.json"] = (json.dumps(manifest, indent=2) + "\n").encode()
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("xb") as stream:
        try:
            with ZipFile(stream, "w") as bundle:
                for name, content in sorted(files.items()):
                    item = ZipInfo(PREFIX + name)
                    item.create_system = 3
                    item.external_attr = 0o100644 << 16
                    item.compress_type = ZIP_DEFLATED
                    bundle.writestr(item, content)
        except BaseException:
            output.unlink()
            raise
    return output


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument(
        "--field",
        action="append",
        type=Path,
        default=[],
        help="prepared rehearse or match profile with local artifacts",
    )
    p.add_argument(
        "--observe-model",
        type=Path,
        help="add a MUD and both AX binaries for passive NPU testing",
    )
    p.add_argument(
        "--input-size",
        type=int,
        nargs=2,
        default=(384, 288),
        metavar=("WIDTH", "HEIGHT"),
        help="native frame dimensions of the observation-only model",
    )
    a = p.parse_args()
    print(
        build(a.output, a.field, observe_model=a.observe_model, image_size=a.input_size)
    )
