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
    fingerprint = profile.get("runtime", {}).get("expected_profile_sha256")
    if (
        not isinstance(fingerprint, str)
        or len(fingerprint) != 64
        or any(x not in "0123456789abcdef" for x in fingerprint)
    ):
        raise ValueError("prepare-field must bind the measured C-board identity first")
    mud = (path.parent / profile["vision"]["model"]).resolve()
    ground = (path.parent / profile["ground"]).resolve()
    descriptor = read_mud(mud)
    files = {f"ground/{mode}.json": ground.read_bytes()}
    for key in ("model_npu", "model_vnpu"):
        src = mud.parent / descriptor["basic"][key]
        # The descriptor is rewritten so trained packages never depend on the Mac directory tree.
        name = f"{key}.axmodel"
        files[f"models/{mode}/{name}"] = src.read_bytes()
        descriptor["basic"][key] = name
    contents = StringIO()
    descriptor.write(contents)
    files[f"models/{mode}/rescue.mud"] = contents.getvalue().encode()
    profile["ground"] = f"../ground/{mode}.json"
    profile["vision"]["model"] = f"../models/{mode}/rescue.mud"
    files[f"config/{mode}.json"] = (
        json.dumps(profile, ensure_ascii=False, indent=2) + "\n"
    ).encode()
    return files


def build(output, fields=()):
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
    for path in fields:
        bound = _field_files(path)
        if files.keys() & bound.keys():
            raise ValueError("only one prepared profile per operating mode")
        files.update(bound)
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
    a = p.parse_args()
    print(build(a.output, a.field))
