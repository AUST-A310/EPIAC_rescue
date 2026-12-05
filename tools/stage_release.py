"""Build the app and board bring-up images from one exact Git checkout."""

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from hashlib import sha256
from pathlib import Path


def build(repo, destination):
    if destination.exists():
        raise FileExistsError(destination)
    repo = repo.resolve()
    destination = destination.resolve()
    board = repo / "firmware/cboard"
    revision = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], text=True, cwd=repo
    ).strip()
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        tmp = Path(tmp)
        assets = tmp / "assets"
        assets.mkdir()
        license_file = repo / "LICENSE"
        if license_file.is_file():
            shutil.copyfile(license_file, assets / "LICENSE")
        subprocess.run(
            [
                sys.executable,
                str(repo / "maixcam2/bundle.py"),
                str(assets / "rescue-maixcam2.zip"),
            ],
            check=True,
        )
        firmware = {}
        profiles = [
            ("diagnostic", None, "locked diagnostics"),
            ("tb6612_raised", "tb6612_raised.h", "raised wheels, legacy harness"),
        ]
        for name, purpose in (
            ("tb6612_compact_raised", "raised wheels, compact harness"),
            ("tb6612_compact_servo", "SPT5425LV only, compact harness"),
        ):
            header = name + ".h"
            if (board / "profiles" / header).is_file():
                profiles.append((name, header, purpose))
        for name, header, purpose in profiles:
            build_dir = tmp / name
            args = [
                "cmake",
                "-S",
                str(board),
                "-B",
                str(build_dir),
                "-DCMAKE_BUILD_TYPE=Release",
                "-DCMAKE_TOOLCHAIN_FILE=" + str(board / "cmake/arm-gcc.cmake"),
            ]
            if header:
                args += ["-DRESCUE_PROFILE=" + str(board / "profiles" / header)]
            subprocess.run(args, check=True)
            subprocess.run(
                ["cmake", "--build", str(build_dir), "--parallel", "3"], check=True
            )
            for ext in ("bin", "hex", "elf"):
                shutil.copyfile(
                    build_dir / ("rescue." + ext), assets / (name + "." + ext)
                )
            firmware[name] = {
                "purpose": purpose,
                "profile": header,
                "sha256": sha256((assets / (name + ".bin")).read_bytes()).hexdigest(),
            }
        (assets / "manifest.json").write_text(
            json.dumps({"revision": revision, "firmware": firmware}, indent=2) + "\n"
        )
        (assets / "SHA256SUMS").write_text(
            "".join(
                sha256(p.read_bytes()).hexdigest() + "  " + p.name + "\n"
                for p in sorted(assets.iterdir())
            )
        )
        assets.rename(destination)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("repo", type=Path)
    p.add_argument("destination", type=Path)
    a = p.parse_args()
    build(a.repo, a.destination)
