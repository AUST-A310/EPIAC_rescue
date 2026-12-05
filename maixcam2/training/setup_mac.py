"""Create the per-user training venv and isolated AXERA Pulsar2 VM on Apple Silicon macOS."""

import platform
import subprocess
import sys
import tempfile
from hashlib import sha256
from pathlib import Path

from mac_pipeline import IMAGE, LIMA, USER_TOOLS, lima_env, run

LIMA_URL = "https://github.com/lima-vm/lima/releases/download/v2.3.0/lima-2.3.0-Darwin-arm64.tar.gz"
LIMA_SHA = "b7af444bd8f91d3c307477e562f2cf3bd7595d62b9429185e4fa841563578cfc"
AX_URL = "https://huggingface.co/AXERA-TECH/Pulsar2/resolve/main/6.0/ax_pulsar2_6.0.tar.gz?download=true"
AX_SHA = "72caba98559a82d0e9a1a13116572f8e7402e4c7609c6a179e47862bdb640ec9"


def fetch(url, final, expected):
    partial = final.with_suffix(final.suffix + ".partial")
    if not final.is_file():
        run(
            [
                "curl",
                "--location",
                "--fail",
                "--retry",
                "3",
                "--retry-all-errors",
                "--continue-at",
                "-",
                "--output",
                partial,
                url,
            ]
        )
    path = final if final.exists() else partial
    digest = sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    if digest.hexdigest() != expected:
        raise ValueError(f"wrong SHA-256 for {path}; inspect this file before retrying")
    if path == partial:
        partial.rename(final)
    return final


def main():
    if (
        platform.system() != "Darwin"
        or platform.machine() != "arm64"
        or sys.version_info[:2] != (3, 12)
    ):
        raise SystemExit("run with a native Python 3.12 on an Apple Silicon Mac")
    USER_TOOLS.mkdir(parents=True, exist_ok=True)
    venv = USER_TOOLS / "train-venv"
    python = venv / "bin" / "python"
    if not python.is_file():
        run([sys.executable, "-m", "venv", venv])
    run(
        [
            python,
            "-m",
            "pip",
            "install",
            "-r",
            Path(__file__).with_name("requirements.txt"),
        ]
    )
    cboard = Path(__file__).resolve().parents[2] / "firmware" / "cboard"
    if (cboard / "pyproject.toml").is_file():
        # Build outside the working tree so pip leaves the firmware sources clean.
        import shutil

        with tempfile.TemporaryDirectory() as temp:
            source = Path(temp) / "cboard"
            source.mkdir()
            shutil.copyfile(cboard / "pyproject.toml", source / "pyproject.toml")
            license_file = cboard / "LICENSE"
            if license_file.is_file():
                shutil.copyfile(license_file, source / "LICENSE")
            shutil.copytree(cboard / "host", source / "host")
            run(
                [
                    python,
                    "-m",
                    "pip",
                    "install",
                    "--no-deps",
                    "--no-build-isolation",
                    source,
                ]
            )
    share = USER_TOOLS / "share"
    share.mkdir(exist_ok=True)
    if not LIMA.is_file():
        archive = fetch(
            LIMA_URL, USER_TOOLS / "lima-2.3.0-Darwin-arm64.tar.gz", LIMA_SHA
        )
        destination = LIMA.parents[1]
        with tempfile.TemporaryDirectory(dir=USER_TOOLS) as tmp:
            stage = Path(tmp) / "lima"
            stage.mkdir()
            run(["tar", "-xzf", archive, "-C", stage])
            stage.rename(destination)
    env = lima_env()
    instance = Path(env["LIMA_HOME"]) / "epi-rescue" / "lima.yaml"
    if instance.exists():
        run([LIMA, "start", "--tty=false", "epi-rescue"], env=env)
    else:
        run(
            [
                LIMA,
                "start",
                "--tty=false",
                "--name=epi-rescue",
                "--vm-type=vz",
                "--rosetta",
                "--cpus=4",
                "--memory=6",
                "--disk=40",
                f"--mount-only={share}:w",
                "template:docker",
            ],
            env=env,
        )
    docker = [LIMA, "shell", "--workdir=/tmp", "epi-rescue", "docker"]
    exists = subprocess.run(
        [*docker, "image", "inspect", IMAGE], env=env, check=False, capture_output=True
    )
    if exists.returncode:
        archive = fetch(AX_URL, share / "ax_pulsar2_6.0.tar.gz", AX_SHA)
        run([*docker, "load", "-i", archive], env=env)
    run(
        [
            python,
            Path(__file__).with_name("mac_pipeline.py"),
            "doctor",
            "--runtime",
            "lima",
        ]
    )


if __name__ == "__main__":
    main()
