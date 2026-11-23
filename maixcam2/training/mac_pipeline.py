"""Mac entry point for grouped YOLO11-seg training, five-output export and dual-mode compilation."""

import argparse
import importlib.metadata
import json
import os
import platform
import shutil
import subprocess
import sys
import tempfile
import uuid
from pathlib import Path

USER_TOOLS = Path.home() / "Library" / "Application Support" / "EPIAC-rescue"
LIMA = USER_TOOLS / "lima-2.3" / "bin" / "limactl"
IMAGE = "pulsar2:6.0"


def run(cmd, **kwargs):
    return subprocess.run([str(arg) for arg in cmd], check=True, **kwargs)


def lima_env():
    env = os.environ.copy()
    env.setdefault("LIMA_HOME", str(Path.home() / ".epi-rescue-lima"))
    return env


def docker_runtime(requested):
    executable = shutil.which("limactl") or (str(LIMA) if LIMA.is_file() else None)
    if requested in ("auto", "lima") and executable:
        result = subprocess.run(
            [executable, "shell", "--workdir=/tmp", "epi-rescue", "docker", "info"],
            capture_output=True,
            check=False,
            env=lima_env(),
            timeout=25,
        )
        if result.returncode == 0:
            return "lima", executable
    if requested in ("auto", "docker") and shutil.which("docker"):
        run(["docker", "info"], stdout=subprocess.DEVNULL, timeout=25)
        return "docker", "docker"
    raise RuntimeError(
        "start the epi-rescue Lima VM or a Docker daemon with linux/amd64 emulation"
    )


def verify_deploy(job, deploy):
    """Inspect the actual compiled graph input and five float outputs before publishing it."""
    import onnx

    from rescue_vision.ax_segment import read_mud, tensor_layout
    from rescue_vision.offline import model_identity

    mud = deploy / "rescue.mud"
    descriptor = read_mud(mud)
    hashes, _ = model_identity(mud, "yolo11_seg")
    if (
        hashes[descriptor["basic"]["model_npu"]]
        == hashes[descriptor["basic"]["model_vnpu"]]
    ):
        raise ValueError("NPU2 and NPU1 outputs must be distinct compiled binaries")
    shape = json.loads((job / "outputs.json").read_text())["stride8"]
    width, height = int(shape[3]) * 8, int(shape[2]) * 8
    classes = len(descriptor["extra"]["labels"].split(","))
    for key in ("model_npu", "model_vnpu"):
        path = deploy / descriptor["basic"][key]
        model = onnx.load(path, load_external_data=False)
        inputs = model.graph.input
        if model.producer_name != "Pulsar2" or len(inputs) != 1:
            raise ValueError(
                f"{path.name}: expected a single input on a compiled Pulsar2 graph"
            )
        inlet = inputs[0].type.tensor_type
        if (
            inputs[0].name != "images"
            or inlet.elem_type != onnx.TensorProto.UINT8
            or [d.dim_value for d in inlet.shape.dim] != [1, height, width, 3]
        ):
            raise ValueError(
                f"{path.name}: expected native-size NHWC uint8 camera input"
            )
        outputs = []
        for node in model.graph.output:
            typed = node.type.tensor_type
            if typed.elem_type != onnx.TensorProto.FLOAT:
                raise ValueError(f"{path.name}: expected FLOAT32 output {node.name}")
            outputs.append((node.name, tuple(d.dim_value for d in typed.shape.dim)))
        # Native names can be compiler-generated. Runtime resolves these exact shapes identically.
        tensor_layout(outputs, width, height, classes)


def compile_job(job, runtime="auto"):
    job = job.resolve()
    for name in (
        "rescue.onnx",
        "compile_ax.py",
        "npu.json",
        "vnpu.json",
        "calibration.tar",
        "classes.json",
        "outputs.json",
    ):
        if not (job / name).is_file():
            raise ValueError(f"missing compilation input {name}")
    if (job / "deploy").exists():
        raise FileExistsError(job / "deploy")
    for name, mode in (("npu", "NPU2"), ("vnpu", "NPU1")):
        if json.loads((job / f"{name}.json").read_text())["npu_mode"] != mode:
            raise ValueError(f"{name}.json must use {mode}")
    kind, executable = docker_runtime(runtime)
    if kind == "docker":
        prefix = [executable]
        mount = job
        env = os.environ.copy()
    else:
        env = lima_env()
        prefix = [executable, "shell", "--workdir=/tmp", "epi-rescue", "docker"]
        mount = "/var/tmp/epi-rescue-build-" + uuid.uuid4().hex
        # A dedicated VM-local directory avoids sharing the complete home directory with the compiler.
        run([executable, "copy", "-r", str(job), "epi-rescue:" + mount], env=env)
    manifest = run(
        [*prefix, "image", "inspect", "--format", "{{.Os}}/{{.Architecture}}", IMAGE],
        env=env,
        capture_output=True,
        text=True,
    ).stdout.strip()
    if manifest != "linux/amd64":
        raise RuntimeError(f"unexpected Pulsar2 image platform {manifest}")
    run(
        [
            *prefix,
            "run",
            "--rm",
            "--platform=linux/amd64",
            "--network=none",
            "-v",
            f"{mount}:/job",
            "-w",
            "/job",
            "--entrypoint",
            "python3",
            IMAGE,
            "/job/compile_ax.py",
        ],
        env=env,
    )
    if kind == "lima":
        # Publish on the host only after SCP has completed and both binaries have been validated.
        with tempfile.TemporaryDirectory(dir=job) as temp:
            downloaded = Path(temp) / "deploy"
            run(
                [
                    executable,
                    "copy",
                    "-r",
                    "epi-rescue:" + mount + "/deploy",
                    downloaded,
                ],
                env=env,
            )
            verify_deploy(job, downloaded)
            downloaded.rename(job / "deploy")
        # A housekeeping failure cannot invalidate an already verified local deployment.
        cleanup = subprocess.run(
            [
                executable,
                "shell",
                "--workdir=/tmp",
                "epi-rescue",
                "rm",
                "-r",
                "--",
                mount,
            ],
            check=False,
            env=env,
        )
        if cleanup.returncode:
            print(
                f"Validated models are local. Guest scratch remains at {mount}",
                file=sys.stderr,
            )
    else:
        verify_deploy(job, job / "deploy")
    return job / "deploy"


def train(dataset, output, epochs, batch, device, native_size):
    from ultralytics import YOLO

    dataset, output = dataset.resolve(), output.resolve()
    if output.exists():
        raise FileExistsError(output)
    if epochs < 1 or batch < 1:
        raise ValueError("epochs and batch must be positive")
    manifest = json.loads(dataset.with_name("split-report.json").read_text())
    if any(
        tuple(manifest[k]["native_size"]) != tuple(native_size)
        for k in ("train", "val", "test")
    ):
        raise ValueError("training/export size differs from checked dataset")
    model = YOLO("yolo11n-seg.yaml")
    model.train(
        data=str(dataset),
        epochs=epochs,
        batch=batch,
        device=device,
        pretrained=False,
        imgsz=max(native_size),
        rect=True,
        fliplr=0,
        hsv_h=0,
        overlap_mask=False,
        amp=False,
        workers=0,
        seed=41,
        project=str(output.parent),
        name=output.name,
        plots=False,
    )
    best = output / "weights" / "best.pt"
    if not best.is_file():
        raise RuntimeError("training did not produce best.pt")
    return best


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    cmds = p.add_subparsers(dest="cmd", required=True)
    doctor = cmds.add_parser("doctor")
    doctor.add_argument("--runtime", choices=("auto", "docker", "lima"), default="auto")
    for cmd in ("train", "all"):
        task = cmds.add_parser(cmd)
        task.add_argument("dataset", type=Path, help="prepared dataset.yaml")
        task.add_argument("output", type=Path, help="new run directory")
        task.add_argument("--epochs", type=int, default=100)
        task.add_argument("--batch", type=int, default=4)
        task.add_argument("--device", choices=("cpu", "mps"), default="cpu")
        task.add_argument("--width", type=int, default=384)
        task.add_argument("--height", type=int, default=288)
        if cmd == "all":
            task.add_argument(
                "--runtime", choices=("auto", "docker", "lima"), default="auto"
            )
    exp = cmds.add_parser("export")
    exp.add_argument("weights", type=Path)
    exp.add_argument("calibration_images", type=Path)
    exp.add_argument("output", type=Path)
    exp.add_argument("--width", type=int, default=384)
    exp.add_argument("--height", type=int, default=288)
    comp = cmds.add_parser("compile")
    comp.add_argument("job", type=Path)
    comp.add_argument("--runtime", choices=("auto", "docker", "lima"), default="auto")
    a = p.parse_args(argv)
    if a.cmd == "doctor":
        versions = {}
        for name in (
            "ultralytics",
            "torch",
            "torchvision",
            "numpy",
            "opencv-python",
            "onnx",
            "onnxruntime",
        ):
            try:
                versions[name] = importlib.metadata.version(name)
            except importlib.metadata.PackageNotFoundError:
                versions[name] = None
        details = {
            "python": sys.executable,
            "platform": platform.platform(),
            "packages": versions,
        }
        try:
            kind, exe = docker_runtime(a.runtime)
            engine = (
                [exe]
                if kind == "docker"
                else [exe, "shell", "--workdir=/tmp", "epi-rescue", "docker"]
            )
            details["compiler"] = run(
                [
                    *engine,
                    "run",
                    "--rm",
                    "--platform=linux/amd64",
                    "--network=none",
                    "--entrypoint",
                    "pulsar2",
                    IMAGE,
                    "version",
                ],
                env=lima_env(),
                text=True,
                capture_output=True,
                timeout=90,
            ).stdout.strip()
        except (OSError, RuntimeError, subprocess.SubprocessError) as err:
            details["compiler_error"] = str(err)
        print(json.dumps(details, indent=2))
        return int(
            "compiler_error" in details or any(v is None for v in versions.values())
        )
    from export_ax import prepare

    if a.cmd == "compile":
        print(compile_job(a.job, a.runtime))
    elif a.cmd == "export":
        prepare(a.weights, a.calibration_images, a.output, a.width, a.height)
        print(a.output)
    else:
        weights = train(
            a.dataset, a.output, a.epochs, a.batch, a.device, (a.width, a.height)
        )
        print(weights)
        if a.cmd == "all":
            job = a.output / "ax-job"
            prepare(
                weights,
                a.dataset.resolve().parent / "images" / "train",
                job,
                a.width,
                a.height,
            )
            print(compile_job(job, a.runtime))
    return 0


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    sys.exit(main())
