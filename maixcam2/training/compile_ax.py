"""Run inside the official AX620E Pulsar2 Linux environment, in the exported job directory."""

import configparser
import json
import re
import shutil
import subprocess
import tempfile
from hashlib import sha256
from pathlib import Path


def compile_job(job):
    job = Path(job).resolve()
    dst = job / "deploy"
    if dst.exists():
        raise FileExistsError(
            "deploy already exists; archive it before compiling a new model"
        )
    provenance = {}
    origin_file = job / "provenance.json"
    if origin_file.exists():
        provenance = json.loads(origin_file.read_text())
        if (
            set(provenance) != {"source_pt_sha256", "source_onnx_sha256"}
            or not all(
                isinstance(v, str) and re.fullmatch("[0-9a-f]{64}", v)
                for v in provenance.values()
            )
            or provenance["source_onnx_sha256"]
            != sha256((job / "rescue.onnx").read_bytes()).hexdigest()
        ):
            raise ValueError("invalid source fingerprint or modified ONNX graph")
    labels = json.loads((job / "classes.json").read_text())
    with tempfile.TemporaryDirectory(dir=job) as tmp:
        staging = Path(tmp) / "package"
        staging.mkdir()
        for name in ("npu", "vnpu"):
            result = Path(tmp) / name
            subprocess.run(
                [
                    "pulsar2",
                    "build",
                    "--target_hardware",
                    "AX620E",
                    "--input",
                    "rescue.onnx",
                    "--output_dir",
                    str(result),
                    "--config",
                    name + ".json",
                ],
                cwd=job,
                check=True,
            )
            model = result / "compiled.axmodel"
            if not model.is_file() or not model.stat().st_size:
                raise RuntimeError(f"Pulsar2 did not produce {model}")
            binary = staging / f"rescue_{name}.axmodel"
            shutil.copyfile(model, binary)
            if provenance:
                provenance[f"{name}_sha256"] = sha256(binary.read_bytes()).hexdigest()
        if (
            provenance
            and sha256((job / "rescue.onnx").read_bytes()).hexdigest()
            != provenance["source_onnx_sha256"]
        ):
            raise ValueError("source ONNX changed during compilation")
        mud = configparser.ConfigParser()
        mud["basic"] = {
            "type": "axmodel",
            "model_npu": "rescue_npu.axmodel",
            "model_vnpu": "rescue_vnpu.axmodel",
        }
        mud["extra"] = {
            "model_type": "yolo11",
            "type": "seg",
            "input_type": "rgb",
            "labels": ",".join(labels),
            "mean": "0,0,0",
            "scale": ",".join([str(1 / 255)] * 3),
            "input_cache": "true",
            "output_cache": "true",
            "input_cache_flush": "false",
            "output_cache_inval": "true",
        }
        mud["extra"].update(provenance)
        with (staging / "rescue.mud").open("w") as f:
            mud.write(f)
        staging.rename(dst)
    return dst


if __name__ == "__main__":
    print(compile_job(Path(__file__).parent))
