"""Run inside the official AX620E Pulsar2 Linux environment, in the exported job directory."""

import configparser
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


def compile_job(job):
    job = Path(job).resolve()
    dst = job / "deploy"
    if dst.exists():
        raise FileExistsError(
            "deploy already exists; archive it before compiling a new model"
        )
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
            shutil.copyfile(model, staging / f"rescue_{name}.axmodel")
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
        with (staging / "rescue.mud").open("w") as f:
            mud.write(f)
        staging.rename(dst)
    return dst


if __name__ == "__main__":
    print(compile_job(Path(__file__).parent))
