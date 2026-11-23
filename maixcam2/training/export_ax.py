"""Export the five raw YOLO11 instance-segmentation tensors consumed by MaixPy on AX620E."""

import argparse
import json
import shutil
import tarfile
import tempfile
from hashlib import sha256
from pathlib import Path

from dataset import CLASSES, check_image

OUTPUTS = ("stride8", "stride16", "stride32", "prototype", "coefficients")


def raw_head(head):
    """Retain the trained box, class, prototype and mask coefficient submodules without NMS/DFL."""
    import torch

    class RawSegment(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.cv2, self.cv3, self.cv4, self.proto = (
                head.cv2,
                head.cv3,
                head.cv4,
                head.proto,
            )
            self.i, self.f = (
                head.i,
                head.f,
            )  # Ultralytics backbone graph routing metadata.

        def forward(self, features):
            maps = [
                torch.cat((self.cv2[i](f), self.cv3[i](f)), 1)
                for i, f in enumerate(features)
            ]
            weights = torch.cat(
                [self.cv4[i](f).flatten(2) for i, f in enumerate(features)], dim=2
            )
            return (*maps, self.proto(features[0]), weights)

    return RawSegment()


def export_onnx(model, destination, width, height):
    import numpy as np
    import onnx
    import onnxruntime as ort
    import torch
    from ultralytics.nn.modules.head import Segment

    if min(width, height) < 32 or width % 32 or height % 32:
        raise ValueError("width and height must both be positive multiples of 32")
    net = model.model.cpu().float().eval()
    head = net.model[-1]
    names = [model.names[i] for i in range(len(model.names))]
    if (
        not isinstance(head, Segment)
        or names != list(CLASSES)
        or head.reg_max != 16
        or head.nm != 32
        or tuple(int(x) for x in head.stride) != (8, 16, 32)
    ):
        raise ValueError(
            "expected the trained rescue YOLO11-seg class order, 3 strides, 16 DFL bins, 32 masks"
        )
    original = head
    sample = torch.rand(
        (1, 3, height, width), generator=torch.Generator().manual_seed(41)
    )
    try:
        # Reference outputs are the unmodified trained model's actual eval-mode auxiliaries.
        with torch.no_grad():
            _, (raw, coeff, proto) = net(sample)
        reference = [*raw, proto, coeff]
        net.model[-1] = raw_head(head).eval()
        with torch.no_grad():
            got = net(sample)
            for a, b in zip(reference, got):
                torch.testing.assert_close(a, b)
        torch.onnx.export(
            net,
            sample,
            str(destination),
            input_names=["images"],
            output_names=list(OUTPUTS),
            opset_version=17,
            dynamic_axes=None,
            dynamo=False,
        )
    finally:
        net.model[-1] = original
    onnx.checker.check_model(str(destination))
    session = ort.InferenceSession(str(destination), providers=["CPUExecutionProvider"])
    outputs = session.run(list(OUTPUTS), {"images": sample.numpy()})
    for expected, actual in zip(reference, outputs):
        np.testing.assert_allclose(
            actual, expected.detach().numpy(), rtol=2e-4, atol=2e-4
        )
    return {name: list(value.shape) for name, value in zip(OUTPUTS, outputs)}


def build_config(mode, count):
    return {
        "model_type": "ONNX",
        "npu_mode": mode,
        "quant": {
            "input_configs": [
                {
                    "tensor_name": "images",
                    "calibration_dataset": "calibration.tar",
                    "calibration_size": count,
                    "calibration_mean": [0] * 3,
                    "calibration_std": [255] * 3,
                }
            ],
            "calibration_method": "MinMax",
            "precision_analysis": True,
        },
        "input_processors": [
            {
                "tensor_name": "images",
                "tensor_format": "RGB",
                "tensor_layout": "NCHW",
                "src_format": "RGB",
                "src_dtype": "U8",
                "src_layout": "NHWC",
                "csc_mode": "NoCSC",
            }
        ],
        "output_processors": [
            {
                "tensor_name": name,
                "dst_perm": [0, 2, 1] if name == "coefficients" else [0, 2, 3, 1],
            }
            for name in OUTPUTS
        ],
        "compiler": {
            "check": 3,
            "check_mode": "CheckOutput",
            "check_cosine_simularity": 0.9,
        },
    }


def prepare(weights, images, dest, width, height):
    from ultralytics import YOLO

    imgs = sorted(
        p
        for p in images.rglob("*")
        if p.is_file() and p.suffix.lower() in (".jpg", ".jpeg", ".png")
    )
    if len(imgs) < 20:
        raise ValueError(
            "supply at least 20 representative training images for INT8 calibration"
        )
    if len(imgs) > 100:
        imgs = [imgs[i * (len(imgs) - 1) // 99] for i in range(100)]
    if dest.exists():
        raise FileExistsError(dest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as temp:
        out = Path(temp) / "export"
        out.mkdir()
        # Train and export may be launched separately while another run is updating best.pt.
        # Bind the exact bytes read by YOLO to the emitted graph.
        checkpoint = Path(temp) / "source.pt"
        shutil.copyfile(weights, checkpoint)
        source_pt = sha256(checkpoint.read_bytes()).hexdigest()
        graph = out / "rescue.onnx"
        shapes = export_onnx(YOLO(str(checkpoint)), graph, width, height)
        provenance = {
            "source_pt_sha256": source_pt,
            "source_onnx_sha256": sha256(graph.read_bytes()).hexdigest(),
        }
        (out / "provenance.json").write_text(json.dumps(provenance, indent=2) + "\n")

        with tarfile.open(out / "calibration.tar", "w") as tar:
            for i, p in enumerate(imgs):
                check_image(p, (width, height))
                tar.add(p, arcname=f"{i:04d}{p.suffix.lower()}", recursive=False)
        for name, mode in (("npu", "NPU2"), ("vnpu", "NPU1")):
            (out / f"{name}.json").write_text(
                json.dumps(build_config(mode, len(imgs)), indent=2)
            )
        (out / "outputs.json").write_text(json.dumps(shapes, indent=2))
        shutil.copyfile(
            Path(__file__).with_name("compile_ax.py"), out / "compile_ax.py"
        )
        (out / "classes.json").write_text(json.dumps(CLASSES))
        out.rename(dest)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("weights", type=Path)
    p.add_argument("calibration_images", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--width", type=int, default=384)
    p.add_argument("--height", type=int, default=288)
    a = p.parse_args()
    prepare(a.weights, a.calibration_images, a.output, a.width, a.height)
