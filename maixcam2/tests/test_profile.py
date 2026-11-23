"""Validate a completed match configuration on a workstation without any Maix module."""

import json
import runpy
import tempfile
import unittest
from pathlib import Path

from rescue_vision.cli import _match_parts, _vision
from rescue_vision.types import LABELS

ROOT = Path(__file__).resolve().parents[1]


class ProfileTest(unittest.TestCase):
    def test_unmeasured_template_lists_missing_settings(self):
        path = ROOT / "config/match.template.json"
        settings = json.loads(path.read_text())
        with self.assertRaisesRegex(
            ValueError, "runtime.track_m.*mission.gates.red_supply.entry"
        ):
            _match_parts(settings, path, _vision(settings, path))

    def test_field_bounds_and_model_package(self):
        sample = runpy.run_path(str(ROOT / "examples/replay/generate.py"))
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            path = folder / "settings.json"
            ground = dict(
                sample["GROUND"],
                mount_id="fixture",
                check_regions={"near": 1, "center": 1, "gate": 1},
            )
            (folder / "ground.json").write_text(json.dumps(ground))
            settings = json.loads((ROOT / "config/match.template.json").read_text())
            settings["mission"] = sample["MISSION"]
            for g in settings["mission"]["gates"].values():
                g.setdefault("width_m", 0.33)
                g.setdefault("depth_m", 0.36)
                g.setdefault("ramp_m", 0.03)
            settings["vision"].update(
                width=640,
                height=480,
                camera_lag_ms=12,
                model="test.mud",
                mount_id="fixture",
            )
            settings["runtime"].update(
                track_m=0.17,
                expected_profile_sha256="ab" * 32,
                start_pose=[0.9, 1.45, 0],
                level_gravity_mg=[0, 0, 1000],
                push_extent_permille=800,
                push_stage_timeout_ms=1000,
            )
            mud = "[basic]\ntype=axmodel\nmodel_npu=a.axmodel\nmodel_vnpu=b.axmodel\n[extra]\n"
            mud += (
                "model_type=yolo11\ntype=seg\ninput_type=rgb\nmean=0,0,0\nscale=0.00392156862745,0.00392156862745,0.00392156862745\nlabels="
                + ",".join(LABELS[:-1])
            )
            (folder / "test.mud").write_text(mud)
            # A static descriptor check can read file presence only; no accelerator is involved.
            for name in ("a.axmodel", "b.axmodel"):
                (folder / name).write_bytes(b"static preflight fixture")
            vision = _vision(settings, path)
            mission, cfg, _ = _match_parts(settings, path, vision)
            self.assertEqual(mission.cfg.team, "red")
            self.assertEqual(cfg.track_m, 0.17)
            settings["runtime"]["start_pose"][0] = 9
            with self.assertRaisesRegex(ValueError, "outside"):
                _match_parts(settings, path, vision)
