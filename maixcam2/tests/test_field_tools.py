"""Exercise the measured-field handoff from a clicked image through the extracted camera app."""

import json
import runpy
import tempfile
import unittest
from argparse import Namespace
from contextlib import redirect_stdout
from hashlib import sha256
from io import StringIO
from pathlib import Path
from zipfile import ZipFile

import bundle
import cv2
import numpy as np
from rescue_vision.cli import main
from rescue_vision.package_check import verify
from rescue_vision.round_report import aggregate, summarize
from rescue_vision.survey import fit_and_report, point_editor
from rescue_vision.types import LABELS

ROOT = Path(__file__).resolve().parents[1]


class FieldHandoffTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.d = Path(temporary.name)
        sample = runpy.run_path(str(ROOT / "examples/replay/generate.py"))
        self.mission = sample["MISSION"]
        self.image = self.d / "original.png"
        cv2.imwrite(str(self.image), np.full((480, 640, 3), 96, dtype=np.uint8))
        self.ground = self.d / "ground.json"
        self.points = self.d / "points.json"

        def measured(u, v):
            return [u, v, (460 - v) / 400, (320 - u) / 400]

        self.points.write_text(
            json.dumps(
                {
                    "image_size": [640, 480],
                    "mount_id": "rig-test",
                    "image_sha256": sha256(self.image.read_bytes()).hexdigest(),
                    "fit": [
                        measured(0, 0),
                        measured(639, 0),
                        measured(638, 479),
                        measured(0, 479),
                    ],
                    "check": [
                        measured(320, 380),
                        measured(115, 180),
                        measured(495, 220),
                    ],
                    "check_regions": ["near", "center", "gate"],
                }
            )
        )

    def test_original_frame_and_independent_residuals(self):
        html = self.d / "survey.html"
        with redirect_stdout(StringIO()):
            point_editor(Namespace(image=self.image, output=html))
        self.assertIn("data:image/png;base64,", html.read_text())
        self.assertNotIn("/*IMAGE_DATA*/", html.read_text())
        other = self.d / "other.png"
        cv2.imwrite(str(other), np.zeros((480, 640, 3), dtype=np.uint8))
        with self.assertRaisesRegex(ValueError, "clicked frame"):
            fit_and_report(self.points, self.ground, image_path=other)
        self.assertFalse(self.ground.exists())
        review = self.d / "review"
        result = fit_and_report(
            self.points, self.ground, report_dir=review, image_path=self.image
        )
        self.assertLess(result["check_max_mm"], 0.0001)
        self.assertEqual([v["n"] for v in result["regions"].values()], [1, 1, 1])
        self.assertTrue((review / "points.png").is_file())
        self.assertEqual(
            len(json.loads((review / "residuals.json").read_text())["points"]), 7
        )

    def test_prepare_bundle_extract_validate_and_detect_damage(self):
        fit_and_report(self.points, self.ground)
        model_dir = self.d / "training-output/deploy"
        model_dir.mkdir(parents=True)
        mud = model_dir / "rescue.mud"
        mud.write_text(
            "[basic]\ntype=axmodel\nmodel_npu=a.axmodel\nmodel_vnpu=b.axmodel\n"
            "[extra]\nmodel_type=yolo11\ntype=seg\ninput_type=rgb\nmean=0,0,0\n"
            "scale=0.0039215686,0.0039215686,0.0039215686\nlabels="
            + ",".join(LABELS[:-1])
        )
        for n in ("a", "b"):
            (model_dir / (n + ".axmodel")).write_bytes(
                b"unit test artifact " + n.encode()
            )
        manifest = self.d / "manifest.json"
        manifest.write_text(
            json.dumps({"mode": "rehearsal", "profile_sha256": "ba" * 32})
        )
        settings = json.loads((ROOT / "config/rehearse.template.json").read_text())
        settings["vision"].update(
            width=640, height=480, mount_id="rig-test", camera_lag_ms=14
        )
        settings["mission"] = self.mission
        settings["mission"].pop("delivery_reach_m")
        settings["runtime"].update(
            track_m=0.16, start_pose=[1, 1, 0], level_gravity_mg=[0, 0, 1000]
        )
        settings["rehearsal"].update(clearance_m=0.04, gate_standoff_m=0.30)
        original = self.d / "measurements.json"
        output = self.d / "field" / "rehearse.json"
        command = [
            "prepare-field",
            str(original),
            "--ground",
            str(self.ground),
            "--board",
            str(manifest),
            "--model",
            str(mud),
            "--output",
            str(output),
        ]
        for fault, message in (("mount", "mount"), ("purpose", "purpose")):
            with self.subTest(fault=fault):
                settings["vision"]["mount_id"] = (
                    "other" if fault == "mount" else "rig-test"
                )
                settings["mode"] = "match" if fault == "purpose" else "rehearse"
                original.write_text(json.dumps(settings))
                with self.assertRaisesRegex(ValueError, message):
                    main(command)
                self.assertFalse(output.exists())
        settings["mode"] = "rehearse"
        original.write_text(json.dumps(settings))
        with redirect_stdout(StringIO()):
            main(command)
            main(["check-profile", str(output)])
        zip_path = self.d / "build.zip"
        bundle.build(zip_path, [output], observe_model=mud, image_size=(640, 480))
        with ZipFile(zip_path) as z:
            z.extractall(self.d / "copy")
        app = self.d / "copy/rescue-maixcam2"
        self.assertFalse(verify(app)["mismatches"])
        observation = json.loads((app / "config/observe.json").read_text())
        self.assertEqual(observation["mode"], "observe")
        self.assertEqual(
            json.loads((app / "launch.json").read_text())["args"][:2],
            ["observe", "config/observe.json"],
        )
        self.assertTrue((app / "config" / observation["vision"]["model"]).is_file())
        self.assertNotIn("runtime", observation)
        with redirect_stdout(StringIO()):
            main(["check-profile", str(app / "config/rehearse.json")])
        self.assertTrue((app / "config/match.template.json").is_file())
        self.assertTrue((app / "rescue_cboard/delivery.py").is_file())
        asset = app / "models/rehearse/model_vnpu.axmodel"
        asset.write_bytes(b"corrupt")
        self.assertEqual(
            verify(app)["mismatches"], ["models/rehearse/model_vnpu.axmodel"]
        )

    def test_replay_claim_requires_the_deployed_ground_map(self):
        sample = runpy.run_path(str(ROOT / "examples/replay/generate.py"))
        path = self.d / "replay.json"
        path.write_text(
            json.dumps(
                {
                    "ground": "ground.json",
                    "vision": {"width": 640, "height": 480},
                    "mission": sample["MISSION"],
                    "max_projection_error_m": 0.012,
                }
            )
        )
        self.ground.write_text(json.dumps(sample["GROUND"]))
        trace = self.d / "events.jsonl"
        trace.write_text(
            json.dumps(
                {
                    "event": "run_profile",
                    "source": "board",
                    "profile_sha256": sha256(path.read_bytes()).hexdigest(),
                    "ground_sha256": "0" * 64,
                }
            )
            + "\n"
        )
        with self.assertRaisesRegex(ValueError, "deployed"):
            main(["replay", str(path), str(trace), "--compare"])

    def test_rate_denominator_and_missing_encoder_intervals(self):
        def log(name, mode, source, *, scored=False, truncated=False):
            p = self.d / name
            rows = [
                {"event": "run_profile", "source": source, "mode": mode},
                {"event": "match_state", "state": 2, "now_ms": 100},
            ]
            for t in (100, 300, 500, 1500, 1700):
                rows.append(
                    {
                        "event": "feedback",
                        "now_ms": t,
                        "encoder_ms": t,
                        "wheels_mm_s": [0, 0],
                    }
                )
            if scored:
                rows += [
                    {
                        "event": "decision",
                        "now_ms": 2200,
                        "score": 5,
                        "scene": {},
                        "intent": {},
                    }
                ]
            if not truncated:
                rows.append({"event": "end_log", "dropped": 0})
            p.write_text("".join(json.dumps(r) + "\n" for r in rows))
            return summarize(p, referee=0 if truncated else None)

        success = log("first", "match", "board", scored=True)
        interrupted = log("interrupted", "match", "board", truncated=True)
        practice = log("practice", "rehearse", "board", scored=True)
        simulated = log("simulation", "match", "synthetic", scored=True)
        self.assertEqual(
            (
                success["longest_observed_stationary_ms"],
                success["missing_inter_sample_ms"],
            ),
            (400, 1000),
        )
        self.assertEqual(practice["estimated_points"], 0)
        result = aggregate([success, interrupted, practice, simulated])
        self.assertEqual(result["started_live_matches"], 2)
        self.assertEqual(result["confirmed_first_greens_in_complete_traces"], 1)
        self.assertEqual(result["first_green_success_ms"]["p95"], 2100)
        self.assertEqual(result["referee_mean"], 0)
