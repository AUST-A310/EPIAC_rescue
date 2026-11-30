"""Compile a generated measurement profile against the actual C validation code."""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from synthetic_profiles import synthetic_measurements

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import match_profile


class MatchProfileTest(unittest.TestCase):
    def test_actual_firmware_acceptance(self):
        fixture = synthetic_measurements()
        fixture["battery"] = {
            "raw_low": 100,
            "raw_high": 1024,
            "mv_low": 1000,
            "mv_high": 12000,
            "cutoff_mv": 9100,
        }
        fixture["ads"] = {
            "address": 73,
            "channels": [{"raw_zero": 1, "units_per_kcount": 60}] * 4,
        }
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            hdr = d / "cal.h"
            hdr.write_text(match_profile.generate(fixture))
            harness = d / "profile.c"
            harness.write_text(
                '#define main regression_main\n#include "test_app.c"\n#undef main\n'
                "extern const app_config_t rescue_profile;\n"
                "int main(void) { return !app_config_valid(&rescue_profile); }\n"
            )
            exe = d / "profile"
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-I",
                    str(ROOT / "include"),
                    "-I",
                    str(ROOT / "tests"),
                    f'-DRESCUE_PROFILE="{hdr}"',
                    str(harness),
                    *(
                        str(ROOT / "src" / f"{n}.c")
                        for n in ("config", "control", "devices", "link", "app")
                    ),
                    "-lm",
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([str(exe)], check=True)

    def test_rehearsal_disables_servo_and_fingerprints_complete_calibration(self):
        data = synthetic_measurements()
        full_digest = match_profile.profile_sha256(data, "match")
        data["drive"]["kp"] += 0.1
        self.assertNotEqual(full_digest, match_profile.profile_sha256(data, "match"))
        with self.assertRaisesRegex(ValueError, "wheel-only"):
            match_profile.generate(data, "rehearsal")
        data["servo"] = None
        header = match_profile.generate(data, "rehearsal")
        self.assertIn("PROFILE_REHEARSAL", header)
        self.assertIn(".servo_enabled = false", header)
        self.assertNotIn(".servo_present = true", header)
        self.assertIsNone(match_profile.template("rehearsal")["servo"])

    def test_compact_layout_is_in_digest_and_rejects_shared_pins(self):
        cfg = synthetic_measurements("rehearsal")
        raw_digest = match_profile.profile_sha256(cfg, "rehearsal")
        cfg["wiring"] = "compact"
        self.assertNotEqual(raw_digest, match_profile.profile_sha256(cfg, "rehearsal"))
        self.assertIn(".compact_tb6612 = true", match_profile.generate(cfg, "rehearsal"))
        self.assertEqual(match_profile.template("rehearsal", "compact")["wiring"], "compact")
        for change in ({"driver": "drv8874"}, {"ads": {}}, {"wiring": "other"}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                match_profile.generate({**cfg, **change}, "rehearsal")
        with self.assertRaisesRegex(ValueError, "compact wiring requires"):
            match_profile.generate({**synthetic_measurements(), "wiring": "compact"})

    def test_blank_and_invalid_inputs_do_not_generate_firmware(self):
        with self.assertRaises(ValueError):
            match_profile.generate(match_profile.template())
        for field, invalid in (
            ("max_current_raw", False),
            ("expected_model", 65535),
            ("end_ticks", 2051),
        ):
            cfg = synthetic_measurements()
            cfg["servo"][field] = invalid
            with self.subTest(field=field), self.assertRaises(ValueError):
                match_profile.generate(cfg)
        with self.assertRaises(ValueError):
            json.loads(
                '{"kp":0,"kp":1}', object_pairs_hook=match_profile.checked_object
            )
