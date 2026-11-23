"""Compile a generated measurement profile against the actual C validation code."""

import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import match_profile


class MatchProfileTest(unittest.TestCase):
    def measured_fixture(self):
        # Deliberately synthetic; this profile is confined to the generated test directory.
        return {
            "driver": "tb6612",
            "drive": {
                "circumference_mm": [183.4, 184.4],
                "counts_per_turn": [56001, 55998],
                "kp": 0.5,
                "ki": 2.0,
                "feedforward": 1.0,
                "accel_mm_s2": 280,
                "max_mm_s": 90,
                "max_permille": 90,
            },
            "servo": {
                "servo_id": 1,
                "expected_model": 123,
                "home_ticks": 2050,
                "end_ticks": 850,
                "tolerance_ticks": 10,
                "speed_ticks_s": 1000,
                "acceleration": 20,
                "torque_limit": 240,
                "max_current_raw": 90,
                "current_uA_per_count": 0,
                "travel_timeout_ms": 1000,
            },
            "battery": None,
            "ads": None,
        }

    def test_actual_firmware_acceptance(self):
        fixture = self.measured_fixture()
        fixture["battery"] = dict(
            raw_low=100, raw_high=1024, mv_low=1000, mv_high=12000, cutoff_mv=9100
        )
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

    def test_blank_and_invalid_inputs_do_not_generate_firmware(self):
        with self.assertRaises(ValueError):
            match_profile.generate(match_profile.template())
        for field, invalid in (
            ("max_current_raw", False),
            ("expected_model", 65535),
            ("end_ticks", 2051),
        ):
            cfg = self.measured_fixture()
            cfg["servo"][field] = invalid
            with self.subTest(field=field), self.assertRaises(ValueError):
                match_profile.generate(cfg)
        with self.assertRaises(ValueError):
            json.loads(
                '{"kp":0,"kp":1}', object_pairs_hook=match_profile.checked_object
            )
