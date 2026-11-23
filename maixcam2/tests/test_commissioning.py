"""Exercise the shipping SDK and C firmware; only wheel mechanics, time and cable are modeled."""

import ctypes as ct
import io
import json
import math
import os
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

from rescue_cboard import CBoard, CommandRejected, MatchState, StopReason
from rescue_vision.diagnostics import camera_report, read_board
from rescue_vision.wheel_bench import CASES, run_cases
from test_runtime import fixture


class PlantSerial(fixture.BoardSerial):
    """Feed physical quadrature counts from the production app's simulated bridge output pins."""

    def __init__(self, c):
        super().__init__(c)
        self.fraction = [0.0, 0.0]
        self.pose = None
        self.failure = None
        self.powered = 0
        self.moved_while_high = False

    def advance(self, ms):
        for _ in range(ms):
            l, r = self.c.test_bridge_output(0), self.c.test_bridge_output(1)
            if l or r:
                self.powered += 1
            key = 51100 <= self.time < 51160
            if self.failure == "key" and self.powered >= 22:
                key = True
            self.c.sdk_key(int(key))
            if self.failure == "reversed":
                l = -l
            if self.failure == "swapped":
                l, r = r, l
            if self.failure == "coupled":
                r += l
            if self.failure == "transient" and l and 18 <= self.powered < 34:
                r += 40 if self.powered < 26 else -40
            if (
                self.failure == "corrupt"
                and self.powered == 15
                and not self.moved_while_high
            ):
                self.moved_while_high = True
                self.read_buffer.extend(corrupt_frame())
            steps = []
            for i, pwm in enumerate((l, r)):
                self.fraction[i] += pwm * 0.26
                count = int(self.fraction[i])
                self.fraction[i] -= count
                steps.append(count)
            if self.pose is not None:
                dl, dr = (n * 0.1885 / 56000 for n in steps)
                x, y, yaw = self.pose
                turn = (dr - dl) / 0.16
                dist = (dl + dr) / 2
                self.pose = (
                    x + dist * math.cos(yaw + turn / 2),
                    y + dist * math.sin(yaw + turn / 2),
                    yaw + turn,
                )
            self.c.sdk_turn(*steps)
            super().advance(1)


def corrupt_frame():
    """Invert a CRC octet without changing packet boundaries or message shape."""
    encoded = fixture.wire.encode(fixture.wire.Frame(fixture.wire.DIAG_QUERY, 1, 42))
    damaged = bytearray(encoded)
    damaged[-2] = 1 if damaged[-2] != 1 else 2
    return bytes(damaged)


class CommissioningTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        d = Path(tmp.name)
        root = Path(__file__).resolve().parents[2] / "firmware/cboard"
        # Add pin visibility to the shared HAL fixture in this test translation unit.
        # The application, ISR-independent controller, device driver and frames are production C.
        shim = d / "pins.c"
        shim.write_text(
            '#include "sdk_board_fixture.c"\n'
            "int test_bridge_output(int side) { return side ? actual_right : actual_left; }\n"
        )
        lib = d / ("bench.dylib" if sys.platform == "darwin" else "bench.so")
        subprocess.run(
            [
                os.environ.get("CC", "cc"),
                "-std=c11",
                "-Werror",
                "-Wall",
                "-Wextra",
                "-shared",
                "-fPIC",
                "-I",
                str(root / "include"),
                "-I",
                str(root / "tests"),
                "-o",
                str(lib),
                str(shim),
                *(
                    str(root / "src" / (name + ".c"))
                    for name in ("app", "devices", "control", "link")
                ),
                "-lm",
            ],
            check=True,
        )
        cls.c = ct.CDLL(str(lib))
        for name in ("sdk_write", "sdk_read"):
            function = getattr(cls.c, name)
            function.argtypes = (ct.c_void_p, ct.c_size_t)
            function.restype = ct.c_size_t
        cls.c.test_bridge_output.argtypes = (ct.c_int,)
        cls.c.test_bridge_output.restype = ct.c_int

    def setUp(self):
        self.port = PlantSerial(self.c)
        self.board = CBoard(
            self.port, clock_ms=self.port.now, sleep_ms=self.port.advance
        )
        self.events = []

    def run_bench(self, case="all"):
        return run_cases(
            self.board,
            self.events.append,
            case=case,
            speed=40,
            duration=145,
            pause=lambda sec: self.port.advance(round(1000 * sec)),
            announce=lambda *args, **kw: None,
        )

    def test_four_wheel_directions_and_confirmed_stop(self):
        self.assertTrue(self.run_bench())
        cases = [e for e in self.events if e["event"] == "case_result"]
        self.assertEqual([e["case"] for e in cases], [c[0] for c in CASES])
        for row, (_, l, r) in zip(cases, CASES):
            a, b = row["delta_counts"]
            self.assertGreater(l * a + r * b, 4)
            self.assertEqual(row["other_peak_counts"], 0)
            self.assertEqual(row["physical_direction"], "requires_observer")
        self.assertEqual(self.board.read_status().stop_reason, StopReason.REMOTE)
        self.assertEqual([self.c.test_bridge_output(i) for i in range(2)], [0, 0])

    def test_nonraised_identity_sends_no_motion(self):
        for boot in (self.c.sdk_boot_rehearsal, self.c.sdk_boot_with_servo):
            self.setUp()
            boot()
            with self.assertRaises(ValueError):
                self.run_bench()
            self.assertFalse(
                any(
                    f.kind
                    in (fixture.wire.WHEELS, fixture.wire.PUSH, fixture.wire.STOP)
                    for f in self.port.requests
                )
            )

    def test_reversed_wrong_side_and_transient_coupling_abort_next_case(self):
        for failure in ("reversed", "swapped", "coupled", "transient"):
            with self.subTest(failure=failure):
                self.setUp()
                self.port.failure = failure
                self.assertFalse(self.run_bench())
                (outcome,) = [e for e in self.events if e["event"] == "case_result"]
                self.assertFalse(outcome["encoder_pass"])
                if failure == "transient":
                    self.assertEqual(outcome["delta_counts"][1], 0)
                    self.assertGreater(outcome["other_peak_counts"], 4)
                self.assertEqual(
                    self.board.read_status().stop_reason, StopReason.REMOTE
                )

    def test_key_abort_and_bad_rx_preserve_terminal_stop(self):
        for fail, reason in (("key", StopReason.KEY), ("corrupt", StopReason.REMOTE)):
            with self.subTest(fail=fail):
                self.setUp()
                self.port.failure = fail
                with self.assertRaises(
                    CommandRejected if fail == "key" else RuntimeError
                ):
                    self.run_bench()
                (stop,) = [e for e in self.events if e["event"] == "stop"]
                self.assertEqual(
                    (stop["state"], stop["reason"]), (MatchState.STOPPED, reason)
                )
                self.assertFalse(any(e["event"] == "case_result" for e in self.events))

    def test_doctor_reads_both_error_counters_without_motion(self):
        def pause(sec):
            if not self.port.moved_while_high:
                bad = corrupt_frame()
                self.c.sdk_write(bad, len(bad))
                self.port.read_buffer.extend(bad)
                self.port.moved_while_high = True
            self.port.advance(round(1000 * sec))

        report = read_board(self.board, 3, pause)
        self.assertFalse(report["ok"])
        self.assertEqual(report["host_rx_bad_frames_delta"], 1)
        self.assertEqual(report["board_counter_delta"]["bad_frames"], 1)
        self.assertEqual(report["rtt_ms"]["n"], 3)
        second = read_board(
            self.board, 3, lambda sec: self.port.advance(round(1000 * sec))
        )
        self.assertTrue(second["ok"])
        self.assertEqual(second["host_rx_bad_frames_delta"], 0)
        self.assertEqual(second["identity"]["mode"], "raised")
        self.assertTrue(
            all(
                f.kind
                in (
                    fixture.wire.HELLO,
                    fixture.wire.PROFILE_QUERY,
                    fixture.wire.STATUS_QUERY,
                    fixture.wire.SYNC,
                    fixture.wire.DIAG_QUERY,
                    fixture.wire.FEEDBACK_QUERY,
                    fixture.wire.IDENTITY_QUERY,
                )
                for f in self.port.requests
            )
        )
        self.assertEqual(self.port.powered, 0)

    def test_field_rehearsal_from_physical_key_through_raw_log_replay_and_report(self):
        from rescue_vision.cli import main
        from rescue_vision.journal import DecisionJournal
        from rescue_vision.profiles import _mission
        from rescue_vision.runtime import MatchRunner, RuntimeConfig
        from rescue_vision.types import Scene
        from test_mission import fixture as world

        self.c.sdk_boot_rehearsal()
        cfg = RuntimeConfig(
            0.16,
            1,
            1000,
            period_ms=40,
            rehearsal=True,
            start_pose=(0.75, 1.45, 0.0),
            expected_profile_sha256="5a" * 32,
        )
        self.port.pose = cfg.start_pose
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            profile = root / "field.json"
            trace = root / "original.jsonl"
            out = root / "report"
            settings = {
                "mode": "rehearse",
                "vision": {"width": 640, "height": 480},
                "ground": "ground.json",
                "max_projection_error_m": 0.012,
                "mission": world.MISSION,
                "rehearsal": {"clearance_m": 0.035, "gate_standoff_m": 0.26},
            }
            profile.write_text(json.dumps(settings))
            (root / "ground.json").write_text(json.dumps(world.GROUND))
            policy = _mission(settings, profile, "rehearse")
            with (
                redirect_stdout(io.StringIO()),
                DecisionJournal(trace, capacity=8000) as journal,
            ):
                journal.write(
                    {"event": "run_profile", "mode": "rehearse", "source": "synthetic"}
                )
                runner = MatchRunner(self.board, policy, cfg, log=journal.write)
                runner.start()
                self.assertEqual(self.board.read_identity().mode, "rehearsal")
                self.assertEqual(
                    self.board.read_identity().profile_sha256,
                    cfg.expected_profile_sha256,
                )
                for index in range(4700):
                    self.port.advance(40)
                    # Camera truth follows the simulated physical bridge pins. It never reads
                    # Maix odometry or requests the next velocity from the fixture.
                    row = world.frame(index, self.port.pose, [("green", (1.05, 1.45))])
                    row["detections"] = [
                        d
                        for d in row["detections"]
                        if all(1 <= u <= 638 and 1 <= v <= 478 for u, v in d["outline"])
                    ]
                    row["captured_ms"] = self.port.now()
                    # Once a full visit is captured, disconnect the synthetic camera. Zero
                    # wheel leases keep the C board timed and stationary through its 180 s stop.
                    done = runner.tick(None if policy.visits else Scene.from_dict(row))
                    if done:
                        self.assertEqual(done, "board_stopped")
                        break
                else:
                    self.fail("local C-board round did not terminate")
            status = self.board.read_status()
            self.assertEqual(status.stop_reason, StopReason.TIME)
            self.assertGreaterEqual(status.elapsed_ms, 180000)
            self.assertEqual(
                (self.c.test_bridge_output(0), self.c.test_bridge_output(1)), (0, 0)
            )
            self.assertEqual(len(policy.visits), 1)
            self.assertTrue(
                any(f.kind == fixture.wire.VISION_READY for f in self.port.requests)
            )
            self.assertFalse(
                any(f.kind == fixture.wire.PUSH for f in self.port.requests)
            )
            with trace.open() as file:
                rows = [json.loads(line) for line in file]
            start = next(
                r["now_ms"]
                for r in rows
                if r["event"] == "match_state" and r["state"] == 2
            )
            self.assertGreaterEqual(
                start, 51160
            )  # fixture's physical KEY is released at 51160.
            commands = [r for r in rows if r["event"] == "wheel_command"]
            self.assertTrue(any(r["linear_m_s"] > 0 for r in commands))
            self.assertTrue(all(r["now_ms"] >= start for r in commands))
            self.assertTrue(
                any(
                    r["event"] == "feedback"
                    and any(abs(v) > 3 for v in r["wheels_mm_s"])
                    for r in rows
                    if r.get("wheels_mm_s") and None not in r["wheels_mm_s"]
                )
            )
            self.assertEqual(rows[-1], {"event": "end_log", "dropped": 0})
            with redirect_stdout(io.StringIO()) as printed:
                main(["replay", str(profile), str(trace), "--compare"])
            comparison = json.loads(printed.getvalue())
            self.assertEqual(
                (
                    comparison["changed_decisions"],
                    comparison["visits"],
                    comparison["score"],
                ),
                (0, 1, 0),
            )
            with redirect_stdout(io.StringIO()):
                main(["report", str(trace), "--output", str(out)])
            (record,) = json.loads((out / "rounds.json").read_text())["rounds"]
            self.assertEqual(
                (record["source"], record["stop_reason"], record["estimated_points"]),
                ("synthetic", int(StopReason.TIME), 0),
            )
            self.assertTrue(record["started"] and record["complete_trace"])
            self.assertEqual(len(record["visits"]), 1)
            self.assertTrue((out / "report.md").is_file())

    def test_camera_age_and_unmeasured_lag(self):
        rows = [
            {
                "frame": i,
                "captured_ms": i * 50,
                "age_ms": a,
                "read_ms": 2,
                "inference_ms": 3,
            }
            for i, a in enumerate((20, 80, 81))
        ]
        observed = camera_report(rows, [], 3, lag_ms=None, max_scene_age_ms=80)
        self.assertTrue(observed["ok"])
        self.assertEqual(observed["over_age_count"], 1)
        self.assertFalse(observed["timing_suitable_for_motion"])
        self.assertEqual(
            observed["timing_reasons"], ["camera_lag_unmeasured", "over_age_frames"]
        )
        self.assertTrue(
            camera_report(rows[:2], [], 2, lag_ms=12, max_scene_age_ms=80)[
                "timing_suitable_for_motion"
            ]
        )
