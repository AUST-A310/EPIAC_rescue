"""Run the Maix scheduler against the shipping C firmware over an in-memory fragmented UART."""

import importlib.util
import multiprocessing
import tempfile
import time
import unittest
from functools import partial
from pathlib import Path

from rescue_cboard import CBoard, MatchState, StopReason
from rescue_vision.encoder_stream import samples
from rescue_vision.process_worker import VisionWorker
from rescue_vision.runtime import MatchRunner, RuntimeConfig, run_match
from rescue_vision.types import Detection, Intent, Scene

ROOT = Path(__file__).resolve().parents[2]
# The shared fixture implements board pins, not match/lease/servo logic; all of that runs in C.
fixture_path = ROOT / "firmware/cboard/tests/test_sdk_end_to_end.py"
spec = importlib.util.spec_from_file_location("cboard_runtime_fixture", fixture_path)
fixture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixture)

CLEAR = Detection(
    "free",
    0.99,
    ((0, 0), (20, 0), (20, 20), (0, 20)),
    ((0, 0), (20, 0), (20, 20)),
    True,
)


def scene(n, stamp, items=(CLEAR,)):
    return Scene(n, stamp, 20, 20, items)


class Planner:
    phase = "seek"
    score = 0

    def __init__(self, action=None):
        self.action = action or Intent("drive", 0, 0.4, "align")
        self.steps, self.completions, self.moves = [], 0, 0

    def step(self, frame, pose, now_ms, remaining_ms):
        self.steps.append((frame.frame_id, pose, now_ms, remaining_ms))
        return self.action

    def delivery_finished(self):
        self.completions += 1
        self.action = Intent("hold", reason="verify")

    def relocated(self):
        self.moves += 1


class RuntimeFirmwareTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.c = fixture.load_fixture(cls.tmp.name)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def setUp(self):
        self.port = fixture.BoardSerial(self.c)
        self.board = CBoard(
            self.port, clock_ms=self.port.now, sleep_ms=self.port.advance
        )
        self.plan, self.events = Planner(), []
        self.n = 0
        self.reposition = None

    def relocate(self, status):
        pose, self.reposition = self.reposition, None
        return pose

    def frame(self, delta=0, items=(CLEAR,)):
        self.n += 1
        return scene(self.n, self.port.now() - delta, items)

    def runner(self, actuator=False, runtime=None, **hooks):
        if actuator:
            self.c.sdk_boot_with_servo()
        cfg = runtime or RuntimeConfig(
            0.16,
            550,
            1500,
            drive_only=not actuator,
            expected_profile_sha256="a5" * 32 if actuator else None,
        )
        r = MatchRunner(
            self.board,
            self.plan,
            cfg,
            log=self.events.append,
            relocation=self.relocate,
            **hooks,
        )
        r.start()
        for _ in range(55):
            self.port.advance(20)
            r.tick(self.frame())
        self.assertEqual(self.board.read_status().match_state, MatchState.READY)
        return r

    def test_viewer_sampler_reads_physical_wheel_counts_without_motion_commands(self):
        stream = samples(self.board, rate=40, count=2)
        self.port.advance(100)
        before = next(stream)
        self.c.sdk_turn(400, -700)
        self.port.advance(50)
        after = next(stream)
        feedback = self.board.read_feedback()
        self.assertEqual(after["session"], self.board.session)
        self.assertNotEqual(after["encoder_ms"], before["encoder_ms"])
        self.assertEqual(after["left_counts"], feedback.left_counts)
        self.assertEqual(after["right_counts"], feedback.right_counts)
        self.assertNotEqual(after["left_counts"], before["left_counts"])
        self.assertNotEqual(after["right_counts"], before["right_counts"])
        wire = fixture.wire
        reads = {wire.HELLO, wire.SYNC, wire.PROFILE_QUERY, wire.FEEDBACK_QUERY}
        self.assertTrue(all(request.kind in reads for request in self.port.requests))

    def press_key(self, r, count=3):
        self.c.sdk_key(1)
        for _ in range(count):
            self.port.advance(20)
            r.tick(self.frame())
        self.c.sdk_key(0)
        for _ in range(4):
            self.port.advance(20)
            r.tick(self.frame())

    def test_physical_key_yaw_only_and_original_timestamps(self):
        r = self.runner()
        self.assertFalse(self.plan.steps)
        self.press_key(r)
        self.assertEqual(self.board.read_status().match_state, MatchState.RUNNING)
        self.port.advance(20)
        frame = self.frame(10)
        r.tick(frame)
        f = self.board.read_feedback()
        self.assertLess(f.requested_left_mm_s, 0)
        self.assertGreater(f.requested_right_mm_s, 0)
        command = next(
            e for e in reversed(self.events) if e["event"] == "wheel_command"
        )
        self.assertEqual(
            (command["seq"], command["captured_ms"]),
            (f.last_action_seq, frame.captured_ms),
        )
        self.assertLessEqual(command["called_ms"], command["received_at_ms"])
        seq = f.last_action_seq
        self.port.advance(20)
        r.tick(frame)
        self.assertEqual(self.board.read_feedback().last_action_seq, seq)
        self.port.advance(55)
        r.tick(frame)
        self.assertEqual(self.board.read_feedback().requested_left_mm_s, 0)
        self.plan.action = Intent("drive", 0.08, 0, "unexpected forward")
        self.port.advance(10)
        r.tick(self.frame())
        self.assertEqual(self.board.read_feedback().requested_right_mm_s, 0)
        decisions = [e for e in self.events if e["event"] == "decision"]
        self.assertEqual(decisions[-1]["scene"]["captured_ms"], self.port.now())
        self.assertEqual(decisions[-1]["intent"]["kind"], "drive")
        r.shutdown()
        self.assertEqual(self.board.read_status().stop_reason, StopReason.REMOTE)

    def test_servo_delivers_with_target_echo_until_visual_verification(self):
        self.plan.action = Intent("deliver", reason="clear")
        r = self.runner(actuator=True)
        self.press_key(r)
        for _ in range(95):
            self.port.advance(20)
            r.tick(self.frame())
            if self.plan.completions:
                break
        self.assertEqual(self.plan.completions, 1)
        phases = [e["phase"] for e in self.events if e["event"] == "pusher_phase"]
        self.assertEqual(phases, ["home", "extend", "retract", "verify_stow", "done"])
        self.assertTrue(self.board.read_feedback().pusher_stowed)
        self.assertEqual(self.plan.score, 0)
        self.assertEqual(sum(e["event"] == "delivery_finished" for e in self.events), 1)

    def test_real_policy_mask_to_c_servo_to_confirmed_first_green(self):
        # Known synthetic final approach. Only the pixels, servo mechanics and board I/O are
        # simulated: use the production policy, timing, UART codec, C foreground and STS parser.
        import runpy

        from rescue_vision.geometry import GroundMap
        from rescue_vision.mission import Mission, MissionConfig

        world = runpy.run_path(str(ROOT / "maixcam2/examples/replay/generate.py"))
        policy = Mission(
            MissionConfig.from_dict(world["MISSION"]),
            GroundMap.from_dict(world["GROUND"]),
        )
        pose = (1.231, 1.45, 0.0)
        self.c.sdk_boot_with_servo()
        # Observe only the runtime's own UART traffic. Additional SDK reads would consume
        # odometry samples and violate the foreground scheduler's single-owner contract.
        feedback = []
        read_feedback = self.board.read_feedback

        def observed_feedback():
            result = read_feedback()
            feedback.append(result)
            return result

        self.board.read_feedback = observed_feedback
        r = MatchRunner(
            self.board,
            policy,
            RuntimeConfig(
                0.16, 550, 1500, start_pose=pose, expected_profile_sha256="a5" * 32
            ),
            log=self.events.append,
        )
        r.start()
        for i in range(65):
            if i == 55:
                self.c.sdk_key(1)
            if i == 59:
                self.c.sdk_key(0)
            self.port.advance(20)
            r.tick(self.frame() if i < 60 else None)
        self.assertEqual(self.board.read_status().match_state, MatchState.RUNNING)
        x, furthest = 1.361, 0.0
        for i in range(95):
            self.port.advance(20)
            f = feedback[-1]
            if f.push_position_ticks is not None and f.push_position_ticks > 700:
                # 700 ticks is the initial parked fixture, 500..1800 its calibrated stroke.
                # Forward contact moves a ground block. Retraction leaves the block on the floor.
                furthest = max(
                    furthest, min(1.0, (f.push_position_ticks - 500) / (1300 * 0.55))
                )
            x = min(x + 0.018, 1.361 + 0.129 * furthest)
            data = world["frame"](
                100 + i, pose, [("green", (x, 1.45))], occluded=x > 1.434
            )
            data["captured_ms"] = self.port.now()
            result = r.tick(Scene.from_dict(data))
            self.assertIsNone(result)
            if policy.score:
                break
        self.assertEqual(policy.score, 5)
        self.assertEqual(len(policy.deliveries), 1)
        self.assertTrue(self.board.read_feedback().pusher_stowed)
        events = [e["event"] for e in self.events]
        self.assertEqual(events.count("delivery_finished"), 1)
        self.assertTrue(
            any(
                e["event"] == "decision" and e["score"] == 5
                for e in self.events[events.index("delivery_finished") + 1 :]
            )
        )

    def test_stale_or_hazard_during_delivery_stops_without_replaying_actuator(self):
        for stale in (False, True):
            with self.subTest(stale=stale):
                self.setUp()
                self.plan.action = Intent("deliver", reason="at dock")
                r = self.runner(actuator=True)
                self.press_key(r)
                self.assertIsNotNone(r._delivery)
                self.port.advance(10)
                self.plan.action = Intent("hold", reason="hazard entered push corridor")
                result = r.tick(self.frame(85 if stale else 0))
                self.assertEqual(result, "delivery_aborted")
                self.assertEqual(
                    self.board.read_status().stop_reason, StopReason.REMOTE
                )
                self.assertEqual(self.plan.completions, 0)

    def test_relocation_retains_session_and_requires_a_new_frame(self):
        r = self.runner()
        self.press_key(r)
        session = self.board.session
        self.reposition = (1.0, 2.0, 0.5)
        self.port.advance(20)
        frame = self.frame(5)
        r.tick(frame)
        self.assertEqual(self.board.session, session)
        self.assertEqual(self.plan.moves, 1)
        r.tick(frame)
        self.assertEqual(self.board.read_feedback().requested_left_mm_s, 0)
        self.port.advance(20)
        r.tick(self.frame())
        self.assertAlmostEqual(self.plan.steps[-1][1][0], 1.0)

    def test_independent_landmark_fix_after_pose_loss_requires_new_stationary_frames(
        self,
    ):
        from types import SimpleNamespace

        class Landmarks:
            def reset(self):
                self.seen = []

            def observe(self, frame):
                self.seen.append(frame.frame_id)
                if len(self.seen) >= 3:
                    return SimpleNamespace(
                        pose=(1.3, 1.4, 0.1), captured_ms=frame.captured_ms
                    )

        loc = Landmarks()
        r = self.runner(actuator=True, localizer=loc)
        self.press_key(r)
        r.request_relocalization()
        self.port.advance(20)
        first = self.frame()
        r.tick(first)
        for _ in range(3):
            self.port.advance(5)
            r.tick(first)
        self.assertEqual(self.plan.moves, 0)
        for _ in range(6):
            self.port.advance(20)
            r.tick(self.frame())
        events = [e for e in self.events if e["event"] == "relocated"]
        self.assertEqual(
            [(e["source"], e["pose"]) for e in events], [("landmarks", [1.3, 1.4, 0.1])]
        )
        self.assertEqual(self.plan.moves, 1)
        self.assertAlmostEqual(self.plan.steps[-1][1][0], 1.3)

    def test_level_lift_and_small_odometry_drift_with_surveyed_landmarks(self):
        import runpy

        from rescue_vision.geometry import GroundMap
        from rescue_vision.localizer import LandmarkLocalizer

        world = runpy.run_path(str(ROOT / "maixcam2/examples/replay/generate.py"))
        anchors = {
            label: world["rect_points"](1.425, y - 0.16, 1.72, y + 0.16)
            for label, y in (("red_supply", 1.45), ("red_medical", 1.79))
        }
        loc = LandmarkLocalizer.from_dict(
            {"anchors": anchors}, GroundMap.from_dict(world["GROUND"])
        )
        self.plan.action = Intent("hold", reason="survey")
        r = self.runner(actuator=True, localizer=loc)
        self.press_key(r)
        actual = (1.01, 1.54, 0.19)
        for i in range(65):
            # The new location is reached with wheels stopped and board level. Later,
            # small measurement differences must not repeatedly reset target identity.
            if i == 37:
                actual = (1.05, 1.54, 0.22)
            self.port.advance(20)
            self.n += 1
            data = world["frame"](self.n, actual)
            data["captured_ms"] = self.port.now()
            data["detections"].append(
                world["detection"]("red_medical", (1.40, 1.79), actual)
            )
            r.tick(Scene.from_dict(data))
        events = [e for e in self.events if e["event"] == "relocated"]
        self.assertEqual(len(events), 1)
        self.assertEqual(events[0]["source"], "landmark_disagreement")
        self.assertAlmostEqual(events[0]["pose"][0], 1.01)
        self.assertEqual(self.plan.moves, 1)

    def test_bench_yaw_accepts_inverted_board_without_world_projection(self):
        cfg = RuntimeConfig(
            0.16, 550, 1500, level_gravity_mg=(0, 0, -1000), drive_only=True
        )
        r = self.runner(runtime=cfg)
        self.press_key(r)
        self.assertGreater(self.board.read_feedback().requested_right_mm_s, 0)

    def test_start_lane_uses_own_tilt_then_returns_to_field_policy(self):
        class Lane:
            active = True

            def __init__(self):
                self.angles = []

            def step(self, frame, pose, now_ms, remaining_ms, tilt_deg):
                self.angles.append(tilt_deg)
                return Intent("hold", reason="checked speed bump")

            def cancel(self):
                self.active = False

        import math
        from dataclasses import replace

        lane = Lane()
        t = math.radians(20)
        cfg = RuntimeConfig(
            0.16,
            550,
            1500,
            expected_profile_sha256="a5" * 32,
            level_gravity_mg=(1000 * math.sin(t), 0, 1000 * math.cos(t)),
        )
        r = self.runner(actuator=True, runtime=cfg, start_lane=lane)
        self.press_key(r)
        self.assertTrue(lane.angles)
        self.assertAlmostEqual(lane.angles[-1], 20)
        self.assertFalse(self.plan.steps)
        self.assertFalse(any(e["event"] == "pose_lost" for e in self.events))
        self.assertTrue(any(e["event"] == "start_lane_decision" for e in self.events))
        # The simulated board is level as the final crossing frame returns control.
        r.config = replace(cfg, level_gravity_mg=(0, 0, 1000))

        def finish(*args):
            lane.cancel()

        lane.step = finish
        self.port.advance(20)
        r.tick(self.frame())
        self.assertTrue(any(e["event"] == "start_lane_finished" for e in self.events))
        self.assertEqual(len(self.plan.steps), 1)

    def test_long_physical_key_services_setup_without_wheel_commands(self):
        r = self.runner(actuator=True)
        self.press_key(r, count=105)
        for _ in range(50):
            self.port.advance(20)
            r.tick(self.frame())
            if any(e["event"] == "setup_release" for e in self.events):
                break
        self.assertTrue(any(e["event"] == "setup_home" for e in self.events))
        self.assertTrue(any(e["event"] == "setup_release" for e in self.events))
        self.assertEqual(self.board.read_feedback().requested_left_mm_s, 0)
        for _ in range(5):
            self.port.advance(20)
            r.tick(self.frame())
        self.assertEqual(self.board.read_status().match_state, MatchState.READY)

    def test_commissioned_rehearsal_controls_only_wheels_and_records_physical_stop(
        self,
    ):
        class Policy(Planner):
            minimum_clearance_m = 0.18

            def __init__(self):
                super().__init__(Intent("drive", 0.04, 0, "observed ground"))
                self.visits = []
                self.samples = []

            def set_wheel_feedback(self, confirmed):
                self.samples.append(confirmed)

            def step(self, *args):
                if self.action.kind == "hold" and self.samples[-1] and not self.visits:
                    self.visits.append({"label": "green", "zone": "red_supply"})
                return super().step(*args)

        self.plan = Policy()
        self.c.sdk_boot_rehearsal()
        cfg = RuntimeConfig(
            0.16, 1, 1000, rehearsal=True, expected_profile_sha256="5a" * 32
        )
        r = self.runner(runtime=cfg)
        self.press_key(
            r, count=105
        )  # A long press cannot request preparation or a servo home.
        self.assertEqual(self.board.read_status().match_state, MatchState.READY)
        self.press_key(r)
        self.assertGreater(self.board.read_feedback().requested_left_mm_s, 0)
        self.plan.action = Intent("hold", reason="confirm endpoint")
        for _ in range(4):
            self.port.advance(20)
            r.tick(self.frame())
        self.assertTrue(any(e["event"] == "rehearsal_visit" for e in self.events))
        decisions = [e for e in self.events if e["event"] == "decision"]
        self.assertIn(False, [e["stationary"] for e in decisions])
        self.assertEqual(decisions[-1]["minimum_clearance_m"], 0.18)
        self.plan.action = Intent("deliver", reason="invalid rehearsal policy output")
        self.port.advance(20)
        r.tick(self.frame())
        self.assertEqual(self.board.read_feedback().requested_right_mm_s, 0)
        self.assertFalse(any(f.kind == fixture.wire.PUSH for f in self.port.requests))

    def test_field_mode_and_digest_must_match_before_any_control(self):
        for boot, rehearsal, digest in (
            (self.c.sdk_boot_with_servo, True, "a5" * 32),
            (self.c.sdk_boot_rehearsal, True, "ff" * 32),
            (self.c.sdk_boot_rehearsal, False, "5a" * 32),
        ):
            with self.subTest(rehearsal=rehearsal, digest=digest):
                self.setUp()
                boot()
                cfg = RuntimeConfig(
                    0.16, 1, 1000, rehearsal=rehearsal, expected_profile_sha256=digest
                )
                with self.assertRaises(ValueError):
                    MatchRunner(self.board, self.plan, cfg).start()
                self.assertFalse(
                    any(
                        f.kind
                        in (
                            fixture.wire.PUSH,
                            fixture.wire.WHEELS,
                            fixture.wire.VISION_READY,
                        )
                        for f in self.port.requests
                    )
                )

    def test_camera_exception_closes_running_board(self):
        class Source:
            def __init__(source):
                source.i = 0

            def latest(source):
                source.i += 1
                if source.i == 57:
                    self.c.sdk_key(1)
                if source.i == 61:
                    self.c.sdk_key(0)
                if source.i > 68:
                    raise RuntimeError("NPU failed")
                return self.frame()

        with self.assertRaisesRegex(RuntimeError, "NPU failed"):
            run_match(
                self.board,
                self.plan,
                Source(),
                RuntimeConfig(0.16, 550, 1500, drive_only=True),
                sleep_ms=self.port.advance,
            )
        self.assertEqual(self.board.read_status().stop_reason, StopReason.REMOTE)


class _SequenceSource:
    """Expose a fixed three-frame burst without relying on host scheduling speed."""

    def __init__(self, start_burst, burst_published, finish):
        self.n = 0
        self.start_burst = start_burst
        self.burst_published = burst_published
        self.finish = finish

    def read(self):
        if self.n == 1:
            self.start_burst.wait(5)
        if self.n == 4:
            # The producer calls read again only after publishing the fourth frame.
            self.burst_published.set()
            self.finish.wait(5)
            return None
        self.n += 1
        return scene(self.n, self.n)


class _BlockedSource:
    def read(self):
        time.sleep(60)


class WorkerTest(unittest.TestCase):
    def test_spawn_latest_overwrites_without_queueing(self):
        ctx = multiprocessing.get_context("spawn")
        start, published, finish = ctx.Event(), ctx.Event(), ctx.Event()
        with VisionWorker(partial(_SequenceSource, start, published, finish)) as worker:
            until = time.monotonic() + 5
            first = None
            while first is None and time.monotonic() < until:
                first = worker.latest()
                time.sleep(0.01)
            self.assertIsNotNone(first)
            self.assertEqual(first.frame_id, 1)
            start.set()
            try:
                self.assertTrue(
                    published.wait(5), "vision producer did not publish the burst"
                )
                self.assertEqual(worker.latest().frame_id, 4)
            finally:
                finish.set()

    def test_hung_native_worker_exits_and_never_blocks_uart_reader(self):
        with VisionWorker(_BlockedSource) as worker:
            time.sleep(0.1)
            self.assertIsNone(worker.latest())
            started = time.monotonic()
        self.assertLess(time.monotonic() - started, 3)


if __name__ == "__main__":
    unittest.main()
