"""Match-facing Python calls on the actual C foreground, devices, controller and wire codec.

Only the clock, board pins, UART byte queues and sensors are simulated. No board, serial
package, Arm compiler, or previous checkout is needed. The legacy case emulates the
older WELCOME capability mask on the wire and forbids extension requests.
"""

import ctypes as ct
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from host import (AckResult, Capability, CBoard, CommandRejected, Geometry, MatchState,
                  OutcomeUnknown, Pose, ReplyTimeout, UnsupportedFeature)
from host import rescue_link as wire
from host.telemetry import StopReason


def load_fixture(tmp):
    filename = str(Path(tmp) / ("fixture.dylib" if sys.platform == "darwin" else "fixture.so"))
    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-shared", "-fPIC", "-I", str(ROOT / "include"), "-o", filename,
                    str(ROOT / "tests" / "sdk_board_fixture.c"),
                    *(str(ROOT / "src" / f"{name}.c") for name in ("app", "control", "link", "devices")),
                    "-lm"], check=True)
    fixture = ct.CDLL(filename)
    for name, args, result in (
            ("sdk_boot", [ct.c_int], None), ("sdk_tick", [ct.c_uint], None),
            ("sdk_boot_guide", [], None), ("sdk_guide_pulse", [], ct.c_uint),
            ("sdk_boot_rehearsal", [], None), ("sdk_boot_with_servo", [], None), ("sdk_home_override", [ct.c_int], None),
            ("sdk_millis", [], ct.c_uint32), ("sdk_key", [ct.c_int], None),
            ("sdk_turn", [ct.c_int, ct.c_int], None),
            ("sdk_read", [ct.c_void_p, ct.c_size_t], ct.c_size_t),
            ("sdk_write", [ct.c_void_p, ct.c_size_t], ct.c_size_t)):
        function = getattr(fixture, name)
        function.argtypes, function.restype = args, result
    return fixture


class BoardSerial:
    """Transfer fragments, with optional single-frame loss or v1.0 capability mask."""

    def __init__(self, fixture):
        self.c = fixture
        self.c.sdk_boot(1)
        self.time = 50_000  # independent monotonic host time; the board starts just before wrap
        self.read_buffer = bytearray()
        self.requests = []
        self.host_decoder = wire.Decoder()
        self.board_decoder = wire.Decoder()
        self.drop_once = None
        self.legacy = False

    def now(self):
        return self.time

    def advance(self, ms):
        self.c.sdk_tick(ms)
        self.time += ms

    def write(self, data):
        part = data[:7]
        n = self.c.sdk_write(part, len(part))
        requests = self.host_decoder.feed(part[:n])
        if self.legacy:
            assert all(f.kind not in (wire.PROFILE_QUERY, wire.FEEDBACK_QUERY, wire.STATUS_QUERY)
                       for f in requests)
        self.requests.extend(requests)
        return n

    @property
    def in_waiting(self):
        buffer = ct.create_string_buffer(1024)
        n = self.c.sdk_read(buffer, len(buffer))
        passthrough = (not self.legacy and self.drop_once is None
                       and not self.board_decoder.block and not self.board_decoder.discard)
        if n and passthrough:
            # Unaltered production wire bytes. Includes fragments and coalesced responses.
            self.read_buffer.extend(buffer.raw[:n])
        elif n:
            for frame in self.board_decoder.feed(buffer.raw[:n]):
                if frame.kind == self.drop_once:
                    self.drop_once = None
                    continue
                if self.legacy and frame.kind == wire.WELCOME:
                    nonce, caps, lease = struct.unpack("<IIH", frame.payload)
                    data = struct.pack("<IIH", nonce, caps & ~int(Capability.EXTENDED_CONTROL | Capability.IDENTITY), lease)
                    frame = wire.Frame(frame.kind, frame.session, frame.seq, frame.deadline_ms, data)
                self.read_buffer.extend(wire.encode(frame))
        return len(self.read_buffer)

    def read(self, count):
        count = min(count, 17)
        chunk = bytes(self.read_buffer[:count])
        del self.read_buffer[:count]
        return chunk


class SdkFirmwareTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.tmp.cleanup)
        cls.c = load_fixture(cls.tmp.name)

    def setUp(self):
        self.port = BoardSerial(self.c)
        self.board = CBoard(self.port, geometry=Geometry(.16, .1885, .1885),
                            clock_ms=self.port.now, sleep_ms=self.port.advance, timeout_ms=20)

    def start_by_key(self):
        self.board.connect()
        for _ in range(26):
            self.port.advance(40)
            self.board.poll()
        self.port.advance(10)
        self.assertEqual(self.board.read_status().match_state, MatchState.READY)
        self.c.sdk_key(1)
        self.port.advance(40)
        if self.board.supports(Capability.IDENTITY) and self.board.read_identity().mode in ("match", "rehearsal"):
            self.board.vision_ready(observed_at_ms=self.port.now())
        self.c.sdk_key(0)
        self.port.advance(28)
        self.assertEqual(self.board.wait_for_start(80).match_state, MatchState.RUNNING)

    def test_field_launch_requires_same_session_live_image_and_fresh_stowed_mechanism(self):
        self.c.sdk_boot_with_servo()
        self.board.connect()
        ident = self.board.read_identity()
        self.assertEqual((ident.mode, ident.profile_sha256), ("match", "a5"*32))
        self.port.advance(1100)
        def key_press():
            self.c.sdk_key(1)
            self.port.advance(35)
            self.c.sdk_key(0)
            self.port.advance(35)
            return self.board.read_status().match_state
        self.assertEqual(key_press(), MatchState.READY)
        self.board.vision_ready(observed_at_ms=self.port.now())
        self.port.advance(151)
        self.assertEqual(key_press(), MatchState.READY)
        self.board.vision_ready(observed_at_ms=self.port.now())
        self.board.reconnect()
        self.assertEqual(key_press(), MatchState.READY)
        self.c.sdk_home_override(0)
        self.board.vision_ready(observed_at_ms=self.port.now())
        self.assertEqual(key_press(), MatchState.READY)
        self.c.sdk_home_override(-1)
        self.port.advance(35)
        self.board.vision_ready(observed_at_ms=self.port.now())
        self.assertEqual(self.board.read_status().match_state, MatchState.READY)
        self.assertEqual(key_press(), MatchState.RUNNING)
        self.assertEqual(self.board.read_feedback().requested_left_mm_s, 0)
        self.assertEqual(self.board.host_rx_bad_frames, 0)

    def test_capabilities_clock_profile_and_electrical_diagnostics(self):
        welcome = self.board.connect()
        self.assertTrue(welcome.session)
        self.assertTrue(self.board.supports(Capability.TB6612 | Capability.EXTENDED_CONTROL))
        self.assertFalse(self.board.supports(Capability.PUSHER))
        profile = self.board.profile
        self.assertTrue(profile.config_valid)
        self.assertEqual((profile.max_wheel_mm_s, profile.max_pwm_permille,
                          profile.control_period_ms, profile.status_period_ms), (100, 100, 10, 40))
        self.assertEqual(profile.left_counts_per_turn, 56000)
        for _ in range(26):
            self.port.advance(40)
            self.board.poll()
        self.port.advance(13)
        self.assertEqual(self.board.read_status().match_state, MatchState.READY)
        self.assertEqual(self.board.read_diagnostics().battery_raw, 1650)
        self.assertEqual(self.board.read_auxiliary().gyro_mrad_s, (0, 0, 0))
        self.assertIsNone(self.board.read_servo().model)
        self.assertIsNone(self.board.read_status().battery_mv)
        captured = self.board.read_feedback()
        self.assertIsNotNone(captured.encoder_ms)
        self.assertNotEqual(captured.encoder_ms, captured.board_ms)
        self.assertEqual(captured.encoder_ms, captured.gyro_ms)
        self.assertEqual(captured.gyro_ms, captured.accel_ms)
        sync = self.board.sync_clock()
        before, after = sync.host_interval(captured.encoder_ms, now_ms=self.port.now())
        self.assertLessEqual(before, self.port.now())
        self.assertGreaterEqual(after, self.port.now() - 15)
        with self.assertRaises(CommandRejected) as denied:
            self.board.set_wheel_speeds(20, 20, observed_at_ms=self.port.now())
        self.assertEqual(denied.exception.result, AckResult.STATE)

    def test_physical_start_wheels_twist_hold_and_terminal_stop(self):
        self.start_by_key()
        ack = self.board.set_wheel_speeds(-40, 55, observed_at_ms=self.port.now())
        feedback = self.board.read_feedback()
        self.assertTrue(ack.accepted)
        self.assertEqual((feedback.last_action_seq, feedback.last_action_kind), (ack.seq, wire.WHEELS))
        self.assertEqual((feedback.requested_left_mm_s, feedback.requested_right_mm_s), (-40, 55))
        self.assertTrue(feedback.wheel_lease_active)
        self.assertLessEqual(feedback.wheel_lease_ms, 100)
        self.board.set_twist(.04, .25, observed_at_ms=self.port.now())
        feedback = self.board.read_feedback()
        self.assertEqual((feedback.requested_left_mm_s, feedback.requested_right_mm_s), (20, 60))
        self.board.hold()
        self.assertTrue(self.board.read_feedback().wheel_lease_active)
        for call in (self.board.home_pusher, lambda **kw: self.board.position_pusher(500, **kw),
                     self.board.retract_pusher):
            with self.assertRaises(CommandRejected) as denied:
                call(observed_at_ms=self.port.now())
            self.assertEqual(denied.exception.result, AckResult.UNAVAILABLE)
        with self.assertRaises(CommandRejected) as denied:
            self.board.release_pusher()
        self.assertEqual(denied.exception.result, AckResult.UNAVAILABLE)
        receipt = self.board.emergency_stop()
        self.assertTrue(receipt.accepted)
        self.port.advance(1)
        stopped = self.board.read_status()
        self.assertEqual((stopped.match_state, stopped.stop_reason), (MatchState.STOPPED, StopReason.REMOTE))
        self.assertFalse(self.board.read_feedback().wheel_lease_active)

    def test_business_reads_and_session_scoped_geometry_with_wheel_only_profile(self):
        board = self.board
        manual = board.geometry
        board.connect()
        board_geometry = board.use_board_geometry(.16)
        self.assertEqual((board_geometry.track_m, board_geometry.left_circumference_m,
                          board_geometry.right_circumference_m), (.16, .1885, .1885))
        self.assertEqual((board_geometry.left_counts_per_turn, board_geometry.right_counts_per_turn),
                         (56000, 56000))
        self.assertIsNot(board_geometry, manual)
        for _ in range(26):
            self.port.advance(40)
            board.poll()
        self.c.sdk_turn(17, 22)
        self.port.advance(12)
        wheels = board.read_wheels()
        self.assertEqual((wheels.left_counts, wheels.right_counts), (17, 22))
        self.assertEqual(wheels.encoder_ms, wheels.feedback.encoder_ms)
        imu = board.read_imu()
        self.assertEqual((imu.gyro_z_mrad_s, imu.raw_gyro_mrad_s), (0, (0, 0, 0)))
        self.assertAlmostEqual(imu.accel_mg[2], 1000, delta=1)
        self.assertIsNone(imu.magnetic_ut)
        power = board.read_power()
        self.assertEqual(power.battery_raw, 1650)
        self.assertIsNone(power.battery_mv)
        self.assertEqual(power.ads_raw, (None, None, None, None))
        pusher = board.read_pusher()
        self.assertIsNone(pusher.position_ticks)
        self.assertIsNone(pusher.model)
        self.assertIsNone(pusher.current_ma)
        self.assertIsNone(pusher.home_active)
        self.assertNotEqual(board.reconnect().session, wheels.status.session)
        self.assertIs(board.geometry, manual)
        self.assertIsNone(board.odometry)

    def test_calibrated_servo_under_real_app_and_protocol(self):
        self.c.sdk_boot_with_servo()
        self.start_by_key()
        board = self.board
        self.assertTrue(board.profile.push_calibrated)
        self.assertEqual((board.profile.home_ticks, board.profile.end_ticks), (500, 1800))
        self.assertTrue(board.supports(Capability.PUSHER | Capability.HOME_SWITCH))
        self.assertEqual(board.read_servo().model, 401)
        board.hold()
        with self.assertRaises(CommandRejected) as unhomed:
            board.position_pusher(600, observed_at_ms=self.port.now())
        self.assertEqual(unhomed.exception.result, AckResult.STATE)

        def move_and_confirm(method, expected_ticks):
            first = method(observed_at_ms=self.port.now())
            # Check an active operation after renewals. Each renewal has its own request sequence.
            for _ in range(30):
                self.port.advance(15)
                board.hold()
                renewed = method(observed_at_ms=self.port.now())
                self.assertNotEqual(first.seq, renewed.seq)
                f = board.read_feedback()
                self.assertEqual(f.push_started_seq, first.seq)
                self.assertTrue(f.push_lease_active)
                if f.completed_for(first):
                    self.assertFalse(f.completed_for(renewed))
                    self.assertEqual(f.push_position_ticks, expected_ticks)
                    return f
            self.fail("the simulated actuator never reached the commanded physical position")

        self.assertTrue(move_and_confirm(board.home_pusher, 500).homed)
        extended = move_and_confirm(lambda **kwargs: board.position_pusher(600, **kwargs), 1280)
        self.assertFalse(extended.wheels_permitted)
        self.assertTrue(move_and_confirm(board.retract_pusher, 500).homed)
        self.assertTrue(board.release_pusher().accepted)
        self.c.sdk_home_override(0)
        self.port.advance(35)
        board.hold()
        unverified = board.read_feedback()
        self.assertTrue(unverified.torque_off_confirmed)
        self.assertFalse(unverified.pusher_stowed)
        with self.assertRaises(CommandRejected) as moving:
            board.set_wheel_speeds(15, 10, observed_at_ms=self.port.now())
        self.assertEqual(moving.exception.result, AckResult.STATE)
        self.c.sdk_home_override(-1)
        self.port.advance(25)
        settled = board.read_feedback()
        self.assertTrue(settled.pusher_stowed and settled.wheels_permitted)
        self.assertTrue(board.set_wheel_speeds(15, 10, observed_at_ms=self.port.now()).accepted)

    def test_compact_servo_requires_long_key_and_loses_authorization_on_timeout(self):
        self.c.sdk_boot_guide()
        board = self.board
        board.connect()
        now = self.port.now
        self.assertTrue(board.supports(Capability.COMPACT_TB6612 | Capability.GUIDE_PWM))
        self.assertFalse(board.supports(Capability.MOTION_ENABLED))
        self.assertEqual(board.read_status().match_state, MatchState.READY)

        def press(duration):
            self.c.sdk_key(1)
            while duration:
                tick = min(duration, 40)
                self.port.advance(tick)
                board.poll()
                duration -= tick
            self.c.sdk_key(0)
            self.port.advance(30)

        press(40)
        self.assertEqual(board.read_status().match_state, MatchState.READY)
        with self.assertRaises(CommandRejected) as disallowed:
            board.set_guide_pulse(1500, observed_at_ms=now())
        self.assertEqual(disallowed.exception.result, AckResult.STATE)
        press(2050)
        self.assertEqual(board.read_status().match_state, MatchState.SETUP)
        with self.assertRaises(CommandRejected) as wheels:
            board.set_wheel_speeds(20, 0, observed_at_ms=now())
        self.assertEqual(wheels.exception.result, AckResult.STATE)
        with self.assertRaises(CommandRejected) as limits:
            board.set_guide_pulse(2000, observed_at_ms=now())
        self.assertEqual(limits.exception.result, AckResult.RANGE)
        ack = board.set_guide_pulse(1450, observed_at_ms=now())
        self.assertEqual(board.read_feedback().last_action_seq, ack.seq)
        self.assertEqual(self.c.sdk_guide_pulse(), 1450)
        self.port.advance(40)
        board.set_guide_pulse(1550, observed_at_ms=now())
        self.assertEqual(self.c.sdk_guide_pulse(), 1550)
        self.c.sdk_key(1)
        self.port.advance(1)
        self.assertEqual(self.c.sdk_guide_pulse(), 0)
        self.port.advance(30)
        self.c.sdk_key(0)
        self.port.advance(30)
        press(2050)
        board.set_guide_pulse(1500, observed_at_ms=now())
        self.port.advance(101)
        self.assertEqual(self.c.sdk_guide_pulse(), 0)
        with self.assertRaises(CommandRejected):
            board.set_guide_pulse(1500, observed_at_ms=now())
        press(2050)
        board.set_guide_pulse(1500, observed_at_ms=now())
        board.set_guide_pulse(0, observed_at_ms=now())
        self.assertEqual(self.c.sdk_guide_pulse(), 0)
        self.assertNotEqual(board.read_status().match_state, MatchState.SETUP)

    def test_same_millisecond_status_refresh_and_stop_cache_invalidation(self):
        self.start_by_key()
        board = self.board
        before = board.read_status()
        # Changing KEY changes the raw input and the terminal state, all in one board millisecond.
        self.c.sdk_key(1)
        after = board.read_status()
        self.assertEqual(before.board_ms, after.board_ms)
        self.assertEqual((before.match_state, after.match_state), (MatchState.RUNNING, MatchState.STOPPED))
        self.assertEqual(board.latest_status().stop_reason, StopReason.KEY)
        self.assertTrue(board.emergency_stop().accepted)
        self.assertIsNone(board.latest_status())
        self.assertEqual(board.read_status().stop_reason, StopReason.KEY)

    def test_push_pair_preserves_first_ack_and_key_ends_run(self):
        self.start_by_key()
        with self.assertRaises(CommandRejected) as denied:
            self.board.push_cycle(500, observed_at_ms=self.port.now())
        self.assertEqual(denied.exception.result, AckResult.UNAVAILABLE)
        fb = self.board.read_feedback()
        wheels = [f for f in self.port.requests if f.kind == wire.WHEELS]
        self.assertEqual(len(wheels), 1)
        self.assertEqual((fb.last_action_seq, fb.requested_left_mm_s, fb.requested_right_mm_s),
                         (wheels[0].seq, 0, 0))
        self.c.sdk_key(1)
        self.port.advance(2)
        stopped = self.board.read_status()
        self.assertEqual((stopped.match_state, stopped.stop_reason), (MatchState.STOPPED, StopReason.KEY))

    def test_locked_image_reports_zero_motion_capability(self):
        self.c.sdk_boot(0)
        self.board.connect()
        self.assertFalse(self.board.supports(Capability.MOTION_ENABLED))
        self.port.advance(60)
        self.assertEqual(self.board.read_status().match_state, MatchState.LOCKED)
        with self.assertRaises(CommandRejected) as denied:
            self.board.hold()
        self.assertEqual(denied.exception.result, AckResult.STATE)

    def test_unknown_command_outcome_and_expiry_without_replay(self):
        self.start_by_key()
        self.port.drop_once = wire.ACK
        with self.assertRaises(OutcomeUnknown) as unknown:
            self.board.set_wheel_speeds(35, 10, observed_at_ms=self.port.now(), lease_ms=100)
        self.assertIsInstance(unknown.exception.__cause__, ReplyTimeout)
        self.assertEqual(sum(f.kind == wire.WHEELS for f in self.port.requests), 1)
        fb = self.board.read_feedback()
        self.assertEqual((fb.last_action_seq, fb.requested_left_mm_s), (unknown.exception.seq, 35))
        self.port.advance(101)
        stopped = self.board.read_status()
        self.assertEqual((stopped.match_state, stopped.stop_reason), (MatchState.STOPPED, StopReason.LEASE))
        self.assertEqual(sum(f.kind == wire.WHEELS for f in self.port.requests), 1)

    def test_reanchor_uses_counts_without_restarting_board_time(self):
        self.start_by_key()
        self.board.hold()
        self.board.read_feedback()
        self.c.sdk_turn(150, 150)
        self.port.advance(20)
        first = self.board.read_feedback()
        self.assertEqual((first.left_counts, first.right_counts), (150, 150))
        self.assertGreater(self.board.odometry.pose.x_m, 0)
        session, elapsed = self.board.session, self.board.read_status().elapsed_ms
        pose = Pose(1.0, 0.5, 0.0)
        self.board.reset_pose(pose)
        self.c.sdk_turn(100, 100)
        self.port.advance(20)
        self.board.read_feedback()
        self.assertAlmostEqual(self.board.odometry.pose.x_m, 1 + 100 * .1885 / 56000)
        self.assertAlmostEqual(self.board.odometry.pose.y_m, .5)
        self.assertEqual(self.board.session, session)
        self.assertGreater(self.board.read_status().elapsed_ms, elapsed)

    def test_lost_welcome_and_board_reboot_recover_only_on_user_request(self):
        self.port.drop_once = wire.WELCOME
        with self.assertRaises(ReplyTimeout):
            self.board.connect()
        welcome = self.board.connect()
        greetings = [f for f in self.port.requests if f.kind == wire.HELLO]
        self.assertEqual(greetings, [greetings[0]] * 2)
        self.c.sdk_boot(1)
        with self.assertRaises(CommandRejected) as denied:
            self.board.read_diagnostics()
        self.assertEqual((denied.exception.result, denied.exception.session), (AckResult.SESSION, 0))
        self.assertEqual(self.board.session, 0)
        self.assertIsNone(self.board.latest_status())
        self.assertNotEqual(self.board.reconnect().session, welcome.session)
        self.assertFalse(any(f.kind in (wire.WHEELS, wire.PUSH) for f in self.port.requests))

    def test_query_after_vision_pause_does_not_return_old_periodic_snapshot(self):
        for legacy in (False, True):
            with self.subTest(legacy=legacy):
                port = BoardSerial(self.c)
                port.legacy = legacy
                board = CBoard(port, clock_ms=port.now, sleep_ms=port.advance, timeout_ms=50)
                board.connect()
                port.advance(1050)  # a backlog of independently numbered periodic STATUS frames
                board.poll()        # just a prefix of the old backlog; host still requires fresh data
                self.assertIsNone(board.latest_status())
                self.assertEqual(board.read_status().match_state, MatchState.READY)
                if legacy:
                    self.assertEqual([f.kind for f in port.requests[-2:]], [wire.SYNC, wire.STATE_QUERY])
                else:
                    self.assertEqual(port.requests[-1].kind, wire.STATUS_QUERY)

    def test_start_wait_caps_clock_resync_at_remaining_wait_budget(self):
        self.board.connect()
        self.port.advance(600)  # sync is due but the caller only has 3 ms
        self.port.drop_once = wire.SYNC_REPLY
        start = self.port.now()
        with self.assertRaises(TimeoutError):
            self.board.wait_for_start(3)
        self.assertEqual(self.port.now() - start, 3)
        self.assertFalse(any(f.kind in (wire.WHEELS, wire.PUSH) for f in self.port.requests))

    def test_wait_for_start_does_not_accept_delayed_running_after_loss(self):
        self.start_by_key()
        # Pause long enough for the first wheel lease and prior clock calibration to lapse.
        # A few early RUNNING broadcasts remain ahead of the actual STOPPED in the UART.
        self.port.advance(1100)
        self.assertIsNone(self.board.latest_status())
        with self.assertRaisesRegex(RuntimeError, "stopped"):
            self.board.wait_for_start(80)
        latest = self.board.latest_status()
        self.assertEqual((latest.match_state, latest.stop_reason), (MatchState.STOPPED, StopReason.LEASE))

    def test_legacy_peer_uses_base_queries_and_commands(self):
        self.port.legacy = True
        self.start_by_key()
        self.assertIsNone(self.board.profile)
        for call in (self.board.read_feedback, self.board.read_profile):
            with self.assertRaises(UnsupportedFeature):
                call()
        self.assertTrue(self.board.hold().accepted)
        self.assertEqual(self.board.read_status().match_state, MatchState.RUNNING)
        self.assertIsNotNone(self.board.read_diagnostics().battery_raw)
        self.assertTrue(self.board.emergency_stop().accepted)


if __name__ == "__main__":
    unittest.main()
