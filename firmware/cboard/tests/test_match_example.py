"""Rehearse the published delivery example, including separate wheel/pusher authority."""

import importlib.util
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import host as sdk
from host import rescue_link as wire
from host.telemetry import Ack, FeedbackFlag, PushAction, RequestType, decode_telemetry

# The installable rescue_cboard package maps to host/. Test its public entry points in place.
spec = importlib.util.spec_from_file_location("tested_match_io", ROOT / "examples" / "match_io.py")
example = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {"rescue_cboard": sdk}):
    spec.loader.exec_module(example)


class MatchExampleTest(unittest.TestCase):
    def setUp(self):
        self.now = 1000
        self.board = Mock(spec=sdk.CBoard)
        self.board.session = 17
        self.board.now_ms.side_effect = lambda: self.now
        self.board.supports.return_value = True
        self.board.profile = SimpleNamespace(push_calibrated=True)
        base = wire.Frame(wire.FEEDBACK, 17, 1, payload=bytes(wire.LENGTHS[wire.FEEDBACK]))
        self.feedback = replace(decode_telemetry(base, self.now), left_mm_s=0, right_mm_s=0)
        self.board.read_feedback.side_effect = lambda: self.feedback
        self.delivery = example.SingleDelivery(650, stage_timeout_ms=200)
        self.sequence = 30
        for method in (self.board.home_pusher, self.board.position_pusher, self.board.retract_pusher):
            method.side_effect = self.new_ack

    def new_ack(self, *args, **kwargs):
        self.sequence += 1
        return Ack(session=self.board.session, seq=self.sequence, received_at_ms=self.now,
                   request_type=RequestType.PUSH, result=sdk.AckResult.OK)

    def tick(self, ms=20):
        self.now += ms
        return self.delivery.tick(self.board, observed_at_ms=self.now - 5)

    def report_complete(self, action, first_ack, leased=True):
        flags = FeedbackFlag.PUSH_COMPLETE
        if leased:
            flags |= FeedbackFlag.PUSH_LEASE
        self.feedback = replace(self.feedback, flags=flags, push_action=action,
                                push_started_seq=first_ack.seq)

    def test_home_extend_retract_release_then_confirm_stow(self):
        self.feedback = replace(self.feedback, left_mm_s=-22)
        self.assertFalse(self.tick())
        self.assertEqual(self.delivery.phase, "brake")
        self.feedback = replace(self.feedback, left_mm_s=0)
        self.tick()
        self.assertEqual(self.delivery.phase, "home")
        ticks = 2
        for phase, action, method in (
                ("home", PushAction.HOME, self.board.home_pusher),
                ("extend", PushAction.POSITION, self.board.position_pusher),
                ("retract", PushAction.POSITION, self.board.retract_pusher)):
            self.assertEqual(self.delivery.phase, phase)
            first = self.delivery.first_ack
            args = (650,) if phase == "extend" else ()
            method.assert_called_with(*args, observed_at_ms=self.now - 5)
            # A different move, or a finished move whose lease has expired, must not advance.
            self.report_complete(action, replace(first, seq=first.seq - 1))
            self.tick()
            self.report_complete(action, first, leased=False)
            self.tick()
            self.assertEqual(self.delivery.first_ack, first)
            self.assertEqual(self.delivery.phase, phase)
            self.assertEqual(method.call_count, 3)
            self.report_complete(action, first)
            self.tick()
            self.assertEqual(method.call_count, 3)
            ticks += 3
        self.assertEqual(self.delivery.phase, "verify_stow")
        self.board.release_pusher.assert_called_once_with()
        self.assertFalse(self.tick())
        self.feedback = replace(self.feedback, flags=FeedbackFlag.PUSHER_STOWED)
        self.assertFalse(self.tick())
        self.feedback = replace(self.feedback, flags=FeedbackFlag.PUSHER_STOWED | FeedbackFlag.WHEELS_PERMITTED)
        self.assertTrue(self.tick())
        self.assertTrue(self.tick())   # DONE has no serial side effects
        self.assertEqual(self.board.hold.call_count, ticks + 3)
        self.assertEqual(self.board.read_feedback.call_count, ticks + 3)
        self.board.emergency_stop.assert_not_called()

    def test_foreign_push_or_session_prevents_actuation(self):
        self.feedback = replace(self.feedback, flags=FeedbackFlag.PUSH_LEASE)
        with self.assertRaises(RuntimeError):
            self.tick()
        self.board.home_pusher.assert_not_called()
        self.board.hold.assert_called_once()
        self.delivery = example.SingleDelivery(650, 200)
        self.feedback = replace(self.feedback, flags=FeedbackFlag(0))
        self.tick()
        self.board.session = 97
        with self.assertRaisesRegex(RuntimeError, "session changed"):
            self.tick()
        self.assertEqual(self.board.hold.call_count, 2)
        self.assertEqual(self.board.home_pusher.call_count, 1)

    def test_missing_profile_or_capability_prevents_even_zero_heartbeat(self):
        for capable, calibrated in ((False, True), (True, False)):
            with self.subTest(capable=capable, calibrated=calibrated):
                self.delivery = example.SingleDelivery(650, 200)
                self.board.supports.return_value = capable
                self.board.profile.push_calibrated = calibrated
                with self.assertRaises(RuntimeError):
                    self.tick()
                self.board.hold.assert_not_called()
                self.board.read_feedback.assert_not_called()

    def test_expired_wheel_lease_stops_this_tick_before_pusher_command(self):
        self.tick()
        self.board.home_pusher.reset_mock()
        self.board.hold.side_effect = sdk.CommandRejected(wire.WHEELS, sdk.AckResult.STATE, 66, 17)
        with self.assertRaises(sdk.CommandRejected) as deny:
            self.tick()
        self.assertEqual(deny.exception.request_kind, wire.WHEELS)
        self.board.read_feedback.assert_called_once()
        self.board.home_pusher.assert_not_called()

    def test_pusher_rejection_and_unconfirmed_ack_reach_planner_without_replay(self):
        for err in (sdk.CommandRejected(wire.PUSH, sdk.AckResult.UNAVAILABLE, 6, 17),
                    sdk.OutcomeUnknown(wire.PUSH, 6, 17)):
            with self.subTest(error=type(err).__name__):
                self.delivery = example.SingleDelivery(650, 200)
                self.board.home_pusher.reset_mock()
                self.board.home_pusher.side_effect = err
                with self.assertRaises(type(err)):
                    self.tick()
                self.board.home_pusher.assert_called_once_with(observed_at_ms=self.now - 5)
                self.assertIsNone(self.delivery.first_ack)
                self.assertEqual(self.delivery.phase, "failed")
                with self.assertRaises(RuntimeError):
                    self.tick()
                self.board.home_pusher.assert_called_once()
                self.board.position_pusher.assert_not_called()

    def test_stage_timeout_at_boundary_sends_terminal_stop(self):
        self.tick()
        self.board.reset_mock()
        with self.assertRaises(TimeoutError):
            self.tick(200)
        self.board.emergency_stop.assert_called_once()
        self.board.hold.assert_not_called()
        self.board.home_pusher.assert_not_called()

    def test_slow_feedback_cannot_authorize_push_after_stage_timeout(self):
        self.delivery = example.SingleDelivery(650, stage_timeout_ms=25)
        self.tick()  # brake complete; initial HOME was accepted before the deadline
        self.board.home_pusher.reset_mock()

        def slow_read():
            self.now += 8
            return self.feedback
        self.board.read_feedback.side_effect = slow_read
        with self.assertRaises(TimeoutError):
            self.tick(20)
        self.board.emergency_stop.assert_called_once()
        self.board.home_pusher.assert_not_called()


if __name__ == "__main__":
    unittest.main()
