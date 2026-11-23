import json
import unittest

from rescue_vision.inspect_log import inspect


class InspectLogTest(unittest.TestCase):
    def test_ages_links_and_signed_wheels_use_the_correct_denominators(self):
        rows = [
            {
                "event": "decision",
                "session": 3,
                "now_ms": i * 100 + age,
                "scene": {"frame_id": i, "captured_ms": i * 100},
                "intent": {"kind": "drive"},
            }
            for i, age in enumerate((8, 12, 70), 1)
        ]
        rows[0]["event"] = "start_lane_decision"
        ack = {
            "event": "wheel_command",
            "session": 3,
            "frame_id": 3,
            "captured_ms": 300,
            "called_ms": 371,
            "received_at_ms": 376,
            "seq": 19,
        }
        feedback = {
            "event": "feedback",
            "session": 3,
            "last_action_kind": 16,
            "last_action_seq": 19,
            "received_at_ms": 378,
            "wheels_mm_s": [-15, None],
            "requested_mm_s": [-20, 20],
        }
        rows += [
            ack,
            feedback,
            {**feedback, "session": 4},
            {**feedback, "received_at_ms": 900},
            {**feedback, "last_action_kind": 17},
            {**ack, "session": 4, "called_ms": 399, "received_at_ms": 390},
            {"event": "end_log", "dropped": 2},
        ]
        result = inspect(map(json.dumps, rows))
        self.assertEqual(
            result["decision_frame_age_ms"],
            {"n": 3, "min": 8, "p50": 12, "p95": 70, "max": 70},
        )
        a = result["acknowledgments"]
        self.assertEqual((a["matched_drive_decisions"], a["wheel_commands"]), (1, 2))
        self.assertEqual(
            (a["feedback_matched_to_command"], a["feedback_with_wheel_action"]), (1, 3)
        )
        self.assertEqual(
            (a["host_call_to_ack_ms"]["n"], a["host_call_to_ack_ms"]["p95"]), (1, 5)
        )
        self.assertEqual(
            result["wheel_feedback"]["left"]["absolute_error_mm_s"]["max"], 5
        )
        self.assertEqual(result["wheel_feedback"]["right"]["measured_mm_s"]["n"], 0)
        self.assertEqual(result["journal"]["writer_dropped"], 2)

    def test_incomplete_older_log_preserves_holds_actuator_relocation_and_stops(self):
        rows = [
            {
                "event": "decision",
                "now_ms": 25,
                "scene": {"captured_ms": 27},
                "intent": {"kind": "hold", "reason": "unsafe"},
            },
            {"event": "hold", "reason": "unsafe"},
            {"event": "pusher_phase", "phase": "home", "now_ms": 50},
            {"event": "pusher_phase", "phase": "extend", "now_ms": 80},
            {"event": "pose_lost", "reason": "ground_plane_changed"},
            {"event": "relocated", "source": "landmarks"},
            {"event": "board_stopped", "reason": 1, "faults": 0, "now_ms": 90},
        ]
        result = inspect([*(json.dumps(r) for r in rows), '{"event":'])
        self.assertIsNone(result["journal"]["writer_dropped"])
        self.assertFalse(result["journal"]["has_final_footer"])
        self.assertEqual(result["journal"]["invalid_lines"], [8])
        self.assertEqual(result["decision_frame_age_ms"]["n"], 0)
        self.assertEqual(result["policy_hold_decisions"], {"unsafe": 1})
        self.assertEqual(result["runtime_hold_entries"], {"unsafe": 1})
        self.assertEqual(
            [p["phase"] for p in result["pusher_phases"]], ["home", "extend"]
        )
        self.assertEqual(result["relocated"], {"landmarks": 1})
        self.assertEqual(result["stop_events"][0]["reason"], 1)
