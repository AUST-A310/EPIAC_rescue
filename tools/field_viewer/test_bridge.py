import io
import json
import unittest
from unittest.mock import patch

from bridge import Feed


def lines(*rows):
    return io.StringIO("".join(json.dumps(r) + "\n" for r in rows))


def row(t):
    return dict(
        event="feedback", session=7, encoder_ms=t, left_counts=t, right_counts=-t
    )


class RelayTests(unittest.TestCase):
    def test_real_feedback_projection_and_bounded_cursor(self):
        feed = Feed(capacity=2)
        feed.read(lines(row(1), row(2), row(3), {"event": "decision", "scene": {}}))
        payload = feed.packet(0)
        self.assertTrue(payload["lost"])
        self.assertEqual([r["encoder_ms"] for r in payload["rows"]], [2, 3])
        self.assertEqual(payload["rows"][0]["event"], "encoder")
        self.assertEqual(feed.packet(2)["rows"][0]["right_counts"], -3)
        self.assertEqual(feed.packet(10**9)["cursor"], 3)
        self.assertFalse(feed.packet(3)["rows"])

    def test_invalid_and_old_data_are_visible(self):
        feed = Feed()
        feed.read(lines(dict(event="feedback", wheels_mm_s=[1, 1])))
        self.assertEqual(feed.packet(0)["state"], "missing_counts")
        bad = row(14)
        bad["left_counts"] = "12"
        feed.read(
            lines(
                bad,
                row(15),
                dict(event="pose_fix", session=7, encoder_ms=14, x=0.3, y=0.4, yaw=0),
            )
        )
        data = feed.packet(0)
        self.assertEqual(data["bad_lines"], 1)
        self.assertEqual(
            [r["event"] for r in data["rows"]], ["stream_break", "encoder", "pose_fix"]
        )

    def test_repeated_board_timestamp_does_not_refresh_arrival(self):
        feed = Feed()
        with patch("bridge.time.monotonic", return_value=12.0):
            feed.read(lines(row(10)))
        with patch("bridge.time.monotonic", return_value=14.0):
            feed.read(lines(row(10), row(9)))
            self.assertEqual(feed.packet(0)["age_ms"], 2000)
            feed.read(lines(row(11)))
            self.assertEqual(feed.packet(0)["age_ms"], 0)
