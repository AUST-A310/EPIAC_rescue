import unittest

from rescue_vision.start_lane import StartLane
from rescue_vision.types import Scene, Detection


class StartLaneTests(unittest.TestCase):
    def setUp(self):
        self.lane = StartLane(
            (0.2, 0.1, 0.0),
            length_m=0.52,
            corridor_uv=(0.3, 0.45, 0.7, 0.8),
            speed_m_s=0.08,
            max_tilt_deg=22,
            max_lateral_m=0.06,
            max_heading_deg=15,
            timeout_ms=11000,
        )
        ring = ((0, 0), (99, 0), (99, 99), (0, 99))
        self.floor = Detection("free", 0.9, ring, ring, True)

    def drive(self, detections, pose=(0.25, 0.1, 0.0), tilt=11, now=80):
        return self.lane.step(
            Scene(1, 70, 100, 100, tuple(detections)), pose, now, 170000, tilt
        )

    def test_pitch_clearance_and_exit(self):
        self.assertGreater(self.drive([self.floor]).linear_m_s, 0)
        self.assertEqual(self.drive([self.floor], tilt=30).kind, "hold")
        self.assertEqual(self.drive([self.floor], pose=(0.73, 0.1, 0.0)).kind, "hold")
        self.assertIsNone(self.drive([self.floor], pose=(0.73, 0.1, 0.0), tilt=3))
        self.assertFalse(self.lane.active)

    def test_occlusion_odom_and_timeout(self):
        ring = ((41, 55), (48, 55), (48, 66), (41, 66))
        hazard = Detection("unknown", 0.3, ring, ring, False)
        self.assertEqual(self.drive([self.floor, hazard]).kind, "hold")
        self.assertEqual(self.drive([]).kind, "hold")
        self.assertEqual(self.drive([self.floor], pose=(0.28, 0.2, 0.0)).kind, "hold")
        self.assertEqual(self.drive([self.floor], now=12000).kind, "hold")
