import unittest
from dataclasses import replace

from rescue_vision.geometry import GroundMap
from rescue_vision.localizer import LandmarkLocalizer
from rescue_vision.types import Scene

if __package__:
    from .test_mission import fixture
else:
    from test_mission import fixture


class Localization(unittest.TestCase):
    def setUp(self):
        self.pose = (1.01, 1.54, 0.19)
        self.anchors = {
            name: fixture.rect_points(1.425, y - 0.16, 1.72, y + 0.16)
            for name, y in (("red_supply", 1.45), ("red_medical", 1.79))
        }
        self.l = LandmarkLocalizer.from_dict(
            {"anchors": self.anchors}, GroundMap.from_dict(fixture.GROUND)
        )

    def scene(self, n):
        row = fixture.frame(n, self.pose)
        row["detections"].append(
            fixture.detection("red_medical", (1.40, 1.79), self.pose)
        )
        return Scene.from_dict(row)

    def test_two_distinct_named_rectangles_and_three_frames(self):
        self.assertIsNone(self.l.observe(self.scene(0)))
        self.assertIsNone(self.l.observe(self.scene(1)))
        fix = self.l.observe(self.scene(2))
        self.assertEqual(fix.labels, ("red_medical", "red_supply"))
        for actual, expected in zip(fix.pose, self.pose):
            self.assertAlmostEqual(actual, expected)
        self.assertLess(fix.residual_m, 1e-6)

    def test_partial_duplicate_conflict_and_discontinuous_stamps(self):
        s = self.scene(1)
        for detections in (
            s.detections[:-1],
            s.detections + (s.detections[-1],),
            (s.detections[1], replace(s.detections[-1], precise=False)),
            (
                s.detections[1],
                replace(s.detections[-1], outline=s.detections[1].outline),
            ),
        ):
            self.l.reset()
            for i in range(4):
                self.assertIsNone(
                    self.l.observe(
                        replace(
                            s, frame_id=i, captured_ms=i * 40, detections=detections
                        )
                    )
                )
        self.l.reset()
        for i in (0, 1, 12, 13):
            self.assertIsNone(self.l.observe(self.scene(i)))
        self.assertIsNotNone(self.l.observe(self.scene(14)))

    def test_wrong_units_and_movement_do_not_relocalize(self):
        with self.assertRaises(ValueError):
            LandmarkLocalizer.from_dict(
                {"anchors": {"red_supply": self.anchors["red_supply"]}}, None
            )
        for i in range(5):
            self.pose = (1.01 + i * 0.03, 1.54, 0.19)
            self.assertIsNone(self.l.observe(self.scene(i)))


if __name__ == "__main__":
    unittest.main()
