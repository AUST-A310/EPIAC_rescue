import importlib.util
import math
import unittest
from pathlib import Path

from rescue_vision.geometry import GroundMap
from rescue_vision.mission import Mission, MissionConfig, _fully_inside
from rescue_vision.types import Scene

spec = importlib.util.spec_from_file_location(
    "replay_fixture",
    Path(__file__).resolve().parents[1] / "examples/replay/generate.py",
)
fixture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixture)


class Policy(unittest.TestCase):
    def setUp(self):
        self.m = Mission(
            MissionConfig.from_dict(fixture.MISSION),
            GroundMap.from_dict(fixture.GROUND),
        )
        self.idx = 0

    def tick(self, pose, items=(), **kw):
        scene = Scene.from_dict(fixture.frame(self.idx, pose, items, **kw))
        self.idx += 1
        return self.m.step(scene, pose, scene.captured_ms + 8, 170000)

    def test_end_to_end_receipt_then_occluded_zone_and_no_double_score(self):
        reasons = []
        for row in fixture.events():
            if row["event"] == "delivery_finished":
                self.assertEqual(self.m.phase, "actuate")
                self.assertEqual(self.m.score, 0)
                self.m.delivery_finished()
            else:
                result = self.m.step(
                    Scene.from_dict(row["scene"]),
                    row["pose"],
                    row["now_ms"],
                    row["remaining_ms"],
                )
                reasons.append((result.kind, result.reason))
                if "intent" in row:
                    self.assertEqual(vars(result), row["intent"])
        self.assertIn(("drive", "search via measured field waypoint"), reasons)
        self.assertIn(("drive", "push single object on observed ground"), reasons)
        self.assertIn(("hold", "another instance in single-item push path"), reasons)
        self.assertIn(("deliver", "single object at validated correct gate"), reasons)
        self.assertEqual(self.m.score, 5)
        self.assertEqual([r["zone"] for r in self.m.deliveries], ["red_supply"])
        self.m.relocated()
        self.assertEqual(self.m.score, 5)
        self.assertEqual(self.m.phase, "search")

    def test_first_green_and_lost_or_ambiguous_identity(self):
        pose = (0.97, 1.45, 0)
        for _ in range(3):
            self.tick(pose, [("injured", (1.10, 1.45))])
        self.assertIsNone(self.m.label)
        for _ in range(2):
            self.tick(pose, [("green", (1.10, 1.45))])
        self.assertEqual(self.m.label, "green")
        blocked = self.tick(pose, [("green", (1.10, 1.45)), ("green", (1.11, 1.46))])
        self.assertEqual(blocked.kind, "hold")
        for _ in range(30):
            self.tick(pose)
        self.assertIsNone(self.m.label)
        self.assertEqual(self.m.score, 0)

    def test_side_view_needs_push_line_and_staging(self):
        pose = (0.95, 1.50, 0.3)
        for _ in range(2):
            self.tick(pose, [("green", (1.13, 1.64))])
        self.assertEqual(self.m.phase, "approach")
        self.assertLess(self.m._leg[0], 1.2)
        action = self.tick(pose, [("green", (1.13, 1.64))])
        self.assertNotEqual(action.kind, "deliver")
        self.assertEqual(self.m.phase, "approach")

    def test_feedback_from_two_starting_angles_reaches_correct_release(self):
        # World model only moves the item when it touches the stowed push face.
        # Each new image is rendered from the pose that the previous intent caused.
        for pose, item, must_stage in (
            ((0.85, 1.50, 0.20), (1.10, 1.45), False),
            ((0.90, 1.45, 0.00), (1.18, 1.68), True),
        ):
            with self.subTest(start=pose):
                mission = Mission(
                    MissionConfig.from_dict(fixture.MISSION),
                    GroundMap.from_dict(fixture.GROUND),
                )
                x, y, yaw = pose
                gx, gy = item
                phases = set()
                dt = 0.04
                for i in range(1550):
                    pose = (x, y, yaw)
                    row = fixture.frame(i, pose, [("green", (gx, gy))])
                    # Ignore objects outside this simulated camera's field of view.
                    row["detections"] = [
                        det
                        for det in row["detections"]
                        if all(
                            1 <= u <= 638 and 1 <= v <= 478 for u, v in det["outline"]
                        )
                    ]
                    scene = Scene.from_dict(row)
                    action = mission.step(
                        scene, pose, scene.captured_ms + 8, 180000 - 40 * i
                    )
                    phases.add(mission.phase)
                    if action.kind == "deliver":
                        break
                    c, s = math.cos(yaw), math.sin(yaw)
                    bx, by = (gx - x) * c + (gy - y) * s, -(gx - x) * s + (gy - y) * c
                    dx, dy = action.linear_m_s * dt * c, action.linear_m_s * dt * s
                    if 0.10 < bx < 0.134 and abs(by) < 0.032:
                        gx, gy = gx + dx, gy + dy
                    x, y, yaw = x + dx, y + dy, yaw + dt * action.yaw_rad_s
                self.assertEqual(action.kind, "deliver", (pose, gx, gy, action.reason))
                self.assertEqual("separate" in phases, must_stage)
                self.assertEqual(mission.score, 0)
                self.assertAlmostEqual(gx, 1.36, delta=0.012)
                self.assertAlmostEqual(gy, 1.45, delta=0.025)

    def test_wrong_zone_cannot_start_actuator(self):
        pose = (1.361 - 0.13, 1.45, 0)
        for idx in range(6):
            row = fixture.frame(idx, pose, [("green", (1.361, 1.45))])
            row["detections"][1]["label"] = "blue_supply"
            s = Scene.from_dict(row)
            self.assertNotEqual(
                self.m.step(s, pose, s.captured_ms + 8, 70000).kind, "deliver"
            )
        self.assertEqual(self.m.score, 0)

    def test_short_stroke_cannot_land_entire_item_and_stalled_job_yields(self):
        self.m = Mission(
            MissionConfig.from_dict(dict(fixture.MISSION, delivery_reach_m=0.085)),
            GroundMap.from_dict(fixture.GROUND),
        )
        pose, item = (1.231, 1.45, 0), ("green", (1.361, 1.45))
        reasons = []
        for i in range(120):
            action = self.tick(pose, [item])
            self.assertNotEqual(action.kind, "deliver")
            reasons.append(action.reason)
        self.assertIn("stalled push deferred for another approach", reasons)
        self.assertEqual(self.m.phase, "search")
        self.assertEqual(self.m.score, 0)

    def test_concave_zone_edge_cross_and_partial_footprint(self):
        bay = ((0, 0), (20, 0), (20, 20), (12, 20), (12, 6), (8, 6), (8, 20), (0, 20))
        self.assertFalse(_fully_inside(((3, 10), (17, 10), (17, 13), (3, 13)), bay))
        self.assertTrue(_fully_inside(((2, 2), (5, 2), (5, 5), (2, 5)), bay))
        gate = self.m.cfg.gates["red_supply"]
        self.assertFalse(gate.contains((1.45, 1.45), 0.057))
        self.assertTrue(gate.contains((1.50, 1.45), 0.057))

    def test_stale_duplicates_nonfinite_pose_and_too_late(self):
        pose = (0.97, 1.45, 0)
        s = Scene.from_dict(fixture.frame(1, pose, [("green", (1.10, 1.45))]))
        self.assertEqual(self.m.step(s, pose, s.captured_ms + 200, 5000).kind, "hold")
        self.assertEqual(
            self.m.step(s, (math.nan, 1, 0), s.captured_ms, 5000).kind, "hold"
        )
        self.m.step(s, pose, s.captured_ms, 500)
        self.assertIsNone(self.m.label)
        self.assertEqual(self.m.step(s, pose, s.captured_ms, 170000).kind, "hold")

    def test_foreign_zone_and_stalled_observations_do_not_count(self):
        prefix = []
        for row in fixture.events():
            if row["event"] == "delivery_finished":
                self.m.delivery_finished()
                break
            s = Scene.from_dict(row["scene"])
            self.m.step(s, row["pose"], row["now_ms"], row["remaining_ms"])
            prefix.append(s.frame_id)
        body = (1.231, 1.45, 0)
        for i in range(max(prefix) + 1, max(prefix) + 6):
            row = fixture.frame(i, body, [("green", (1.49, 1.45))])
            row["detections"][1]["label"] = "red_medical"
            s = Scene.from_dict(row)
            self.assertEqual(
                self.m.step(s, body, s.captured_ms + 8, 50000).kind, "hold"
            )
        self.assertEqual(self.m.score, 0)
        self.idx = max(prefix) + 6
        for _ in range(155):
            self.tick(body, [])
        self.assertEqual(self.m.phase, "search")
        self.assertEqual(self.m.score, 0)


if __name__ == "__main__":
    unittest.main()
