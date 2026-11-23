import math
import unittest
from copy import deepcopy

from rescue_vision.geometry import GroundMap
from rescue_vision.mission import Mission, MissionConfig, _View
from rescue_vision.rehearsal import FieldRehearsal, RehearsalConfig
from rescue_vision.types import Scene

if __package__:
    from .test_mission import fixture
else:
    from test_mission import fixture


class NonContactField(unittest.TestCase):
    def configure(self, team):
        self.team = team
        config = deepcopy(fixture.MISSION)
        config["team"] = team
        if team == "blue":
            for kind in ("medical", "supply"):
                r, b = f"red_{kind}", f"blue_{kind}"
                config["gates"][r], config["gates"][b] = (
                    config["gates"][b],
                    config["gates"][r],
                )
        self.ground = GroundMap.from_dict(fixture.GROUND)
        self.cfg = MissionConfig.from_dict(config)
        self.policy = FieldRehearsal(
            self.cfg,
            self.ground,
            RehearsalConfig.from_dict({"clearance_m": 0.035, "gate_standoff_m": 0.26}),
        )
        self.i = 0

    def setUp(self):
        self.configure("red")

    def scene(self, pose, items=(), labels=None):
        row = fixture.frame(self.i, pose, items, zone=False)
        if labels is None:
            labels = [self.team + "_supply", self.team + "_medical"]
        for name in labels:
            medical = name.endswith("medical")
            det = fixture.detection(
                "red_medical" if medical else "red_supply",
                (1.40, 1.79 if medical else 1.45),
                pose,
            )
            det["label"] = name
            row["detections"].append(det)
        # No simulated camera evidence for off-image silhouettes.
        row["detections"] = [
            det
            for det in row["detections"]
            if all(1 <= u <= 638 and 1 <= v <= 478 for u, v in det["outline"])
        ]
        self.i += 1
        return Scene.from_dict(row)

    def tick(self, pose, items=(), stopped=True, labels=None):
        f = self.scene(pose, items, labels)
        if stopped is not None:
            self.policy.set_wheel_feedback(stopped)
        a = self.policy.step(f, pose, f.captured_ms + 5, 180000)
        self.assertIn(a.kind, ("hold", "drive"))
        self.assertEqual(self.policy.score, 0)
        return a

    def test_closed_loop_goes_around_fixed_item_and_logs_distinct_evidence(self):
        # The obstacle never moves in this simulation. It occupies the nominal gate viewpoint.
        item = (1.05, 1.45)
        pose = (0.75, 1.45, 0.0)
        stopped = True
        travelled = 0
        for _ in range(720):
            a = self.tick(pose, [("green", item)], stopped)
            if self.policy.minimum_clearance_m is not None:
                self.assertGreaterEqual(self.policy.minimum_clearance_m, 0.035)
            if self.policy.visits:
                break
            x, y, yaw = pose
            d = a.linear_m_s * 0.04
            travelled += abs(d)
            pose = (
                x + d * math.cos(yaw),
                y + d * math.sin(yaw),
                yaw + a.yaw_rad_s * 0.04,
            )
            stopped = a.kind == "hold"
        self.assertGreater(travelled, 0.4)
        self.assertEqual(len(self.policy.visits), 1)
        visit = self.policy.visits[0]
        self.assertEqual((visit["label"], visit["zone"]), ("green", "red_supply"))
        self.assertGreater(visit["gate_frame_id"], visit["item_frame_id"])
        self.assertGreater(
            math.dist(visit["item_pose"][:2], visit["gate_pose"][:2]), 0.10
        )
        self.policy.relocated()
        for _ in range(10):
            self.tick((0.75, 1.45, 0.0), [("green", item)])
        self.assertEqual(len(self.policy.visits), 1)
        self.assertIsNone(self.policy.label)

    def test_blue_first_green_only_then_injured_requires_own_medical(self):
        self.configure("blue")
        for item, label, y in ((1.23, "green", 1.05), (1.23, "injured", 2.13)):
            # Script the two independent endpoints here to isolate category and feedback rules.
            r = 0.30 if label == "green" else 0.33
            source = (item - r, y, 0.0)
            if not self.policy.visits:
                for _ in range(9):
                    self.tick(source, [("injured", (item, y))])
                self.assertEqual(self.policy.phase, "search")
            for _ in range(11):
                self.tick(source, [(label, (item, y))], stopped=False)
            for _ in range(5):
                self.tick(source, [(label, (item, y))], stopped=None)
            self.assertEqual(self.policy.phase, "observe_item")
            for _ in range(8):
                self.tick(source, [(label, (item, y))], stopped=True)
            self.assertEqual(self.policy.phase, "observe_gate")
            goal = (1.14, 1.45 if label == "green" else 1.79, 0.0)
            wanted = "blue_supply" if label == "green" else "blue_medical"
            count = len(self.policy.visits)
            for _ in range(10):
                self.tick(goal, [], labels=["red_supply", "red_medical"])
            self.assertEqual(len(self.policy.visits), count)
            for _ in range(10):
                self.tick(goal, [], stopped=False, labels=[wanted])
            self.assertEqual(len(self.policy.visits), count)
            for _ in range(8):
                self.tick(goal, [], labels=[wanted])
            self.assertEqual(len(self.policy.visits), count + 1)
            self.assertEqual(self.policy.visits[-1]["zone"], wanted)

    def test_ambiguous_identity_missing_clock_and_intruding_hazard(self):
        source = (0.92, 1.05, 0.0)
        for _ in range(12):
            self.tick(source, [("green", (1.22, 1.05)), ("green", (1.22, 1.075))])
        self.assertIsNone(self.policy.label)
        for _ in range(4):
            a = self.tick(source, [("green", (1.22, 1.05)), ("hazard", (1.10, 1.05))])
            self.assertEqual(a.kind, "hold")
        f = self.scene(source, [("green", (1.22, 1.05))])
        self.assertEqual(
            self.policy.step(f, source, f.captured_ms + 500, 90000).kind, "hold"
        )
        self.assertFalse(self.policy.visits)

    def test_both_policies_reject_sparse_free_and_measured_swept_hole(self):
        pose = (0.90, 1.45, 0.0)

        def patch(u, v):
            poly = fixture.rect_points(u - 1, v - 1, u + 1, v + 1)
            return {
                "label": "free",
                "confidence": 0.99,
                "outline": poly,
                "foot": poly,
                "precise": True,
            }

        islands = [
            patch(*self.ground.image((x, y)))
            for x in (0.16, 0.20, 0.235)
            for y in (-0.1, -0.05, 0, 0.05, 0.1)
        ]
        for cfg, policy in (
            (self.cfg, Mission(self.cfg, self.ground)),
            (self.policy.cfg, self.policy),
        ):
            for i, (patches, yaw) in enumerate(
                ((islands, 0.0), ([patch(40, 40)], -0.7))
            ):
                row = fixture.frame(i, pose, zone=False)
                row["detections"] = patches
                s = Scene.from_dict(row)
                self.assertEqual(
                    policy.step(
                        s, (pose[0], pose[1], yaw), s.captured_ms + 8, 70000
                    ).kind,
                    "hold",
                )
            row = fixture.frame(10, pose, zone=False)
            ring1 = fixture.rect_points(2, 2, 637, 387)
            ring2 = fixture.rect_points(2, 388, 637, 477)
            row["detections"] = [
                {
                    "label": "free",
                    "confidence": 0.99,
                    "outline": p,
                    "foot": p,
                    "precise": True,
                }
                for p in (ring1, ring2)
            ]
            v = _View(cfg, self.ground, Scene.from_dict(row), pose)
            self.assertFalse(v.clear_strip(0, 0.16, 0.235, 0.10))
            ring2 = fixture.rect_points(2, 387, 637, 477)
            row["detections"][1]["outline"] = ring2
            v = _View(cfg, self.ground, Scene.from_dict(row), pose)
            self.assertTrue(v.clear_strip(0, 0.16, 0.235, 0.10))

    def test_configuration_and_actuator_refusal(self):
        with self.assertRaises(ValueError):
            RehearsalConfig.from_dict({})
        with self.assertRaises(ValueError):
            FieldRehearsal(
                self.cfg,
                self.ground,
                RehearsalConfig.from_dict(
                    {"clearance_m": 0.1, "gate_standoff_m": 0.12}
                ),
            )
        with self.assertRaises(RuntimeError):
            self.policy.delivery_finished()

    def test_fixed_target_displacement_stops_and_cannot_be_a_new_visit(self):
        pose = (0.92, 1.05, 0)
        for _ in range(4):
            self.tick(pose, [("green", (1.22, 1.05))])
        for _ in range(9):
            a = self.tick(pose, [("green", (1.22, 1.09))])
            self.assertEqual(a.kind, "hold")
        self.assertEqual(self.policy.phase, "inspect_prop")
        self.assertFalse(self.policy.visits)
