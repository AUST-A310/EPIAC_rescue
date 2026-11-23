from pathlib import Path
import tempfile
import unittest
import json

from rescue_vision.bench import BenchAlign
from rescue_vision.geometry import fit_ground, GroundMap
from rescue_vision.types import Scene, Detection
from rescue_vision.journal import DecisionJournal


class GroundTests(unittest.TestCase):
    def points(self):
        def row(u, v):
            return [u, v, (270 - v) * 0.003, (180 - u) * 0.002]

        return {
            "image_size": [384, 288],
            "fit": [
                row(u, v)
                for u, v in [(14, 70), (370, 70), (350, 275), (20, 275), (100, 150)]
            ],
            "check": [row(120, 100), row(250, 200), row(170, 180)],
        }

    def test_inverse_and_held_out(self):
        m = fit_ground(self.points())
        self.assertLess(m.validation_max_error_m, 1e-9)
        m = GroundMap.from_dict(json.loads(json.dumps(m.as_dict())))
        self.assertAlmostEqual(m((170, 180))[0], 0.27)
        self.assertAlmostEqual(m.image((0.27, 0.02))[0], 170.0)
        with self.assertRaises(ValueError):
            m((5, 5))
        with self.assertRaises(ValueError):
            m.image((4.0, 8.0))

    def test_refuses_collinear_and_training_point_as_validation(self):
        data = self.points()
        data["check"][0] = data["fit"][0]
        with self.assertRaises(ValueError):
            fit_ground(data)
        data = self.points()
        data["fit"] = [[i * 10, i * 10, i, i] for i in range(4)]
        with self.assertRaises(ValueError):
            fit_ground(data)

    def test_repeat_and_ambiguous_input(self):
        d = Detection(
            "green",
            0.8,
            ((275, 90), (285, 90), (285, 110), (275, 110)),
            ((280, 110),),
            False,
        )
        m = BenchAlign()

        def step(i, ds):
            s = Scene.from_dict(Scene(i, 20 * i, 384, 288, ds).as_dict())
            return m.step(s, (0, 0, 0), 20 * i + 5, 1000)

        self.assertEqual(step(1, (d,)).kind, "hold")
        self.assertEqual(step(1, (d,)).kind, "hold")
        step(2, (d,))
        cmd = step(3, (d,))
        self.assertLess(cmd.yaw_rad_s, 0)
        self.assertEqual(cmd.linear_m_s, 0)
        self.assertEqual(step(4, (d, d)).kind, "hold")
        self.assertEqual(step(5, (d,)).kind, "hold")

    def test_journal_distinguishes_event_count_and_drops(self):
        with tempfile.TemporaryDirectory() as t:
            path = Path(t) / "log"
            with DecisionJournal(path) as j:
                j.write({"event": "hold"})
            rows = [json.loads(s) for s in path.read_text().splitlines()]
            self.assertEqual(
                rows, [{"event": "hold"}, {"event": "end_log", "dropped": 0}]
            )
