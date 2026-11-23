"""Check signs, units and discontinuities at the host odometry boundary."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host import odometry as od
from host import rescue_link as rl


def status(t, left, right, session=3, valid=True):
    fields = [0] * len(rl.STATUS_FIELDS)
    for name, v in (("now_ms", t), ("left_counts", left), ("right_counts", right), ("valid", int(valid))):
        fields[rl.STATUS_FIELDS.index(name)] = v
    return rl.Frame(rl.STATUS, session, 0, 0, rl.STATUS_LAYOUT.pack(*fields))


class OdometryTest(unittest.TestCase):
    def setUp(self):
        # Convenient synthetic scale of 1 mm/count, track 100 mm.
        self.geo = od.Geometry(0.100, 0.200, 0.200, 200, 200)
        self.odo = od.Odometry(self.geo)
        self.odo.begin_session(3)

    def test_twist(self):
        self.assertEqual(self.geo.wheel_targets(.1, 0), (100, 100))
        self.assertEqual(self.geo.wheel_targets(0, 1), (-50, 50))
        self.assertEqual(self.geo.wheel_targets(-.1, -1), (-50, -150))
        with self.assertRaises(ValueError):
            self.geo.wheel_targets(.3, 1)
        with self.assertRaises(ValueError):
            self.geo.wheel_targets(0, math.nan)
        with self.assertRaises(ValueError):
            od.Geometry(0, .2, .2)
        g = od.Geometry(.1, .2, .2)
        self.assertEqual(g.left_counts_per_turn, 56000)

    def test_exact_arc_and_reverse(self):
        self.odo.observe(status(0, 0, 0))
        a = self.odo.observe(status(100, 50, 100))
        radius = .15
        self.assertAlmostEqual(a.pose.x_m, radius * math.sin(.5))
        self.assertAlmostEqual(a.pose.y_m, radius * (1 - math.cos(.5)))
        self.assertAlmostEqual(a.pose.yaw_rad, .5)
        self.assertAlmostEqual(a.linear_m_s, .75)
        self.assertAlmostEqual(a.yaw_rate_rad_s, 5)
        back = self.odo.observe(status(200, 0, 0))
        self.assertAlmostEqual(back.pose.x_m, 0)
        self.assertAlmostEqual(back.pose.y_m, 0)
        self.assertAlmostEqual(back.pose.yaw_rad, 0)

    def test_wrap_stale_and_session(self):
        m = (1 << 31) - 1
        self.odo.observe(status(0xfffffff0, m - 1, m - 1))
        a = self.odo.observe(status(0x20, -m + 1, -m + 1))
        self.assertAlmostEqual(a.pose.x_m, .004)
        self.assertAlmostEqual(a.linear_m_s, .004 / .048)
        self.assertEqual(self.odo.observe(status(0x20, 10, 10)).event, "stale")
        self.assertEqual(self.odo.observe(status(0x1f, 10, 10)).event, "stale")
        with self.assertRaises(ValueError):
            self.odo.observe(status(33, 0, 0, session=8))
        self.odo.begin_session(8, od.Pose(1, 2, math.pi / 2))
        self.assertEqual(self.odo.observe(status(5, 2, 2, session=8)).event, "baseline")
        sample = self.odo.observe(status(55, 12, 12, session=8))
        self.assertAlmostEqual(sample.pose.x_m, 1)
        self.assertAlmostEqual(sample.pose.y_m, 2.010)

    def test_missing_invalid_jump(self):
        self.odo.observe(status(0, 0, 0))
        self.assertEqual(self.odo.observe(status(500, 40, 40)).event, "gap")
        self.assertEqual(self.odo.observe(status(520, 50000, 50000)).event, "counter_jump")
        self.assertEqual(self.odo.observe(status(530, 50000, 50000, valid=False)).event, "invalid")
        a = self.odo.observe(status(560, 80000, 80000))
        self.assertEqual(a.event, "baseline")
        self.assertIsNone(a.linear_m_s)
        self.assertAlmostEqual(a.pose.x_m, 0)


if __name__ == "__main__":
    unittest.main()
