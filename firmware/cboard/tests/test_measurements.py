"""Business views retain source epochs and expose unavailable readings as None."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host import measurements as m, rescue_link as wire, telemetry as t


def sample(kind, layout, fields, *, at, **values):
    payload = layout.pack(*(values.get(name, 0) for name in fields))
    return t.decode_telemetry(wire.Frame(kind, 7, 1, 0, payload), at)


class MeasurementTests(unittest.TestCase):
    def setUp(self):
        self.s = sample(wire.STATUS, wire.STATUS_LAYOUT, wire.STATUS_FIELDS, at=91, now_ms=0xff,
                        valid=0x3ff, push_state=3, left_counts=-100, right_counts=42,
                        left_mm_s=0, right_mm_s=11, left_permille=15, right_permille=-7,
                        gyro_z_mrad_s=9, accel_z_mg=1000, battery_mv=11900, right_ma=0,
                        left_ma=271, push_ma=-300, push_position=490, inputs=2, push_error=0)
        self.a = sample(wire.AUX, wire.AUX_LAYOUT, wire.AUX_FIELDS, at=96, now_ms=0x104, valid=7,
                        gyro_x_mrad_s=-6, gyro_z_mrad_s=12, mag_y_decimicrotesla=-12,
                        temperature_centi_c=3100, mag_age_ms=5)
        self.d = sample(wire.DIAG, wire.DIAG_LAYOUT, wire.DIAG_FIELDS, at=104, diag_valid=0xaf,
                        raw_battery=1234, ads0=-5, ads1=0, ads2=19, ads3=666, rail5_mv=4980,
                        rail6_mv=6080, servo_error=0, servo_flags=1)
        self.v = sample(wire.DEVICE, wire.DEVICE_LAYOUT, wire.DEVICE_FIELDS, at=107, now_ms=0x10f,
                        flags=7, model=904, mode=0, load_permille=-55, voltage_decivolts=63,
                        temperature_c=40, feedback_age_ms=13, raw_current=-9)
        self.f = sample(wire.FEEDBACK, wire.FEEDBACK_LAYOUT, wire.FEEDBACK_FIELDS, at=118,
                        now_ms=0x113, flags=0xab7, encoder_ms=0x110, gyro_ms=0x111, accel_ms=0x10f,
                        left_counts=-109, right_counts=51, left_mm_s=-9, right_mm_s=10,
                        gyro_z_mrad_s=-5, accel_x_mg=2, accel_z_mg=995, requested_left_mm_s=-19,
                        requested_right_mm_s=20, push_action=2, push_extent_permille=510,
                        push_started_seq=622, push_lease_ms=32, wheel_lease_ms=37,
                        push_feedback_ms=0x112, push_position_ticks=512)

    def test_wheels_use_one_encoder_read_and_keep_distinct_output_source(self):
        w = m.wheels(self.s, self.f)
        self.assertEqual((w.left_counts, w.right_counts, w.left_mm_s, w.right_mm_s, w.encoder_ms),
                         (-109, 51, -9, 10, 0x110))
        self.assertEqual((w.requested_left_mm_s, w.requested_right_mm_s, w.left_permille, w.right_permille),
                         (-19, 20, 15, -7))
        self.assertEqual((w.status.received_at_ms, w.feedback.received_at_ms), (91, 118))
        self.assertEqual(w.wheel_lease_ms, 37)
        self.assertIs(w.wheels_permitted, False)
        legacy = m.wheels(self.s)
        self.assertEqual((legacy.left_mm_s, legacy.right_counts), (0, 42))
        self.assertIsNone(legacy.encoder_ms)
        self.assertIsNone(legacy.wheels_permitted)
        self.assertIsNone(legacy.requested_left_mm_s)
        invalid_feedback = replace(self.f, left_mm_s=None, encoder_ms=None)
        self.assertIsNone(m.wheels(self.s, invalid_feedback).left_mm_s)

    def test_inertial_axis_source_and_missing_values(self):
        i = m.inertial(self.s, self.a, self.f)
        self.assertEqual((i.gyro_z_mrad_s, i.raw_gyro_mrad_s), (-5, (-6, 0, 12)))
        self.assertEqual((i.accel_mg, i.magnetic_ut, i.temperature_c), ((2, 0, 995), (0, -1.2, 0), 31))
        self.assertEqual((i.gyro_ms, i.accel_ms, i.magnetic_age_ms), (0x111, 0x10f, 5))
        self.assertEqual((i.auxiliary.board_ms, i.feedback.board_ms), (0x104, 0x113))
        legacy = m.inertial(self.s, self.a)
        self.assertEqual(legacy.gyro_z_mrad_s, 9)
        self.assertIsNone(legacy.gyro_ms)
        self.assertIsNone(m.inertial(self.s, replace(self.a, magnetic_ut=None)).magnetic_ut)

    def test_power_keeps_raw_masks_calibration_and_zero_independent(self):
        e = m.power(self.s, self.d)
        self.assertEqual((e.battery_mv, e.left_ma, e.right_ma, e.push_ma), (11900, 271, 0, -300))
        self.assertEqual((e.battery_raw, e.ads_raw, e.rail5_mv, e.rail6_mv),
                         (1234, (-5, 0, 19, None), 4980, None))
        self.assertEqual((e.status.board_ms, e.diagnostics.received_at_ms), (0xff, 104))

    def test_pusher_action_and_release_provenance(self):
        p = m.pusher(self.s, self.d, self.v, self.f)
        self.assertEqual((p.state, p.fault, p.alarm), (t.PushState.MOVING, t.PushFault.OK, 0))
        self.assertEqual((p.position_ticks, p.position_ms, p.started_seq, p.target_permille),
                         (512, 0x112, 622, 510))
        self.assertEqual((p.voltage_mv, p.current_ma, p.raw_current, p.feedback_age_ms), (6300, -300, -9, 13))
        self.assertTrue(p.home_active)
        self.assertTrue(p.homed)
        self.assertFalse(p.torque_off_confirmed)
        ack = t.decode_telemetry(wire.Frame(wire.ACK, 7, 622, 0, bytes([wire.PUSH, 0])), 80)
        self.assertTrue(p.completed_for(ack))
        self.assertFalse(p.completed_for(replace(ack, seq=623)))
        legacy = m.pusher(self.s, self.d, self.v)
        self.assertIsNone(legacy.at_target)
        self.assertIsNone(legacy.completed_for(ack))
        self.assertTrue(legacy.homed and legacy.torque_off_confirmed)
        self.assertEqual(legacy.position_ticks, 490)
        self.assertIsNone(legacy.position_ms)
        self.assertIsNone(legacy.stowed)

    def test_snapshots_cannot_cross_sessions(self):
        for func, args in [(m.wheels, (replace(self.s, session=0),)),
                           (m.wheels, (self.s, replace(self.f, session=8))),
                           (m.inertial, (self.s, replace(self.a, session=8), self.f)),
                           (m.power, (self.s, replace(self.d, session=8))),
                           (m.pusher, (self.s, self.d, replace(self.v, session=8), self.f))]:
            with self.subTest(call=func.__name__), self.assertRaisesRegex(ValueError, "session"):
                func(*args)


if __name__ == "__main__":
    unittest.main()
