"""Camera semantics tested against manually populated board wire fields and masks."""
from dataclasses import replace
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host import rescue_link as wire
from host import telemetry as t


def received(kind, payload, seq=19, at_ms=1234):
    return t.decode_telemetry(wire.Frame(kind, 0x12345678, seq, 0, bytes(payload)), at_ms)


class TelemetryTests(unittest.TestCase):
    def test_welcome_ack_and_future_codes(self):
        caps = (1 << 31) | 4095
        welcome = received(wire.WELCOME, struct.pack("<IIH", 24, caps, 120))
        self.assertEqual((welcome.session, welcome.seq, welcome.nonce, welcome.max_lease_ms),
                         (0x12345678, 19, 24, 120))
        self.assertTrue(welcome.capabilities & t.Capability.EXTENDED_CONTROL)
        self.assertEqual(int(welcome.capabilities), caps)
        for code in range(8):
            with self.subTest(code=code):
                ack = received(wire.ACK, (wire.PUSH, code))
                self.assertIs(ack.result, t.AckResult(code))
                self.assertEqual(ack.accepted, code == 0)
                self.assertEqual(ack.request_type, wire.PUSH)
        ack = received(wire.ACK, (wire.WHEELS, 0xfa))
        self.assertEqual(ack.result, 250)
        self.assertFalse(ack.accepted)
        self.assertTrue(ack.is_fresh(1244, 10))
        self.assertFalse(ack.is_fresh(1245, 10))
        self.assertFalse(ack.is_fresh(1233, 10))
        self.assertEqual(ack.age_ms(1243), 9)
        with self.assertRaises(ValueError):
            ack.age_ms(1233)
        with self.assertRaises(ValueError):
            ack.is_fresh(1234, -1)

    def test_status_physical_units_and_validity(self):
        data = bytearray(53)
        struct.pack_into("<IIIHBB", data, 0, 0xffffffff, 899, (1 << 31) | 32, 0x83ff, 2, 3)
        struct.pack_into("<iihhhhhh", data, 16, -90000, 200, -45, 34, -130, -999, 0, 998)
        struct.pack_into("<HHHHhBBhhB", data, 36, 0, 9, 0, 4087, -200, 0x83, 1, -32, 31, 0)
        s = received(wire.STATUS, data)
        self.assertEqual((s.board_ms, s.elapsed_ms), (0xffffffff, 899))
        self.assertEqual(int(s.valid), 0x83ff)
        self.assertIs(s.match_state, t.MatchState.RUNNING)
        self.assertIs(s.stop_reason, t.StopReason.KEY)
        self.assertIs(s.push_state, t.PushState.MOVING)
        self.assertEqual(int(s.faults), 0x80000020)
        self.assertTrue(s.faults & t.Fault.STALL)
        self.assertTrue(s.home_active)
        self.assertTrue(s.key_pressed)
        self.assertEqual(int(s.inputs), 0x83)
        self.assertEqual((s.left_counts, s.right_counts), (-90000, 200))
        self.assertEqual((s.left_mm_s, s.right_mm_s), (-45, 34))
        self.assertEqual((s.gyro_z_mrad_s, s.accel_mg), (-130, (-999, 0, 998)))
        self.assertEqual((s.left_ma, s.right_ma, s.battery_mv, s.push_ma, s.push_position_ticks, s.push_error),
                         (9, 0, 0, -200, 4087, 0))
        self.assertEqual((s.left_permille, s.right_permille), (-32, 31))

        struct.pack_into("<HBB", data, 12, 0x10, 0xec, 0xed)
        data[47] = 0xef
        s = received(wire.STATUS, data)
        for val in (s.left_counts, s.right_counts, s.left_mm_s, s.gyro_z_mrad_s, s.accel_mg,
                    s.battery_mv, s.right_ma, s.push_ma, s.push_position_ticks, s.push_error, s.home_active):
            self.assertIsNone(val)
        self.assertEqual((s.match_state, s.push_state, s.stop_reason, s.left_ma), (0xec, 0xed, 0xef, 9))
        self.assertTrue(s.key_pressed)

    def test_strict_and_stream_status_have_identical_typed_values(self):
        data = struct.pack("<IIIHBBiihhhhhhHHHHhBBhhB", 91, 89, 0, 1, 2, 0,
                           -3, 5, -20, 30, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        self.assertEqual(received(wire.STATUS_REPLY, data), received(wire.STATUS, data))
        self.assertIs(received(wire.ACK, (wire.STATUS_QUERY, 1)).request_type, t.RequestType.STATUS_QUERY)
        with self.assertRaises(ValueError):
            received(wire.STATUS_REPLY, data[:-1])

    def test_each_status_mask(self):
        fields = [("left_counts", 0), ("gyro_z_mrad_s", 0), ("accel_mg", (0, 0, 0)),
                  ("battery_mv", 0), ("left_ma", 0), ("right_ma", 0),
                  ("push_position_ticks", 0), ("push_ma", 0), ("home_active", False), ("push_error", 0)]
        for index, (active, value) in enumerate(fields):
            with self.subTest(active=active):
                data = bytearray(53)
                struct.pack_into("<H", data, 12, 1 << index)
                status = received(wire.STATUS, data)
                for key, _ in fields:
                    self.assertEqual(getattr(status, key), value if key == active else None)

    def test_diagnostic_independent_gates(self):
        payload = struct.pack("<IIIIHhhhhHHBBhBB", 1, 2, 3, 4, 1223, -1, 27, 0, 66,
                              4993, 6001, 6, 0xaa, -49, 0x83, 5)
        d = received(wire.DIAG, payload)
        self.assertEqual((d.reset_flags, d.uart_errors, d.bad_frames, d.tx_drops), (1, 2, 3, 4))
        self.assertEqual(d.ads_raw, (-1, None, 0, None))
        self.assertEqual((d.battery_raw, d.rail5_mv, d.rail6_mv), (None, 4993, None))
        self.assertTrue(d.torque_off_confirmed)
        self.assertTrue(d.homed)
        self.assertEqual((d.push_fault, d.push_state), (t.PushFault.OVERLOAD, t.PushState.FAULT))
        self.assertEqual(int(d.servo_flags), 0x83)
        self.assertEqual(d.servo_raw_current, -49)
        data = bytearray(payload)
        data[31], data[34] = 0x55, 0
        d = received(wire.DIAG, data)
        self.assertEqual(d.ads_raw, (None, 27, None, 66))
        self.assertEqual((d.battery_raw, d.rail5_mv, d.rail6_mv, d.servo_raw_current),
                         (1223, None, 6001, None))

    def test_aux_and_device_staleness(self):
        aux = bytearray(struct.pack("<IHhhhhhhhH", 54, 7, 0, -170, 55, 72, -13, 0, 2375, 93))
        a = received(wire.AUX, aux)
        self.assertEqual((a.gyro_mrad_s, a.magnetic_ut, a.temperature_c, a.magnetic_age_ms),
                         ((0, -170, 55), (7.2, -1.3, 0), 23.75, 93))
        aux[4] = 1
        a = received(wire.AUX, aux)
        self.assertEqual((a.magnetic_ut, a.magnetic_age_ms, a.temperature_c), (None, None, None))
        dev = bytearray(struct.pack("<IIHBBhBBHh", 1000, 17, 1204, 0, 15, -12, 58, 38, 40, -9))
        d = received(wire.DEVICE, dev)
        self.assertEqual((d.model, d.mode, d.load_permille, d.voltage_mv, d.temperature_c,
                          d.feedback_age_ms, d.raw_current, d.servo_uart_errors),
                         (1204, 0, -12, 5800, 38, 40, -9, 17))
        dev[11] = 0x89
        d = received(wire.DEVICE, dev)
        self.assertTrue(d.observe_only)
        self.assertEqual(int(d.flags), 0x89)
        self.assertEqual((d.model, d.mode, d.load_permille, d.voltage_mv, d.temperature_c,
                          d.feedback_age_ms, d.raw_current), (1204, None, None, None, None, None, None))

    def test_profile_invalid_endpoints_are_hidden(self):
        data = bytearray(struct.pack("<HHIIIIIHHHHIHHB", 85, 100, 300000, 189000, 188129,
                                     56000, 57001, 300, 1499, 6, 9950, 180000, 10, 40, 3))
        p = received(wire.PROFILE, data)
        self.assertTrue(p.config_valid and p.pusher_configured)
        self.assertFalse(p.push_calibrated or p.observe_only)
        self.assertEqual((p.home_ticks, p.end_ticks, p.tolerance_ticks), (None, None, None))
        self.assertEqual((p.left_circumference_um, p.right_counts_per_turn, p.accel_um_s2,
                          p.cutoff_mv, p.max_wheel_mm_s, p.match_duration_ms, p.control_period_ms),
                         (189000, 57001, 300000, 9950, 85, 180000, 10))
        data[-1] = 0
        invalid = received(wire.PROFILE, data)
        self.assertFalse(invalid.config_valid)
        self.assertIsNone(invalid.max_wheel_mm_s)
        self.assertIsNone(invalid.cutoff_mv)
        self.assertEqual(invalid.match_duration_ms, 180000)
        data[-1] = 7
        p = received(wire.PROFILE, data)
        self.assertTrue(p.push_calibrated)
        self.assertEqual((p.home_ticks, p.end_ticks, p.tolerance_ticks), (300, 1499, 6))

    def test_action_feedback_stamps_lease_and_completion(self):
        data = bytearray(struct.pack("<IIIIHHBhhBHHHHiihhhhhhIH",
            0x60, 0xfffffff0, 0x40, 0x50, 0x9fff, 0, wire.PUSH, -100, 3, 2, 400, 65535,
            98, 94, -100000, 96000, -5, 1, -89, 2, -13, 970, 0x59, 0))
        f = received(wire.FEEDBACK, data)
        self.assertEqual(int(f.flags), 0x9fff)
        self.assertEqual((f.encoder_ms, f.gyro_ms, f.accel_ms, f.push_feedback_ms), (0xfffffff0, 0x40, 0x50, 0x59))
        self.assertEqual((f.encoder_age_ms, f.gyro_age_ms, f.accel_age_ms, f.push_feedback_age_ms), (112, 32, 16, 7))
        self.assertTrue(f.homed and f.pusher_stowed and f.torque_off_confirmed and f.wheels_permitted)
        self.assertTrue(f.wheel_lease_active and f.push_lease_active and f.push_complete)
        self.assertEqual((f.last_action_seq, f.last_action_kind, f.push_started_seq), (0, wire.PUSH, 65535))
        self.assertIs(f.push_action, t.PushAction.POSITION)
        self.assertIs(f.last_action_kind, t.RequestType.PUSH)
        self.assertEqual((f.push_extent_permille, f.push_position_ticks), (400, 0))
        self.assertEqual((f.left_counts, f.right_counts, f.left_mm_s, f.right_mm_s,
                          f.gyro_z_mrad_s, f.accel_mg), (-100000, 96000, -5, 1, -89, (2, -13, 970)))
        struct.pack_into("<H", data, 16, 0)
        f = received(wire.FEEDBACK, data)
        for val in (f.push_action, f.last_action_kind, f.last_action_seq, f.push_started_seq,
                    f.push_position_ticks, f.gyro_z_mrad_s,
                    f.gyro_ms, f.encoder_ms, f.accel_ms, f.accel_mg, f.left_counts, f.left_mm_s):
            self.assertIsNone(val)
        self.assertFalse(f.push_complete or f.wheels_permitted)
        self.assertEqual((f.requested_left_mm_s, f.requested_right_mm_s), (-100, 3))

    def test_push_completion_matches_first_accepted_push(self):
        data = bytearray(60)
        struct.pack_into("<H", data, 16, (1 << 5) | (1 << 9))
        data[25] = wire.HOME
        struct.pack_into("<H", data, 28, 65535)
        feedback = received(wire.FEEDBACK, data)
        ack = received(wire.ACK, (wire.PUSH, 0), seq=65535)
        self.assertTrue(feedback.completed_for(ack))
        for wrong in (replace(ack, seq=0), replace(ack, session=1), replace(ack, request_type=wire.WHEELS),
                      replace(ack, result=t.AckResult.STATE), replace(ack, result=222), None):
            self.assertFalse(feedback.completed_for(wrong))
        data[25] = 3  # Unknown push action.
        self.assertFalse(received(wire.FEEDBACK, data).completed_for(ack))
        data[25] = wire.POSITION
        self.assertTrue(received(wire.FEEDBACK, data).completed_for(ack))
        struct.pack_into("<H", data, 16, 1 << 9)  # Released or expired: no live operation.
        self.assertFalse(received(wire.FEEDBACK, data).completed_for(ack))

    def test_unsupported_and_malformed_frames(self):
        for kind, body in [(wire.WELCOME, b""), (wire.ACK, b"\0"),
                           (wire.AUX, bytes(2)), (wire.FEEDBACK, bytes(52)), (wire.HELLO, bytes(4))]:
            with self.subTest(kind=kind), self.assertRaises(ValueError):
                received(kind, body)


if __name__ == "__main__":
    unittest.main()
