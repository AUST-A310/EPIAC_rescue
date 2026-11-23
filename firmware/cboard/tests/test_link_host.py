"""Exercise the independent host codec, the real C codec and board-clock deadlines."""

from pathlib import Path
import os
import random
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "host"))
import rescue_link as rl


class LinkTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.exe = Path(cls.tmp.name) / "test_link"
        subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT / "include"), str(ROOT / "src/link.c"),
                        str(ROOT / "tests/test_link.c"), "-o", str(cls.exe)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_c_and_golden(self):
        subprocess.run([str(self.exe)], check=True)
        cases = [(rl.Frame(rl.HELLO, 0, 1, 0, struct.pack("<I", 0x12345678)),
                  "000301010101010201010101010804785634129ffe00"),
                 (rl.Frame(rl.STOP, 0, 0), "000301120101010101010101010103d55c00"),
                 (rl.Frame(rl.WHEELS, 0x11223344, 0xfffe, 0x01020304, struct.pack("<hh", 120, -90)),
                  "000f011044332211feff04030201047805a6ffa89a00")]
        for frame, golden in cases:
            wire = bytes.fromhex(golden)
            self.assertEqual(rl.encode(frame), wire)
            self.assertEqual(rl.Decoder().feed(wire), [frame])

    def test_cross_language_stream(self):
        rng = random.Random(10407)
        frames = []
        for _ in range(40):
            for kind, length in rl.LENGTHS.items():
                data = bytes(rng.choice((0, 255, rng.randrange(256))) for _ in range(length))
                frames.append(rl.Frame(kind, rng.getrandbits(32), rng.getrandbits(16),
                                       rng.getrandbits(32), data))
        stream = b"".join(rl.encode(frame) for frame in frames)
        noise = b"\x21" * 200 + b"\0\0\x42\x07\0"
        result = subprocess.run([str(self.exe), "--echo"], input=noise + stream,
                                check=True, capture_output=True)
        self.assertEqual(result.stdout, stream)
        decoder = rl.Decoder()
        decoded = []
        incoming = noise + result.stdout
        for offset in range(0, len(incoming), 7):
            decoded.extend(decoder.feed(incoming[offset:offset + 7]))
        self.assertEqual(decoded, frames)
        self.assertEqual(decoder.bad_blocks, 2)

    def test_malformed_resync(self):
        frame = rl.Frame(rl.STOP, 0, 0)
        good = rl.encode(frame)
        malformed = bytearray(good)
        malformed[-2] ^= 1
        for broken in (bytes(malformed), good[:-4], b"\0\xfe\x01\0", b"\x01"*200):
            wire = broken + good
            decoder = rl.Decoder()
            self.assertEqual(decoder.feed(wire), [frame])
            self.assertGreater(decoder.bad_blocks, 0)
            self.assertEqual(subprocess.run([str(self.exe), "--echo"], input=wire,
                             capture_output=True, check=True).stdout, good)

    def test_status_diag(self):
        values = (1, 2, 3, 4, 5, 6, -(2**31), 2**31 - 1, -64, 32, -10, 0, 50, 1000,
                  12000, 400, 777, 1023, -99, 3, 4, -100, 999, 255)
        frame = rl.Frame(rl.STATUS, 1, 1, 0, rl.STATUS_LAYOUT.pack(*values))
        decoded = rl.unpack_status(rl.Decoder().feed(rl.encode(frame))[0])
        self.assertEqual(tuple(decoded.values()), values)
        self.assertEqual(rl.DIAG_LAYOUT.size, 36)
        self.assertEqual(rl.unpack_diag(rl.Frame(rl.DIAG, 1, 1, 0, bytes(36)))["homed"], 0)

    def test_compiled_board_camera_extension(self):
        app = Path(self.tmp.name) / "camera_fixture"
        files = ("tests/test_app.c", "src/app.c", "src/control.c", "src/devices.c", "src/link.c")
        subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT / "include"), *(str(ROOT / f) for f in files),
                        "-lm", "-o", str(app)], check=True)
        output = subprocess.run([str(app), "--camera-fixture"], check=True, capture_output=True)
        profile, feedback = rl.Decoder().feed(output.stdout)
        self.assertEqual((profile.kind, profile.seq, feedback.kind, feedback.seq),
                         (rl.PROFILE, 55, rl.FEEDBACK, 404))
        self.assertEqual(profile.session, feedback.session)
        self.assertNotEqual(profile.session, 0)
        config = rl.unpack_profile(profile)
        self.assertEqual(config["accel_um_s2"], 350000)
        self.assertEqual(config["left_circumference_um"], 188500)
        self.assertEqual(config["right_counts_per_turn"], 56000)
        self.assertEqual(config["flags"], 1)
        motion = rl.unpack_feedback(feedback)
        self.assertEqual((motion["requested_left_mm_s"], motion["requested_right_mm_s"]), (-25, 40))
        self.assertEqual((motion["left_counts"], motion["right_counts"]), (-100, 50))
        self.assertEqual((motion["last_action_kind"], motion["last_action_seq"]),
                         (rl.WHEELS, 0xabcd))
        self.assertEqual(motion["wheel_lease_ms"], 88)
        self.assertLess((motion["now_ms"] - motion["encoder_ms"]) & rl.U32_MASK, 10)
        self.assertEqual(motion["gyro_ms"], motion["accel_ms"])
        self.assertAlmostEqual(motion["accel_z_mg"], 1000, delta=1)
        self.assertEqual(motion["flags"], 0x41f)

    def test_extension_is_negotiated(self):
        client = rl.Client()
        for capabilities in (0, rl.CAP_CONTROL_FEEDBACK):
            request, = rl.Decoder().feed(client.hello())
            client.accept_welcome(rl.Frame(rl.WELCOME, 17, request.seq, 0,
                                           request.payload + struct.pack("<IH", capabilities, 150)))
            for method, kind in ((client.query_profile, rl.PROFILE_QUERY),
                                 (client.query_feedback, rl.FEEDBACK_QUERY),
                                 (client.query_status_reply, rl.STATUS_QUERY)):
                if capabilities:
                    query, = rl.Decoder().feed(method())
                    self.assertEqual((query.kind, query.session, query.deadline_ms), (kind, 17, 0))
                else:
                    with self.assertRaises(ValueError):
                        method()

    def test_bench_probe_requests_no_motion(self):
        class Port:
            def __init__(self):
                self.queue = bytearray()
                self.requests = []
                self.caps = 5

            @property
            def in_waiting(self):
                return len(self.queue)

            def read(self, count):
                data = bytes(self.queue[:count])
                del self.queue[:count]
                return data

            def write(self, data):
                req, = rl.Decoder().feed(data)
                self.requests.append(req.kind)
                if req.kind == rl.HELLO:
                    kind, body = rl.WELCOME, req.payload + struct.pack("<IH", self.caps, 150)
                elif req.kind == rl.SYNC:
                    kind, body = rl.SYNC_REPLY, req.payload + struct.pack("<II", 120, 120)
                elif req.kind == rl.STATE_QUERY:
                    kind, body = rl.STATUS, bytes(53)
                elif req.kind == rl.STATUS_QUERY:
                    # Old broadcast queued earlier, but sharing the request's sequence.
                    old = rl.Frame(rl.STATUS, 0x1234, req.seq, 0, struct.pack("<I", 5) + bytes(49))
                    self.queue.extend(rl.encode(old))
                    kind, body = rl.STATUS_REPLY, struct.pack("<I", 20) + bytes(49)
                elif req.kind == rl.PROFILE_QUERY:
                    kind, body = rl.PROFILE, bytes(rl.PROFILE_LAYOUT.size)
                elif req.kind == rl.FEEDBACK_QUERY:
                    kind, body = rl.FEEDBACK, bytes(rl.FEEDBACK_LAYOUT.size)
                elif req.kind == rl.DEVICE_QUERY:
                    kind, body = rl.DEVICE, rl.DEVICE_LAYOUT.pack(1, 2, 3, 4, 0x0f, -10, 60, 22, 10, -42)
                elif req.kind == rl.AUX_QUERY:
                    kind, body = rl.AUX, bytes(22)
                elif req.kind == rl.DIAG_QUERY:
                    kind, body = rl.DIAG, bytes(36)
                else:
                    raise AssertionError("unexpected active command")
                self.queue.extend(rl.encode(rl.Frame(kind, 0x1234, req.seq, 0, body)))
                return len(data)

        port = Port()
        report = rl.probe_port(port)
        self.assertEqual(port.requests, [rl.HELLO, rl.SYNC, rl.STATE_QUERY, rl.DIAG_QUERY, rl.AUX_QUERY, rl.DEVICE_QUERY])
        self.assertEqual(report["session"], 0x1234)
        self.assertEqual(report["bad_blocks"], 0)
        self.assertEqual(report["device"]["raw_current"], -42)
        self.assertEqual(report["device"]["load_permille"], -10)
        upgraded = Port()
        upgraded.caps |= rl.CAP_CONTROL_FEEDBACK
        current = rl.probe_port(upgraded)
        self.assertEqual(current["status"]["now_ms"], 20)
        self.assertEqual(upgraded.requests, [rl.HELLO, rl.SYNC, rl.STATUS_QUERY, rl.DIAG_QUERY,
                                            rl.AUX_QUERY, rl.DEVICE_QUERY, rl.PROFILE_QUERY,
                                            rl.FEEDBACK_QUERY])

    def test_session_sync_and_image_age(self):
        c = rl.Client()
        with self.assertRaises(ValueError):
            c.wheels(0, 0, 100, 100, 100)
        hello, = rl.Decoder().feed(c.hello())
        nonce = hello.payload
        caps = 0x17
        welcome = rl.Frame(rl.WELCOME, 0x11223344, hello.seq, 0, nonce + struct.pack("<IH", caps, 150))
        c.accept_welcome(welcome)
        with self.assertRaises(ValueError):
            c.accept_welcome(welcome)
        probe, = rl.Decoder().feed(c.sync(1000))
        reply = rl.Frame(rl.SYNC_REPLY, c.session, probe.seq, 0,
                         probe.payload + struct.pack("<II", 0xffffffef, 0xfffffff0))
        c.accept_sync(reply, 1010)
        cmd, = rl.Decoder().feed(c.wheels(120, -90, 1020, 1025, 100))
        self.assertEqual(cmd.deadline_ms, (0xfffffff0 + 10 + 100 - 3) & rl.U32_MASK)
        self.assertEqual(cmd.payload, struct.pack("<hh", 120, -90))
        self.assertEqual(struct.unpack("<BH", rl.Decoder().feed(c.push(rl.POSITION, 500, 1020, 1025, 100))[0].payload),
                         (rl.POSITION, 500))
        for times in ((900, 1025, 100), (1026, 1025, 100), (1999, 2011, 150), (1020, 1025, 151)):
            with self.assertRaises(ValueError):
                c.wheels(20, 20, *times)
        c.hello()
        with self.assertRaises(ValueError):
            c.query()
        self.assertEqual(rl.Decoder().feed(c.stop())[0].kind, rl.STOP)


if __name__ == "__main__":
    unittest.main()
