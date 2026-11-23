"""Hardware-free tests at the actual byte-stream boundary of the Maix/desktop adapters."""

import struct
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from host import rescue_link as rl
from host.transport import CommandRejected, ReplyTimeout, Transport, TransportError, open_maix_port


class Clock:
    def __init__(self):
        self.ms = 1_000

    def now(self):
        return self.ms

    def sleep(self, duration):
        self.ms += duration


class PyPort:
    def __init__(self):
        self.rx = bytearray()
        self.tx = bytearray()
        self.timeout = None
        self.write_timeout = None
        self.max_write = 4
        self.max_read = 256

    @property
    def in_waiting(self):
        return len(self.rx)

    def write(self, data):
        n = min(len(data), self.max_write)
        self.tx.extend(data[:n])
        return n

    def read(self, size):
        n = min(size, self.max_read)
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data

    def queue(self, *frames):
        for frame in frames:
            self.rx.extend(rl.encode(frame))


class MaixPort(PyPort):
    """Deliberately expose only the Maix two-argument read and available interfaces."""
    @property
    def in_waiting(self):
        raise AssertionError("PySerial API used on Maix")

    def available(self, timeout):
        assert timeout == 0
        return len(self.rx)

    def read(self, size, timeout):
        assert timeout == 0
        return super().read(size)


def ack(req, result=0, session=None):
    return rl.Frame(rl.ACK, req.session if session is None else session, req.seq,
                    payload=bytes((req.kind, result)))


class TestTransport(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.port = PyPort()
        self.seen = []
        self.bus = Transport(self.port, clock_ms=self.clock.now, sleep_ms=self.clock.sleep,
                             on_frame=self.seen.append)
        self.wheels = rl.Frame(rl.WHEELS, 2, 8, deadline_ms=23, payload=bytes(4))

    def test_fragmented_pump_recovers_from_overflow_and_honors_byte_budget(self):
        port = MaixPort()
        port.max_read = 2
        frames = [rl.Frame(rl.DIAG, 4, 3, payload=bytes(rl.LENGTHS[rl.DIAG])),
                  rl.Frame(rl.STATUS, 4, 5, payload=bytes(rl.LENGTHS[rl.STATUS]))]
        port.rx.extend(b"x" * 90 + b"\0")
        port.queue(*frames)
        bus = Transport(port, on_frame=self.seen.append)
        n = len(port.rx)
        self.assertEqual(bus.pump(3), [])
        self.assertEqual(len(port.rx), n - 3)
        n = len(port.rx)
        bus.pump()
        self.assertEqual(len(port.rx), n - 2 * 8)
        got = []
        while port.rx:
            got += bus.pump()
        self.assertEqual(got, frames)
        self.assertEqual(self.seen, frames)
        self.assertEqual(bus.decoder.bad_blocks, 1)
        self.assertEqual(bus.pump(), [])

    def test_short_writes_and_interleaved_status_are_not_command_acks(self):
        req = self.wheels
        self.port.max_read = 5
        status = rl.Frame(rl.STATUS, req.session, req.seq, payload=bytes(rl.STATUS_LAYOUT.size))
        wrong_kind = rl.Frame(rl.ACK, req.session, req.seq, payload=bytes((rl.PUSH, 4)))
        wrong_seq = rl.Frame(rl.ACK, req.session, 7, payload=bytes((req.kind, 4)))
        wrong_session = ack(req, session=3)
        with_deadline = rl.Frame(rl.ACK, req.session, req.seq, 1, ack(req).payload)
        first = [status, wrong_kind, wrong_seq, wrong_session, with_deadline]
        self.port.queue(*first, ack(req), status)
        self.assertEqual(self.bus.request(rl.encode(req), rl.ACK), ack(req))
        while self.port.rx:
            self.bus.pump()
        self.assertEqual(self.seen, first + [ack(req), status])
        self.assertEqual(self.port.tx, rl.encode(req))
        self.assertEqual((self.port.timeout, self.port.write_timeout), (0, 0))

    def test_rejection_exposes_typed_failure_and_board_session(self):
        for result, session in ((4, 2), (1, 0), (1, 47)):
            with self.subTest(result=result, session=session):
                self.port.queue(ack(self.wheels, result=result, session=session))
                with self.assertRaises(CommandRejected) as caught:
                    self.bus.request(rl.encode(self.wheels), rl.ACK)
                e = caught.exception
                self.assertEqual((e.request_kind, e.result, e.seq, e.session),
                                 (rl.WHEELS, result, self.wheels.seq, session))

    def test_sessionless_stop_acknowledged_from_current_session(self):
        req = rl.Frame(rl.STOP, 0, 17)
        self.port.queue(ack(req, session=199))
        self.assertEqual(self.bus.request(rl.encode(req), rl.ACK).session, 199)

    def test_handshake_and_clock_ignore_old_nonce_cookie_and_session(self):
        for kind, reply_kind, session, reply_session in (
                (rl.HELLO, rl.WELCOME, 0, 42), (rl.SYNC, rl.SYNC_REPLY, 42, 42)):
            with self.subTest(kind=kind):
                req = rl.Frame(kind, session, 22, payload=struct.pack("<I", 1234567))
                suffix = bytes(rl.LENGTHS[reply_kind] - 4)
                old_nonce = rl.Frame(reply_kind, reply_session, 22, payload=bytes(4) + suffix)
                old_session = rl.Frame(reply_kind, 0, 22, payload=req.payload + suffix)
                good = rl.Frame(reply_kind, reply_session, 22, payload=req.payload + suffix)
                self.port.queue(old_nonce, old_session, good)
                self.assertEqual(self.bus.request(rl.encode(req), reply_kind), good)

    def test_timeout_is_shared_by_write_and_reply_and_does_not_replay(self):
        self.port.max_write = 0
        with self.assertRaises(ReplyTimeout):
            self.bus.request(rl.encode(self.wheels), rl.ACK, timeout_ms=3)
        self.assertEqual((self.clock.ms, self.port.tx), (1003, b""))
        self.port.max_write = 4
        with self.assertRaises(ReplyTimeout):
            self.bus.request(rl.encode(self.wheels), rl.ACK, timeout_ms=3)
        self.assertEqual((self.clock.ms, self.port.tx), (1006, rl.encode(self.wheels)))

    def test_driver_errors_and_slow_native_call(self):
        with patch.object(self.port, "write", return_value=-1):
            with self.assertRaises(TransportError):
                self.bus.request(rl.encode(self.wheels), rl.ACK)
        port = MaixPort()
        with patch.object(port, "available", return_value=-1):
            with self.assertRaises(TransportError):
                Transport(port).pump()
        self.port.queue(ack(self.wheels))
        with patch.object(self.port, "write",
                          side_effect=lambda data: self.clock.sleep(6) or len(data)):
            with self.assertRaises(ReplyTimeout):
                self.bus.request(rl.encode(self.wheels), rl.ACK, timeout_ms=5)

    def test_reentrant_exchange_rejected_and_transport_can_be_reused(self):
        wire = rl.encode(self.wheels)
        self.bus.on_frame = lambda frame: self.bus.request(wire, rl.ACK)
        self.port.queue(ack(self.wheels))
        with self.assertRaises(RuntimeError):
            self.bus.request(wire, rl.ACK)
        self.bus.on_frame = None
        self.port.queue(ack(self.wheels))
        self.assertEqual(self.bus.request(wire, rl.ACK), ack(self.wheels))
        self.assertEqual(self.port.tx, wire * 2)

    def test_maix_port_pinmap_and_error(self):
        calls = []

        def check(code, message):
            if code:
                raise RuntimeError(message)

        def map_pin(pin, function):
            calls.append((pin, function))
            return 0

        def open_uart(device, baud):
            calls.append((device, baud))
            return self.port

        driver = SimpleNamespace(pinmap=SimpleNamespace(set_pin_function=map_pin),
                                 err=SimpleNamespace(check_raise=check),
                                 uart=SimpleNamespace(UART=open_uart))
        with patch.dict(sys.modules, {"maix": driver}):
            self.assertIs(open_maix_port(), self.port)
            self.assertEqual(calls, [("A21", "UART4_TX"), ("A22", "UART4_RX"), ("/dev/ttyS4", 115200)])
            with patch.object(driver.pinmap, "set_pin_function", return_value=3):
                with self.assertRaises(TransportError):
                    open_maix_port()


if __name__ == "__main__":
    unittest.main()
