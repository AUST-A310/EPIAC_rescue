"""Single-owner, polled transport for C-board frames on MaixPy UART or PySerial.

The caller owns the port and its lifetime. No worker, automatic reconnect or command
retry runs in the background. The injected clock and sleep functions use milliseconds.
"""

from collections.abc import Callable
import time

if __package__:
    from . import rescue_link as link
else:
    import rescue_link as link


_RESULT_SESSION = 1  # RL_SESSION in the v1 wire contract.


class TransportError(OSError):
    """A UART operation failed. The board may already have received a partial or full command."""


class ReplyTimeout(TimeoutError):
    """The I/O budget expired. The command's execution state is unknown."""


class CommandRejected(Exception):
    """A matching ACK reported a nonzero RL result; session is the board's reported session."""

    def __init__(self, request_kind: int, result: int, seq: int, session: int):
        self.request_kind = request_kind
        self.result = result
        self.seq = seq
        self.session = session
        super().__init__(f"board rejected {request_kind:#04x} seq {seq} "
                         f"with result {result}, board session {session:#010x}")


def open_maix_port():
    """Route MaixCAM2 A21 TX and A22 RX to UART4 and open /dev/ttyS4 at 115200 8N1.

    Imports MaixPy on demand. The caller closes the returned uart.UART. Do not install
    a Maix receive callback when using the polling reader. Sipeed pin and UART guide:
    https://wiki.sipeed.com/maixpy/doc/en/peripheral/uart.html
    """
    from maix import err, pinmap, uart

    try:
        for pin, function in (("A21", "UART4_TX"), ("A22", "UART4_RX")):
            err.check_raise(pinmap.set_pin_function(pin, function), f"configure {pin} as {function}")
        return uart.UART("/dev/ttyS4", 115200)
    except Exception as error:
        raise TransportError(f"could not configure MaixCAM2 UART4: {error}") from error


def _sleep_ms(duration: int) -> None:
    time.sleep(duration / 1000)


class Transport:
    """Poll one open port and correlate one synchronous exchange at a time.

    on_frame(frame) runs in wire order for every valid incoming frame, even when a request
    is waiting for another reply. Keep callbacks quick, avoid reentering the transport,
    and filter the session before using streamed telemetry. decoder.bad_blocks counts
    rejected COBS/CRC/length blocks across calls.

    Maix reads use zero timeout; PySerial is configured with timeout=write_timeout=0.
    The software deadline includes writing and reading. Maix UART.write() has no native
    timeout argument. A blocked driver or slow user callback cannot be preempted by Python.
    """

    def __init__(self, port, *, clock_ms: Callable[[], int] = link.monotonic_ms,
                 sleep_ms: Callable[[int], None] = _sleep_ms,
                 on_frame: Callable[[link.Frame], None] | None = None):
        self.port = port
        self.clock_ms = clock_ms
        self.sleep_ms = sleep_ms
        self.on_frame = on_frame
        self.decoder = link.Decoder()
        self._in_request = False
        self._in_pump = False
        self._maix = callable(getattr(port, "available", None))
        if not self._maix:
            # Also accept test or embedded streams implementing the three PySerial I/O methods.
            try:
                for attr in ("timeout", "write_timeout"):
                    if hasattr(port, attr) and getattr(port, attr) != 0:
                        setattr(port, attr, 0)
            except Exception as error:
                raise TransportError(f"could not configure nonblocking UART: {error}") from error

    def _read(self, limit):
        try:
            count = self.port.available(0) if self._maix else self.port.in_waiting
            if not isinstance(count, int) or count < 0:
                raise ValueError(f"invalid available byte count {count!r}")
            if count == 0:
                return b""
            size = min(limit, count)
            data = self.port.read(size, 0) if self._maix else self.port.read(size)
            if not isinstance(data, (bytes, bytearray, memoryview)) or len(data) > size:
                raise ValueError("invalid UART read result")
            return data
        except Exception as error:
            raise TransportError(f"UART receive failed: {error}") from error

    def pump(self, max_bytes: int = 512) -> list[link.Frame]:
        """Read currently available data; return decoded frames and invoke on_frame in order.

        Each call consumes at most max_bytes (1..4096) and makes at most 8 reads, each
        up to 256 bytes. Partial frames remain in the decoder. Never waits for more data.
        """
        if type(max_bytes) is not int or not 1 <= max_bytes <= 4096:
            raise ValueError("max_bytes must be 1..4096")
        if self._in_pump:
            raise RuntimeError("cannot reenter UART pump from a callback")
        self._in_pump = True
        try:
            frames = []
            remaining = max_bytes
            for _ in range(8):
                data = self._read(min(remaining, 256))
                if not data:
                    break
                fresh = self.decoder.feed(data)
                frames.extend(fresh)
                if self.on_frame is not None:
                    for frame in fresh:
                        self.on_frame(frame)
                remaining -= len(data)
                if remaining == 0:
                    break
            return frames
        finally:
            self._in_pump = False

    def _write(self, wire, until):
        offset = 0
        while offset < len(wire):
            if self.clock_ms() >= until:
                raise ReplyTimeout(f"write deadline reached after {offset}/{len(wire)} bytes")
            try:
                sent = self.port.write(wire[offset:])
            except Exception as error:
                # Unknown delivery state. Do not reissue an interrupted system write.
                raise TransportError(f"UART send failed after {offset} bytes: {error}") from error
            if type(sent) is not int or not 0 <= sent <= len(wire) - offset:
                raise TransportError(f"invalid UART write result {sent!r} after {offset} bytes")
            offset += sent
            if sent == 0:
                self.sleep_ms(1)

    @staticmethod
    def _matches(reply, req, expected_kind):
        if reply.seq != req.seq or reply.deadline_ms != 0:
            return False
        if reply.kind == link.ACK:
            kind, result = reply.payload
            if kind != req.kind:
                return False
            # RL_SESSION reports the *current* board session, including 0 after restart.
            # A STOP is session-independent; its ACK carries that same board session.
            cross_session = req.kind in (link.STOP, link.HELLO) or result == _RESULT_SESSION
            if reply.session != req.session and not cross_session:
                return False
            if result:
                raise CommandRejected(req.kind, result, req.seq, reply.session)
            return expected_kind == link.ACK
        if reply.kind != expected_kind:
            return False
        if req.kind == link.HELLO:
            return reply.session != 0 and reply.payload[:4] == req.payload
        if reply.session != req.session:
            return False
        if req.kind == link.SYNC:
            return reply.payload[:4] == req.payload
        return True

    def request(self, wire: bytes, expected_kind: int, timeout_ms: int = 40) -> link.Frame:
        """Send one encoded request and return its Frame or raise without replaying it.

        timeout_ms is a positive monotonic I/O budget. Success for a command requires an
        ACK for that command kind and sequence. Failures raise CommandRejected, ReplyTimeout
        or TransportError; a missing reply is not evidence that the robot ignored the command.
        """
        if type(timeout_ms) is not int or timeout_ms <= 0:
            raise ValueError("timeout_ms must be a positive integer")
        if self._in_request or self._in_pump:
            raise RuntimeError("UART requests require a single owner outside receive callbacks")
        if not wire or wire[0] != 0 or wire[-1] != 0:
            raise ValueError("expected one complete delimited request")
        req = link.decode_block(wire[1:-1])
        if req.kind >= 0x80 or expected_kind < 0x80 or expected_kind not in link.LENGTHS:
            raise ValueError("invalid request or expected reply type")
        until = self.clock_ms() + timeout_ms
        self._in_request = True
        try:
            self._write(wire, until)
            while self.clock_ms() < until:
                frames = self.pump()
                if self.clock_ms() >= until:
                    break
                for reply in frames:
                    if self._matches(reply, req, expected_kind):
                        return reply
                self.sleep_ms(1)
            raise ReplyTimeout(f"no timely reply for {req.kind:#04x} seq {req.seq}")
        finally:
            self._in_request = False
