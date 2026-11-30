"""C-board v1 wire format and MaixCAM2 client. No serial device is opened on import."""

import argparse
import binascii
import json
import secrets
import struct
import time
from dataclasses import dataclass


VERSION = 1
HELLO, SYNC, STATE_QUERY, DIAG_QUERY, AUX_QUERY, DEVICE_QUERY = 1, 2, 3, 4, 5, 6
PROFILE_QUERY, FEEDBACK_QUERY = 0x07, 0x08
PROFILE, FEEDBACK = 0x88, 0x89
STATUS_QUERY, STATUS_REPLY = 0x09, 0x8a
IDENTITY_QUERY, IDENTITY, VISION_READY = 0x0a, 0x8b, 0x13
CAP_CONTROL_FEEDBACK = 1 << 11
WHEELS, PUSH, STOP, GUIDE_PWM = 0x10, 0x11, 0x12, 0x14
WELCOME, SYNC_REPLY, STATUS, ACK, DIAG, AUX, DEVICE = 0x81, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87
RELEASE, HOME, POSITION = 0, 1, 2
LENGTHS = {HELLO: 4, SYNC: 4, STATE_QUERY: 0, DIAG_QUERY: 0, AUX_QUERY: 0, DEVICE_QUERY: 0,
           IDENTITY_QUERY: 0, IDENTITY: 54, VISION_READY: 0, PROFILE_QUERY: 0, FEEDBACK_QUERY: 0, STATUS_QUERY: 0, WHEELS: 4, PUSH: 3, STOP: 0, GUIDE_PWM: 2,
           WELCOME: 10, SYNC_REPLY: 12, STATUS: 53, ACK: 2, DIAG: 36, AUX: 22, DEVICE: 20,
           PROFILE: 41, FEEDBACK: 60, STATUS_REPLY: 53}
HEADER = struct.Struct("<BBIHIB")
STATUS_LAYOUT = struct.Struct("<IIIHBBiihhhhhhHHHHhBBhhB")
STATUS_FIELDS = ("now_ms", "elapsed_ms", "faults", "valid", "match_state", "push_state",
                 "left_counts", "right_counts", "left_mm_s", "right_mm_s", "gyro_z_mrad_s",
                 "accel_x_mg", "accel_y_mg", "accel_z_mg", "battery_mv", "left_ma", "right_ma",
                 "push_position", "push_ma", "inputs", "stop_reason",
                 "left_permille", "right_permille", "push_error")
DIAG_LAYOUT = struct.Struct("<IIIIHhhhhHHBBhBB")
DIAG_FIELDS = ("reset_flags", "uart_errors", "bad_frames", "tx_drops", "raw_battery",
               "ads0", "ads1", "ads2", "ads3", "rail5_mv", "rail6_mv", "servo_error",
               "diag_valid", "servo_raw_current", "servo_flags", "servo_state")
AUX_LAYOUT = struct.Struct("<IHhhhhhhhH")
AUX_FIELDS = ("now_ms", "valid", "gyro_x_mrad_s", "gyro_y_mrad_s", "gyro_z_mrad_s",
              "mag_x_decimicrotesla", "mag_y_decimicrotesla", "mag_z_decimicrotesla",
              "temperature_centi_c", "mag_age_ms")
DEVICE_LAYOUT = struct.Struct("<IIHBBhBBHh")
DEVICE_FIELDS = ("now_ms", "servo_uart_errors", "model", "mode", "flags", "load_permille",
                 "voltage_decivolts", "temperature_c", "feedback_age_ms", "raw_current")
PROFILE_LAYOUT = struct.Struct("<HHIIIIIHHHHIHHB")
PROFILE_FIELDS = ("max_wheel_mm_s", "max_pwm_permille", "accel_um_s2", "left_circumference_um",
                  "right_circumference_um", "left_counts_per_turn", "right_counts_per_turn",
                  "home_ticks", "end_ticks", "tolerance_ticks", "cutoff_mv", "match_duration_ms",
                  "control_period_ms", "status_period_ms", "flags")
FEEDBACK_LAYOUT = struct.Struct("<IIIIHHBhhBHHHHiihhhhhhIH")
FEEDBACK_FIELDS = ("now_ms", "encoder_ms", "gyro_ms", "accel_ms", "flags", "last_action_seq",
                   "last_action_kind", "requested_left_mm_s", "requested_right_mm_s",
                   "push_action", "push_extent_permille", "push_started_seq", "wheel_lease_ms",
                   "push_lease_ms", "left_counts", "right_counts", "left_mm_s", "right_mm_s",
                   "gyro_z_mrad_s", "accel_x_mg", "accel_y_mg", "accel_z_mg",
                   "push_feedback_ms", "push_position_ticks")
MAX_BLOCK = HEADER.size + 64 + 2 + 1
U32_MASK = (1 << 32) - 1


@dataclass(frozen=True)
class Frame:
    kind: int
    session: int
    seq: int
    deadline_ms: int = 0
    payload: bytes = b""


def encode(frame):
    """Encode one delimited wire frame. Raises ValueError for invalid fields."""
    if frame.kind not in LENGTHS or len(frame.payload) != LENGTHS[frame.kind]:
        raise ValueError("unknown type or incorrect payload length")
    if not (0 <= frame.session <= U32_MASK and 0 <= frame.seq <= 65535
            and 0 <= frame.deadline_ms <= U32_MASK):
        raise ValueError("header field out of range")
    raw = HEADER.pack(VERSION, frame.kind, frame.session, frame.seq,
                      frame.deadline_ms, len(frame.payload)) + frame.payload
    raw += struct.pack("<H", binascii.crc_hqx(raw, 0xffff))
    # The maximum decoded record is 79 bytes, so no 254-byte run needs splitting.
    encoded = bytearray([0])
    for run in raw.split(b"\0"):
        encoded.append(len(run) + 1)
        encoded.extend(run)
    encoded.append(0)
    return bytes(encoded)


def decode_block(block):
    """Decode one COBS block without delimiters and validate both CRC and message shape."""
    if not 0 < len(block) <= MAX_BLOCK or 0 in block:
        raise ValueError("invalid block size")
    pos = 0
    raw = bytearray()
    while pos < len(block):
        code = block[pos]
        if code == 0 or pos + code > len(block):
            raise ValueError("invalid COBS span")
        raw.extend(block[pos + 1:pos + code])
        pos += code
        if pos < len(block):
            raw.append(0)
    if len(raw) < HEADER.size + 2:
        raise ValueError("truncated header")
    version, kind, session, seq, deadline, length = HEADER.unpack_from(raw)
    if version != VERSION or kind not in LENGTHS or LENGTHS[kind] != length:
        raise ValueError("unknown version, type or incorrect payload length")
    if len(raw) != HEADER.size + length + 2:
        raise ValueError("truncated or extended message")
    if struct.unpack_from("<H", raw, len(raw) - 2)[0] != binascii.crc_hqx(raw[:-2], 0xffff):
        raise ValueError("CRC mismatch")
    return Frame(kind, session, seq, deadline, bytes(raw[HEADER.size:-2]))


class Decoder:
    """Incremental decoder for UART read() chunks. An overflow discards through the next 00."""

    def __init__(self):
        self.block = bytearray()
        self.discard = False
        self.bad_blocks = 0

    def feed(self, data):
        frames = []
        for byte in data:
            if byte == 0:
                if self.block:
                    try:
                        frames.append(decode_block(self.block))
                    except ValueError:
                        self.bad_blocks += 1
                self.block.clear()
                self.discard = False
            elif not self.discard:
                if len(self.block) < MAX_BLOCK:
                    self.block.append(byte)
                else:
                    self.block.clear()
                    self.discard = True
                    self.bad_blocks += 1
        return frames


def unpack_status(frame):
    """Return raw integer wire values. Consult 'valid' before using sensor fields."""
    if frame.kind not in (STATUS, STATUS_REPLY) or len(frame.payload) != STATUS_LAYOUT.size:
        raise ValueError("expected STATUS")
    return dict(zip(STATUS_FIELDS, STATUS_LAYOUT.unpack(frame.payload)))


def unpack_diag(frame):
    """Decode a DIAG reply. Raw ADC channels and converted rails use separate validity bits."""
    if frame.kind != DIAG or len(frame.payload) != DIAG_LAYOUT.size:
        raise ValueError("expected DIAG")
    fields = dict(zip(DIAG_FIELDS, DIAG_LAYOUT.unpack(frame.payload)))
    fields["homed"] = bool(fields["servo_flags"] & 1)
    fields["servo_raw_current_valid"] = bool(fields["servo_flags"] & 2)
    return fields


def unpack_aux(frame):
    """Return raw board-axis inertial/magnetic fields and their per-sensor validity mask."""
    if frame.kind != AUX or len(frame.payload) != AUX_LAYOUT.size:
        raise ValueError("expected AUX")
    return dict(zip(AUX_FIELDS, AUX_LAYOUT.unpack(frame.payload)))


def unpack_device(frame):
    """Read servo discovery data; flags distinguish read model/mode from live feedback."""
    if frame.kind != DEVICE or len(frame.payload) != DEVICE_LAYOUT.size:
        raise ValueError("expected DEVICE")
    return dict(zip(DEVICE_FIELDS, DEVICE_LAYOUT.unpack(frame.payload)))

def unpack_profile(frame):
    """Decode board configuration and units. Servo endpoints require PROFILE flag bit 2."""
    if frame.kind != PROFILE or len(frame.payload) != PROFILE_LAYOUT.size:
        raise ValueError("expected PROFILE")
    return dict(zip(PROFILE_FIELDS, PROFILE_LAYOUT.unpack(frame.payload)))


def unpack_feedback(frame):
    """Decode an on-demand snapshot; board timestamps and action fields require their flags."""
    if frame.kind != FEEDBACK or len(frame.payload) != FEEDBACK_LAYOUT.size:
        raise ValueError("expected FEEDBACK")
    return dict(zip(FEEDBACK_FIELDS, FEEDBACK_LAYOUT.unpack(frame.payload)))


def monotonic_ms():
    return time.monotonic_ns() // 1_000_000


class Client:
    """Session/clock helper. One owner on the vision side and one outstanding clock probe.

    Methods return complete wire bytes; the caller chooses a serial adapter and handles partial
    writes. Times are vision-side monotonic milliseconds, including the source image timestamp.
    Each new physical connection needs a fresh HELLO exchange and clock synchronization.
    """

    def __init__(self):
        self.session = 0
        self.capabilities = 0
        self.max_lease_ms = 0
        self._seq = 0
        self._greeting = None
        self._probe = None
        self._clock = None

    def _frame(self, kind, data=b"", deadline=0):
        seq = self._seq
        self._seq = (self._seq + 1) & 0xffff
        return Frame(kind, self.session, seq, deadline, data)

    def hello(self):
        """Start a fresh handshake; invalidates prior motion and clock context on the host."""
        self.session = self.capabilities = self.max_lease_ms = 0
        self._clock = self._probe = None
        nonce = secrets.randbelow(U32_MASK) + 1
        frame = self._frame(HELLO, struct.pack("<I", nonce))
        self._greeting = (frame.seq, nonce)
        return encode(frame)

    def accept_welcome(self, frame):
        if frame.kind != WELCOME or len(frame.payload) != 10 or frame.session == 0:
            raise ValueError("invalid WELCOME")
        nonce, caps, lease = struct.unpack("<IIH", frame.payload)
        if self._greeting != (frame.seq, nonce) or not 1 <= lease <= 150:
            raise ValueError("stale WELCOME or unsupported lease")
        self.session, self.capabilities, self.max_lease_ms = frame.session, caps, lease
        self._greeting = None

    def _connected(self):
        if not self.session:
            raise ValueError("session handshake required")

    def sync(self, now_ms):
        self._connected()
        cookie = secrets.randbits(32)
        frame = self._frame(SYNC, struct.pack("<I", cookie))
        self._probe = (frame.seq, cookie, now_ms)
        return encode(frame)

    def accept_sync(self, frame, now_ms):
        """Reject stale/slow probes. Store a conservative board-clock lower bound.

        Board time is sampled at reply transmission, before arrival at the host. Advancing that
        timestamp from local receive time underestimates board time by the reverse-path delay.
        """
        self._connected()
        if (not self._probe or frame.kind != SYNC_REPLY or frame.session != self.session
                or len(frame.payload) != 12):
            raise ValueError("unexpected SYNC_REPLY")
        cookie, board_rx, board_tx = struct.unpack("<III", frame.payload)
        seq, expected, sent_at = self._probe
        if frame.seq != seq or cookie != expected:
            raise ValueError("stale SYNC_REPLY")
        rtt = now_ms - sent_at
        dwell = (board_tx - board_rx) & U32_MASK
        if not 0 <= rtt <= 50 or dwell > rtt + 2:
            raise ValueError("clock probe delay outside allowed interval")
        self._clock = (board_tx, now_ms, rtt)
        self._probe = None

    def _deadline(self, observed_at_ms, now_ms, lease_ms):
        self._connected()
        if not self._clock:
            raise ValueError("board clock synchronization required")
        stamp, received_at, rtt = self._clock
        if not 0 <= now_ms - received_at <= 1000:
            raise ValueError("resynchronize the board clock")
        if not 1 <= lease_ms <= self.max_lease_ms or observed_at_ms > now_ms:
            raise ValueError("invalid lease or future observation")
        # Reserve clock drift, timestamp quantization and the measured path uncertainty.
        guard = 3
        if observed_at_ms + lease_ms <= now_ms + rtt + guard:
            raise ValueError("observation too old for a useful command")
        return (stamp + (observed_at_ms - received_at) + lease_ms - guard) & U32_MASK

    def wheels(self, left_mm_s, right_mm_s, observed_at_ms, now_ms, lease_ms):
        if max(abs(left_mm_s), abs(right_mm_s)) > 300:
            raise ValueError("wheel speed exceeds 300 mm/s")
        end = self._deadline(observed_at_ms, now_ms, lease_ms)
        return encode(self._frame(WHEELS, struct.pack("<hh", left_mm_s, right_mm_s), end))

    def push(self, operation, extent_permille, observed_at_ms, now_ms, lease_ms):
        if operation not in (RELEASE, HOME, POSITION) or not 0 <= extent_permille <= 1000:
            raise ValueError("invalid push operation or extent")
        if operation != POSITION and extent_permille:
            raise ValueError("unused extent must be zero")
        end = self._deadline(observed_at_ms, now_ms, lease_ms)
        return encode(self._frame(PUSH, struct.pack("<BH", operation, extent_permille), end))

    def guide_pwm(self, pulse_us, observed_at_ms, now_ms, lease_ms):
        if type(pulse_us) is not int or (pulse_us != 0 and not 500 <= pulse_us <= 2500):
            raise ValueError("guide pulse must be 0 (off) or an integer in 500..2500 us")
        deadline = self._deadline(observed_at_ms, now_ms, lease_ms)
        return encode(self._frame(GUIDE_PWM, struct.pack("<H", pulse_us), deadline))

    def stop(self):
        """Generate an immediate stop, including before handshake or clock sync."""
        return encode(self._frame(STOP))

    def query(self, diagnostics=False):
        self._connected()
        return encode(self._frame(DIAG_QUERY if diagnostics else STATE_QUERY))

    def query_aux(self):
        self._connected()
        return encode(self._frame(AUX_QUERY))

    def query_device(self):
        self._connected()
        return encode(self._frame(DEVICE_QUERY))

    def _extended_query(self, kind):
        self._connected()
        if not self.capabilities & CAP_CONTROL_FEEDBACK:
            raise ValueError("board does not advertise control-feedback queries")
        return encode(self._frame(kind))

    def query_identity(self):
        self._connected()
        return encode(self._frame(IDENTITY_QUERY))

    def vision_ready(self, observed_at_ms, now_ms, lease_ms):
        deadline = self._deadline(observed_at_ms, now_ms, lease_ms)
        return encode(self._frame(VISION_READY, deadline=deadline))

    def query_profile(self):
        """Query actual compiled board limits, calibration and timing constants."""
        return self._extended_query(PROFILE_QUERY)

    def query_feedback(self):
        """Query a strictly correlated feedback snapshot, timestamps and active leases."""
        return self._extended_query(FEEDBACK_QUERY)

    def query_status_reply(self):
        """Request a STATUS_REPLY (0x8a), distinguishable from any unsolicited STATUS (0x83)."""
        return self._extended_query(STATUS_QUERY)


def probe_port(port):
    """Run a bench handshake, clock probe and sensor queries on an open PySerial-style port.

    The port must have a short read timeout (10 ms recommended). A new handshake can stop a
    running match. Only session, clock and query frames are sent.
    """
    client, decoder = Client(), Decoder()

    def exchange(wire, kind):
        request = decode_block(wire[1:-1])
        if port.write(wire) != len(wire):
            raise OSError("incomplete UART write")
        until = monotonic_ms() + 1000
        while monotonic_ms() < until:
            # Waiting on read(256) would delay short replies until the configured timeout.
            for reply in decoder.feed(port.read(min(256, max(1, port.in_waiting)))):
                if reply.seq != request.seq or (client.session and reply.session != client.session):
                    continue
                if reply.kind == ACK and reply.payload[0] == request.kind:
                    raise ValueError(f"board rejected request {request.kind:#x}, result {reply.payload[1]}")
                if reply.kind == kind:
                    return reply
        raise TimeoutError(f"no reply for request {request.kind:#x}")

    client.accept_welcome(exchange(client.hello(), WELCOME))
    reply = exchange(client.sync(monotonic_ms()), SYNC_REPLY)
    client.accept_sync(reply, monotonic_ms())
    if client.capabilities & CAP_CONTROL_FEEDBACK:
        status = unpack_status(exchange(client.query_status_reply(), STATUS_REPLY))
    else:
        status = unpack_status(exchange(client.query(), STATUS))
    diag = unpack_diag(exchange(client.query(diagnostics=True), DIAG))
    aux = unpack_aux(exchange(client.query_aux(), AUX))
    device = unpack_device(exchange(client.query_device(), DEVICE))
    report = dict(session=client.session, capabilities=client.capabilities,
                  max_lease_ms=client.max_lease_ms, status=status, diagnostics=diag,
                  auxiliary=aux, device=device)
    if client.capabilities & CAP_CONTROL_FEEDBACK:
        report["profile"] = unpack_profile(exchange(client.query_profile(), PROFILE))
        report["feedback"] = unpack_feedback(exchange(client.query_feedback(), FEEDBACK))
    report["bad_blocks"] = decoder.bad_blocks
    return report


def main():
    parser = argparse.ArgumentParser(description="Decode C-board v1 telemetry")
    commands = parser.add_subparsers(dest="command", required=True)
    decode = commands.add_parser("decode", help="decode complete hex wire record(s)")
    decode.add_argument("wire_hex")
    listen = commands.add_parser("listen", help="listen on a 3.3 V USB-UART; no transmissions")
    listen.add_argument("port")
    listen.add_argument("--seconds", type=float, default=5.0)
    probe = commands.add_parser("probe", help="bench handshake/sync/status/diag; a new session stops an active match")
    probe.add_argument("port")
    args = parser.parse_args()
    decoder = Decoder()

    def report(frame):
        fields = dict(type=frame.kind, session=frame.session, seq=frame.seq,
                      deadline_ms=frame.deadline_ms, payload_hex=frame.payload.hex())
        if frame.kind in (STATUS, STATUS_REPLY):
            fields["status"] = unpack_status(frame)
        elif frame.kind == DIAG:
            fields["diag"] = unpack_diag(frame)
        elif frame.kind == AUX:
            fields["aux"] = unpack_aux(frame)
        elif frame.kind == DEVICE:
            fields["device"] = unpack_device(frame)
        elif frame.kind == PROFILE:
            fields["profile"] = unpack_profile(frame)
        elif frame.kind == FEEDBACK:
            fields["feedback"] = unpack_feedback(frame)
        print(json.dumps(fields))

    if args.command == "decode":
        try:
            frames = decoder.feed(bytes.fromhex(args.wire_hex))
        except ValueError as error:
            parser.error(str(error))
        for frame in frames:
            report(frame)
        return int(not frames or decoder.bad_blocks > 0 or bool(decoder.block))
    import serial  # CLI adapter only. Codec and session helpers require no external packages.
    if args.command == "probe":
        with serial.Serial(args.port, 115200, timeout=0.01, write_timeout=0.1) as port:
            print(json.dumps(probe_port(port)))
        return 0
    if not 0 < args.seconds <= 3600:
        parser.error("--seconds must be in (0, 3600]")
    end = time.monotonic() + args.seconds
    with serial.Serial(args.port, 115200, timeout=0.05) as port:
        while time.monotonic() < end:
            for frame in decoder.feed(port.read(256)):
                report(frame)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
