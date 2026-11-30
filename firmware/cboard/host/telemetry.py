"""Typed Maix-side views of the C board's v1 replies (see docs/protocol.md).

A missing measurement is None; a measured zero is 0. Mask objects keep unknown
bits, and a future enum value is returned as the original integer. Board and
camera timestamps belong to different monotonic clocks.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum, IntFlag
import struct

if __package__:
    from . import rescue_link as wire
else:
    import rescue_link as wire


class Capability(IntFlag):
    """WELCOME reports installed/configured functions at handshake, not sample validity."""
    ENCODERS = 1 << 0
    TB6612 = 1 << 1
    DRV8874 = 1 << 2
    GYRO_SEEN = 1 << 3
    ACCEL_SEEN = 1 << 4
    BATTERY_CALIBRATED = 1 << 5
    BRIDGE_CURRENTS_CALIBRATED = 1 << 6
    PUSHER = 1 << 7
    HOME_SWITCH = 1 << 8
    ADS1015 = 1 << 9
    MOTION_ENABLED = 1 << 10
    EXTENDED_CONTROL = 1 << 11
    IDENTITY = 1 << 12
    COMPACT_TB6612 = 1 << 13
    GUIDE_PWM = 1 << 14


class MatchState(IntEnum):
    LOCKED = 0
    READY = 1
    RUNNING = 2
    STOPPED = 3
    SETUP = 4


class StopReason(IntEnum):
    NONE = 0
    KEY = 1
    REMOTE = 2
    LEASE = 3
    FAULT = 4
    TIME = 5
    LATE = 6


class Fault(IntFlag):
    NONE = 0
    CONFIG = 1 << 0
    BOARD = 1 << 1
    LINK = 1 << 2
    BRIDGE = 1 << 3
    ENCODER = 1 << 4
    STALL = 1 << 5
    REVERSE = 1 << 6
    IMU = 1 << 7
    BATTERY = 1 << 8
    PUSHER = 1 << 9
    TIMING = 1 << 10
    RNG = 1 << 11


class PushState(IntEnum):
    OFFLINE = 0
    IDLE = 1
    HOMING = 2
    MOVING = 3
    HOLD = 4
    FAULT = 5


class PushFault(IntEnum):
    OK = 0
    BAD_CONFIG = 1
    BUS = 2
    SERVO_ALARM = 3
    WRONG_MODE = 4
    LIMIT = 5
    OVERLOAD = 6
    TIMEOUT = 7


class RequestType(IntEnum):
    HELLO = wire.HELLO
    SYNC = wire.SYNC
    STATE_QUERY = wire.STATE_QUERY
    DIAG_QUERY = wire.DIAG_QUERY
    AUX_QUERY = wire.AUX_QUERY
    DEVICE_QUERY = wire.DEVICE_QUERY
    IDENTITY_QUERY = wire.IDENTITY_QUERY
    VISION_READY = wire.VISION_READY
    PROFILE_QUERY = wire.PROFILE_QUERY
    FEEDBACK_QUERY = wire.FEEDBACK_QUERY
    STATUS_QUERY = wire.STATUS_QUERY
    WHEELS = wire.WHEELS
    PUSH = wire.PUSH
    GUIDE_PWM = wire.GUIDE_PWM
    STOP = wire.STOP


class AckResult(IntEnum):
    OK = 0
    SESSION = 1
    SEQUENCE = 2
    EXPIRED = 3
    STATE = 4
    RANGE = 5
    UNAVAILABLE = 6
    FAULT = 7


class StatusValid(IntFlag):
    ENCODERS = 1 << 0
    GYRO = 1 << 1
    ACCEL = 1 << 2
    BATTERY = 1 << 3
    LEFT_CURRENT = 1 << 4
    RIGHT_CURRENT = 1 << 5
    PUSH_POSITION = 1 << 6
    PUSH_CURRENT = 1 << 7
    HOME = 1 << 8
    PUSH_ERROR = 1 << 9


class InputFlag(IntFlag):
    KEY = 1
    HOME = 2


class DiagnosticFlag(IntFlag):
    BATTERY_RAW = 1
    ADS0 = 2
    ADS1 = 4
    ADS2 = 8
    ADS3 = 16
    RAIL5 = 32
    RAIL6 = 64
    TORQUE_OFF_CONFIRMED = 128


class ServoFlag(IntFlag):
    HOMED = 1
    CURRENT_RAW_VALID = 2


class AuxValid(IntFlag):
    GYRO = 1
    MAGNETIC = 2
    TEMPERATURE = 4


class DeviceFlag(IntFlag):
    MODEL_SEEN = 1
    MODE_SEEN = 2
    FEEDBACK_FRESH = 4
    OBSERVE_ONLY = 8


def _known_or_raw(enum_type, value):
    try:
        return enum_type(value)
    except ValueError:
        return value


class ProfileFlag(IntFlag):
    CONFIG_VALID = 1
    PUSHER_CONFIGURED = 2
    PUSH_CALIBRATED = 4
    OBSERVE_ONLY = 8


class FeedbackFlag(IntFlag):
    ENCODERS = 1 << 0
    GYRO = 1 << 1
    ACCEL = 1 << 2
    LAST_ACTION = 1 << 3
    WHEEL_LEASE = 1 << 4
    PUSH_LEASE = 1 << 5
    PUSHER_STOWED = 1 << 6
    HOMED = 1 << 7
    TORQUE_OFF_CONFIRMED = 1 << 8
    PUSH_COMPLETE = 1 << 9
    WHEELS_PERMITTED = 1 << 10
    PUSH_POSITION = 1 << 11


class PushAction(IntEnum):
    RELEASE = wire.RELEASE
    HOME = wire.HOME
    POSITION = wire.POSITION


@dataclass(frozen=True)
class Received:
    """One reply. seq is an echoed request number or an independent STATUS sequence."""
    session: int
    seq: int
    received_at_ms: int

    def age_ms(self, now_ms: int) -> int:
        """Time in the camera since receipt, excluding UART and queue latency before receipt."""
        if now_ms < self.received_at_ms:
            raise ValueError("now_ms precedes received_at_ms on the camera clock")
        return now_ms - self.received_at_ms

    def is_fresh(self, now_ms: int, max_age_ms: int) -> bool:
        """Check the receipt age against the caller's limit; future receipts fail closed."""
        if max_age_ms < 0:
            raise ValueError("max_age_ms must be nonnegative")
        return 0 <= now_ms - self.received_at_ms <= max_age_ms


@dataclass(frozen=True)
class Identity(Received):
    """Commissioning purpose, measured-config SHA-256 and clean source Git revision if known."""
    mode: str
    profile_sha256: str | None
    source_revision: str | None


@dataclass(frozen=True)
class Welcome(Received):
    """A validated connection also requires Client.accept_welcome() to match the nonce."""
    nonce: int
    capabilities: Capability
    max_lease_ms: int


@dataclass(frozen=True)
class Ack(Received):
    """OK means the board accepted the requested action; observe feedback for completion."""
    request_type: RequestType | int
    result: AckResult | int

    @property
    def accepted(self) -> bool:
        return self.result == AckResult.OK


@dataclass(frozen=True)
class Status(Received):
    """Actual wheel speeds in physical left/right order; positive is forward.

    Angular rate is bias-corrected sensor Z. Duty is the logical controller
    request in signed permille. push_error is the servo's alarm byte (a prior
    alarm may be latched); Diagnostics.push_fault is the controller's own code.
    """
    board_ms: int
    elapsed_ms: int
    faults: Fault
    valid: StatusValid
    match_state: MatchState | int
    push_state: PushState | int
    stop_reason: StopReason | int
    inputs: InputFlag
    left_counts: int | None
    right_counts: int | None
    left_mm_s: int | None
    right_mm_s: int | None
    gyro_z_mrad_s: int | None
    accel_mg: tuple[int, int, int] | None
    battery_mv: int | None
    left_ma: int | None
    right_ma: int | None
    push_position_ticks: int | None
    push_ma: int | None
    left_permille: int
    right_permille: int
    push_error: int | None

    @property
    def key_pressed(self) -> bool:
        return bool(self.inputs & InputFlag.KEY)

    @property
    def home_active(self) -> bool | None:
        """Raw home switch level when configured. Homing completion is Diagnostics.homed."""
        if self.valid & StatusValid.HOME:
            return bool(self.inputs & InputFlag.HOME)
        return None


@dataclass(frozen=True)
class Diagnostics(Received):
    """Raw counts and scaled voltages are gated independently; DIAG has no board timestamp."""
    reset_flags: int
    uart_errors: int
    bad_frames: int
    tx_drops: int
    valid: DiagnosticFlag
    servo_flags: ServoFlag
    battery_raw: int | None
    ads_raw: tuple[int | None, int | None, int | None, int | None]
    rail5_mv: int | None
    rail6_mv: int | None
    push_fault: PushFault | int
    push_state: PushState | int
    servo_raw_current: int | None

    @property
    def torque_off_confirmed(self) -> bool:
        """Snapshot of the controller's torque register readback."""
        return bool(self.valid & DiagnosticFlag.TORQUE_OFF_CONFIRMED)

    @property
    def homed(self) -> bool:
        return bool(self.servo_flags & ServoFlag.HOMED)


@dataclass(frozen=True)
class Auxiliary(Received):
    """Uncompensated gyro in sensor coordinates; magnetic field in µT, temperature in °C."""
    board_ms: int
    valid: AuxValid
    gyro_mrad_s: tuple[int, int, int] | None
    magnetic_ut: tuple[float, float, float] | None
    temperature_c: float | None
    magnetic_age_ms: int | None  # Board-side age at reply generation; measured from request.


@dataclass(frozen=True)
class DeviceInfo(Received):
    """Model and mode persist once read. Feedback fields require a fresh servo reply."""
    board_ms: int
    servo_uart_errors: int
    flags: DeviceFlag
    model: int | None
    mode: int | None
    load_permille: int | None
    voltage_mv: int | None
    temperature_c: int | None
    feedback_age_ms: int | None  # Board-side age at reply generation.
    raw_current: int | None

    @property
    def observe_only(self) -> bool:
        return bool(self.flags & DeviceFlag.OBSERVE_ONLY)


@dataclass(frozen=True)
class Profile(Received):
    """Applied settings, or None when the C board rejected its profile.

    A valid cutoff_mv of zero disables the voltage threshold. The three scheduler
    periods are firmware constants and are returned even with an invalid profile.
    """
    flags: ProfileFlag
    max_wheel_mm_s: int | None
    max_pwm_permille: int | None
    accel_um_s2: int | None
    left_circumference_um: int | None
    right_circumference_um: int | None
    left_counts_per_turn: int | None
    right_counts_per_turn: int | None
    home_ticks: int | None
    end_ticks: int | None
    tolerance_ticks: int | None
    cutoff_mv: int | None
    match_duration_ms: int
    control_period_ms: int
    status_period_ms: int

    @property
    def config_valid(self) -> bool:
        return bool(self.flags & ProfileFlag.CONFIG_VALID)

    @property
    def pusher_configured(self) -> bool:
        return bool(self.flags & ProfileFlag.PUSHER_CONFIGURED)

    @property
    def push_calibrated(self) -> bool:
        return bool(self.flags & ProfileFlag.PUSH_CALIBRATED)

    @property
    def observe_only(self) -> bool:
        return bool(self.flags & ProfileFlag.OBSERVE_ONLY)


@dataclass(frozen=True)
class Feedback(Received):
    """Accepted wheel targets and action progress with board-clock sample times.

    Lease values are remaining milliseconds at the board snapshot. A zero lease is
    inactive. push_started_seq refers to the start of one physical action across
    renewals. Compare it to the submitted command before treating completion as yours.
    """
    board_ms: int
    flags: FeedbackFlag
    encoder_ms: int | None
    gyro_ms: int | None
    accel_ms: int | None
    push_feedback_ms: int | None
    last_action_seq: int | None
    last_action_kind: RequestType | int | None
    requested_left_mm_s: int
    requested_right_mm_s: int
    push_action: PushAction | int | None
    push_extent_permille: int | None
    push_started_seq: int | None
    wheel_lease_ms: int
    push_lease_ms: int
    left_counts: int | None
    right_counts: int | None
    left_mm_s: int | None
    right_mm_s: int | None
    gyro_z_mrad_s: int | None
    accel_mg: tuple[int, int, int] | None
    push_position_ticks: int | None

    def _sample_age(self, stamp: int | None) -> int | None:
        # Both operands are on the board clock. Its millisecond counter wraps at 2^32.
        return None if stamp is None else (self.board_ms - stamp) & 0xffffffff

    @property
    def encoder_age_ms(self) -> int | None:
        return self._sample_age(self.encoder_ms)

    @property
    def gyro_age_ms(self) -> int | None:
        return self._sample_age(self.gyro_ms)

    @property
    def accel_age_ms(self) -> int | None:
        return self._sample_age(self.accel_ms)

    @property
    def push_feedback_age_ms(self) -> int | None:
        return self._sample_age(self.push_feedback_ms)

    @property
    def wheel_lease_active(self) -> bool:
        return bool(self.flags & FeedbackFlag.WHEEL_LEASE)

    @property
    def push_lease_active(self) -> bool:
        return bool(self.flags & FeedbackFlag.PUSH_LEASE)

    @property
    def pusher_stowed(self) -> bool:
        return bool(self.flags & FeedbackFlag.PUSHER_STOWED)

    @property
    def homed(self) -> bool:
        return bool(self.flags & FeedbackFlag.HOMED)

    @property
    def torque_off_confirmed(self) -> bool:
        return bool(self.flags & FeedbackFlag.TORQUE_OFF_CONFIRMED)

    @property
    def push_complete(self) -> bool:
        return self.push_lease_active and bool(self.flags & FeedbackFlag.PUSH_COMPLETE)

    def completed_for(self, first_ack: Ack) -> bool:
        """Match a held HOME/POSITION to its *first* accepted PUSH in this session.

        Renewals receive their own ACK sequences; retain the original ACK until
        completion or release. This compares the snapshot, whose receipt age
        the caller can bound with is_fresh().
        """
        return (
            isinstance(first_ack, Ack)
            and self.session != 0
            and first_ack.session == self.session
            and first_ack.request_type == RequestType.PUSH
            and first_ack.accepted
            and self.push_action in (PushAction.HOME, PushAction.POSITION)
            and self.push_complete
            and self.push_started_seq == first_ack.seq
        )

    @property
    def wheels_permitted(self) -> bool:
        """Local nonzero-wheel admission at snapshot time; a later ACK is authoritative."""
        return bool(self.flags & FeedbackFlag.WHEELS_PERMITTED)


def _status(frame, meta):
    d = wire.unpack_status(frame)
    v = StatusValid(d["valid"])

    def field(key, required):
        return d[key] if v & required else None

    return Status(
        **meta, board_ms=d["now_ms"], elapsed_ms=d["elapsed_ms"], faults=Fault(d["faults"]),
        valid=v, match_state=_known_or_raw(MatchState, d["match_state"]),
        push_state=_known_or_raw(PushState, d["push_state"]),
        stop_reason=_known_or_raw(StopReason, d["stop_reason"]), inputs=InputFlag(d["inputs"]),
        left_counts=field("left_counts", StatusValid.ENCODERS),
        right_counts=field("right_counts", StatusValid.ENCODERS),
        left_mm_s=field("left_mm_s", StatusValid.ENCODERS),
        right_mm_s=field("right_mm_s", StatusValid.ENCODERS),
        gyro_z_mrad_s=field("gyro_z_mrad_s", StatusValid.GYRO),
        accel_mg=(d["accel_x_mg"], d["accel_y_mg"], d["accel_z_mg"]) if v & StatusValid.ACCEL else None,
        battery_mv=field("battery_mv", StatusValid.BATTERY),
        left_ma=field("left_ma", StatusValid.LEFT_CURRENT),
        right_ma=field("right_ma", StatusValid.RIGHT_CURRENT),
        push_position_ticks=field("push_position", StatusValid.PUSH_POSITION),
        push_ma=field("push_ma", StatusValid.PUSH_CURRENT),
        left_permille=d["left_permille"], right_permille=d["right_permille"],
        push_error=field("push_error", StatusValid.PUSH_ERROR),
    )


def _diagnostics(frame, meta):
    d = wire.unpack_diag(frame)
    v = DiagnosticFlag(d["diag_valid"])
    flags = ServoFlag(d["servo_flags"])
    channels = (DiagnosticFlag.ADS0, DiagnosticFlag.ADS1, DiagnosticFlag.ADS2, DiagnosticFlag.ADS3)
    return Diagnostics(
        **meta, reset_flags=d["reset_flags"], uart_errors=d["uart_errors"], bad_frames=d["bad_frames"],
        tx_drops=d["tx_drops"], valid=v, servo_flags=flags,
        battery_raw=d["raw_battery"] if v & DiagnosticFlag.BATTERY_RAW else None,
        ads_raw=tuple(d["ads" + str(i)] if v & bit else None for i, bit in enumerate(channels)),
        rail5_mv=d["rail5_mv"] if v & DiagnosticFlag.RAIL5 else None,
        rail6_mv=d["rail6_mv"] if v & DiagnosticFlag.RAIL6 else None,
        push_fault=_known_or_raw(PushFault, d["servo_error"]),
        push_state=_known_or_raw(PushState, d["servo_state"]),
        servo_raw_current=d["servo_raw_current"] if flags & ServoFlag.CURRENT_RAW_VALID else None,
    )


def _auxiliary(frame, meta):
    d = wire.unpack_aux(frame)
    v = AuxValid(d["valid"])
    gyro = (d["gyro_x_mrad_s"], d["gyro_y_mrad_s"], d["gyro_z_mrad_s"])
    magnetic = tuple(d["mag_" + axis + "_decimicrotesla"] / 10 for axis in "xyz")
    return Auxiliary(
        **meta, board_ms=d["now_ms"], valid=v, gyro_mrad_s=gyro if v & AuxValid.GYRO else None,
        magnetic_ut=magnetic if v & AuxValid.MAGNETIC else None,
        temperature_c=d["temperature_centi_c"] / 100 if v & AuxValid.TEMPERATURE else None,
        magnetic_age_ms=d["mag_age_ms"] if v & AuxValid.MAGNETIC else None,
    )


def _device(frame, meta):
    d = wire.unpack_device(frame)
    flags = DeviceFlag(d["flags"])
    fresh = bool(flags & DeviceFlag.FEEDBACK_FRESH)
    return DeviceInfo(
        **meta, board_ms=d["now_ms"], servo_uart_errors=d["servo_uart_errors"], flags=flags,
        model=d["model"] if flags & DeviceFlag.MODEL_SEEN else None,
        mode=d["mode"] if flags & DeviceFlag.MODE_SEEN else None,
        load_permille=d["load_permille"] if fresh else None,
        voltage_mv=d["voltage_decivolts"] * 100 if fresh else None,
        temperature_c=d["temperature_c"] if fresh else None,
        feedback_age_ms=d["feedback_age_ms"] if fresh else None,
        raw_current=d["raw_current"] if fresh else None,
    )


def _profile(frame, meta):
    d = wire.unpack_profile(frame)
    flags = ProfileFlag(d["flags"])
    if not flags & ProfileFlag.CONFIG_VALID:
        for key in ("max_wheel_mm_s", "max_pwm_permille", "accel_um_s2", "left_circumference_um",
                    "right_circumference_um", "left_counts_per_turn", "right_counts_per_turn", "cutoff_mv"):
            d[key] = None
    if not (flags & ProfileFlag.CONFIG_VALID and flags & ProfileFlag.PUSH_CALIBRATED):
        for key in ("home_ticks", "end_ticks", "tolerance_ticks"):
            d[key] = None
    d["flags"] = flags
    return Profile(**meta, **d)


def _feedback(frame, meta):
    d = wire.unpack_feedback(frame)
    f = FeedbackFlag(d["flags"])
    push_known = bool(f & FeedbackFlag.PUSH_LEASE)
    return Feedback(
        **meta, board_ms=d["now_ms"], flags=f,
        encoder_ms=d["encoder_ms"] if f & FeedbackFlag.ENCODERS else None,
        gyro_ms=d["gyro_ms"] if f & FeedbackFlag.GYRO else None,
        accel_ms=d["accel_ms"] if f & FeedbackFlag.ACCEL else None,
        push_feedback_ms=d["push_feedback_ms"] if f & FeedbackFlag.PUSH_POSITION else None,
        last_action_seq=d["last_action_seq"] if f & FeedbackFlag.LAST_ACTION else None,
        last_action_kind=_known_or_raw(RequestType, d["last_action_kind"]) if f & FeedbackFlag.LAST_ACTION else None,
        requested_left_mm_s=d["requested_left_mm_s"], requested_right_mm_s=d["requested_right_mm_s"],
        push_action=_known_or_raw(PushAction, d["push_action"]) if push_known else None,
        push_extent_permille=d["push_extent_permille"] if push_known else None,
        push_started_seq=d["push_started_seq"] if push_known else None,
        wheel_lease_ms=d["wheel_lease_ms"], push_lease_ms=d["push_lease_ms"],
        left_counts=d["left_counts"] if f & FeedbackFlag.ENCODERS else None,
        right_counts=d["right_counts"] if f & FeedbackFlag.ENCODERS else None,
        left_mm_s=d["left_mm_s"] if f & FeedbackFlag.ENCODERS else None,
        right_mm_s=d["right_mm_s"] if f & FeedbackFlag.ENCODERS else None,
        gyro_z_mrad_s=d["gyro_z_mrad_s"] if f & FeedbackFlag.GYRO else None,
        accel_mg=(d["accel_x_mg"], d["accel_y_mg"], d["accel_z_mg"]) if f & FeedbackFlag.ACCEL else None,
        push_position_ticks=d["push_position_ticks"] if f & FeedbackFlag.PUSH_POSITION else None,
    )


Telemetry = Identity | Status | Diagnostics | Auxiliary | DeviceInfo | Ack | Welcome | Profile | Feedback


def decode_telemetry(frame: wire.Frame, received_at_ms: int) -> Telemetry:
    """Decode one complete reply; the transport associates the current session and request.

    received_at_ms is a camera monotonic timestamp taken when reading this frame.
    The raw integer layouts remain accessible through the rescue_link module.
    """
    meta = dict(session=frame.session, seq=frame.seq, received_at_ms=received_at_ms)
    if frame.kind == wire.IDENTITY and len(frame.payload) == 54:
        schema, mode = frame.payload[:2]
        if schema != 1:
            raise ValueError("unsupported identity schema")
        kinds = ("diagnostic", "raised", "rehearsal", "match")
        digest, source = frame.payload[2:34], frame.payload[34:]
        return Identity(**meta, mode=kinds[mode] if mode < len(kinds) else "unknown",
                        profile_sha256=digest.hex() if any(digest) else None,
                        source_revision=source.hex() if any(source) else None)
    if frame.kind in (wire.STATUS, wire.STATUS_REPLY):
        return _status(frame, meta)
    if frame.kind == wire.DIAG:
        return _diagnostics(frame, meta)
    if frame.kind == wire.AUX:
        return _auxiliary(frame, meta)
    if frame.kind == wire.DEVICE:
        return _device(frame, meta)
    if frame.kind == wire.PROFILE:
        return _profile(frame, meta)
    if frame.kind == wire.FEEDBACK:
        return _feedback(frame, meta)
    if frame.kind == wire.WELCOME and len(frame.payload) == wire.LENGTHS[wire.WELCOME]:
        nonce, caps, lease = struct.unpack("<IIH", frame.payload)
        return Welcome(**meta, nonce=nonce, capabilities=Capability(caps), max_lease_ms=lease)
    if frame.kind == wire.ACK and len(frame.payload) == wire.LENGTHS[wire.ACK]:
        request, result = frame.payload
        return Ack(**meta, request_type=_known_or_raw(RequestType, request), result=_known_or_raw(AckResult, result))
    raise ValueError("unsupported reply type or incorrect payload length")
