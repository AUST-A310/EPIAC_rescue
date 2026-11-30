"""Match-facing MaixCAM2 API. One foreground owner per UART, all times in milliseconds."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable
import struct
import time

from . import measurements
from . import rescue_link as wire
from .odometry import Geometry, OdomSample, Odometry, Pose, signed_delta32
from .telemetry import (Ack, AckResult, Auxiliary, Capability, DeviceInfo, Diagnostics, Feedback,
                        Identity, MatchState, Profile, Status, Welcome, decode_telemetry)
from .transport import CommandRejected, ReplyTimeout, Transport, TransportError, open_maix_port


class UnsupportedFeature(RuntimeError):
    """The connected board did not advertise this interface."""


class OutcomeUnknown(RuntimeError):
    """An action was attempted but its acknowledgement was not obtained. No replay occurred."""

    def __init__(self, kind, seq, session):
        self.request_kind, self.seq, self.session = kind, seq, session
        super().__init__(f"unconfirmed action kind={kind:#x}, seq={seq}, session={session}")


@dataclass(frozen=True)
class ClockSync:
    """One accepted four-timestamp exchange; board times wrap at 32 bits."""
    host_sent_ms: int
    board_received_ms: int
    board_sent_ms: int
    host_received_ms: int

    @property
    def round_trip_ms(self) -> int:
        return self.host_received_ms - self.host_sent_ms

    def host_interval(self, board_ms: int, *, now_ms: int) -> tuple[int, int]:
        """Estimate a recent board sample's host time window, with a 3 ms drift/rounding allowance."""
        if type(board_ms) is not int or not 0 <= board_ms <= wire.U32_MASK:
            raise ValueError("expected uint32 board timestamp")
        offset = signed_delta32(board_ms, self.board_sent_ms)
        if not 0 <= now_ms - self.host_received_ms <= 1000 or abs(offset) > 2000:
            raise ValueError("timestamp is outside the clock alignment window")
        dwell = (self.board_sent_ms - self.board_received_ms) & wire.U32_MASK
        return (self.host_sent_ms + dwell + offset - 3, self.host_received_ms + offset + 3)


def _sleep_ms(ms):
    time.sleep(ms / 1000)


class CBoard:
    """Own a Maix or PySerial-style port; all motion is explicit, acknowledged and time-limited.

    Use open_maix() on the camera or pass an already-open port to CBoard(port). Context exit
    closes an owned port; emergency_stop() is the explicit terminal competition command.
    """

    def __init__(self, port, *, geometry: Geometry | None = None,
                 clock_ms: Callable[[], int] = wire.monotonic_ms,
                 sleep_ms: Callable[[int], None] = _sleep_ms, timeout_ms: int = 32,
                 owns_port: bool = False):
        if type(timeout_ms) is not int or timeout_ms <= 0:
            raise ValueError("timeout_ms must be a positive integer")
        if geometry is not None and not isinstance(geometry, Geometry):
            raise TypeError("expected calibrated Geometry")
        self._port, self._owns_port = port, owns_port
        self._clock_ms, self._sleep_ms, self._timeout = clock_ms, sleep_ms, timeout_ms
        self._manual_geometry = geometry
        self._io = Transport(port, clock_ms=clock_ms, sleep_ms=sleep_ms, on_frame=self._receive)
        self._closed = False
        self._invalidate()

    @classmethod
    def open_maix(cls, **options) -> CBoard:
        """Configure A21/TX, A22/RX and open UART4 on MaixCAM2. No handshake or motion."""
        port = open_maix_port()
        try:
            return cls(port, owns_port=True, **options)
        except Exception:
            port.close()
            raise

    def _invalidate(self):
        self._client = wire.Client()
        self.welcome = self.clock = self.profile = None
        self._status = self._session_started = self._pending_hello = None
        self.odometry = None
        # A geometry read from a board belongs to the negotiated session.
        self.geometry = self._manual_geometry
        self._odom = Odometry(self.geometry) if self.geometry is not None else None

    def _open(self):
        if self._closed:
            raise RuntimeError("CBoard is closed")

    def _connected(self):
        self._open()
        if self.welcome is None:
            raise RuntimeError("call connect() before using this interface")

    @property
    def host_rx_bad_frames(self) -> int:
        """Maix decoder's cumulative invalid COBS/CRC/shape blocks since opening this transport."""
        return self._io.decoder.bad_blocks

    @property
    def session(self) -> int:
        return self._client.session

    def now_ms(self) -> int:
        """Camera monotonic clock. Timestamp source observations, before inference or queuing."""
        return self._clock_ms()

    def _receive(self, frame):
        if (frame.kind not in (wire.STATUS, wire.STATUS_REPLY) or self.welcome is None
                or frame.session != self.session):
            return
        sample = decode_telemetry(frame, self.now_ms())
        if self._status is not None:
            delta = signed_delta32(sample.board_ms, self._status.board_ms)
            if delta < 0 or (delta == 0 and frame.kind != wire.STATUS_REPLY):
                return
        self._status = sample
        if self._odom is not None and not self.supports(Capability.EXTENDED_CONTROL):
            self.odometry = self._odom.observe(frame)

    def _request(self, data, kind, *, timeout_ms=None):
        self._open()
        try:
            return self._io.request(data, kind, timeout_ms=self._timeout if timeout_ms is None else timeout_ms)
        except CommandRejected as exc:
            if exc.result == AckResult.SESSION:  # RL_SESSION is returned in the board's current session.
                self._invalidate()
            raise

    def connect(self) -> Welcome:
        """Negotiate session, clock and advertised profile. A repeated call in-session is read-only.

        After a lost WELCOME, retry the same HELLO nonce. Creating a new session during RUNNING
        ends that round on the board. Packet loss never triggers automatic reconnection.
        """
        self._open()
        if self.welcome is None:
            if self._pending_hello is None:
                self._pending_hello = self._client.hello()
            reply = self._request(self._pending_hello, wire.WELCOME)
            self._client.accept_welcome(reply)
            self._session_started = self.now_ms()
            self.welcome = decode_telemetry(reply, self._session_started)
            self._pending_hello = None
            if self._odom is not None:
                self._odom.begin_session(self.session)
        if self.clock is None:
            self.sync_clock()
        if self.supports(Capability.EXTENDED_CONTROL) and self.profile is None:
            self.read_profile()
        return self.welcome

    def reconnect(self) -> Welcome:
        """Deliberately discard prior state and negotiate a new session; never replay an action."""
        self._open()
        self._invalidate()
        return self.connect()

    def supports(self, capabilities: Capability) -> bool:
        """True when every requested capability bit was advertised in WELCOME."""
        self._connected()
        return (self.welcome.capabilities & capabilities) == capabilities

    def sync_clock(self) -> ClockSync:
        """Refresh the board/host time mapping. A sync request does not renew either actuator."""
        return self._sync_clock(self._timeout)

    def _sync_clock(self, timeout_ms):
        self._connected()
        start = self.now_ms()
        reply = self._request(self._client.sync(start), wire.SYNC_REPLY, timeout_ms=timeout_ms)
        end = self.now_ms()
        self._client.accept_sync(reply, end)
        _, board_rx, board_tx = struct.unpack("<III", reply.payload)
        self.clock = ClockSync(start, board_rx, board_tx, end)
        return self.clock

    def poll(self) -> int:
        """Consume a bounded UART batch with no transmission; return the number of parsed frames."""
        self._open()
        return len(self._io.pump())

    def latest_status(self, max_age_ms: int = 100) -> Status | None:
        """Cached same-session STATUS or None. No I/O. Reject late snapshots when clocks are aligned."""
        if type(max_age_ms) is not int or max_age_ms < 0:
            raise ValueError("max_age_ms must be a nonnegative integer")
        s, now = self._status, self.now_ms()
        if s is None or not s.is_fresh(now, max_age_ms):
            return None
        if self.clock is None:
            return None
        try:
            earliest, latest = self.clock.host_interval(s.board_ms, now_ms=now)
        except ValueError:
            return None
        return s if earliest <= now and now - earliest <= max_age_ms and latest >= earliest else None

    def read_status(self) -> Status:
        """Request a match snapshot. New firmware uses a distinct reply type; legacy uses a FIFO barrier."""
        self._connected()
        if self.supports(Capability.EXTENDED_CONTROL):
            frame = self._request(self._client.query_status_reply(), wire.STATUS_REPLY)
            return decode_telemetry(frame, self.now_ms())
        # A successful cookie-bound SYNC drains earlier periodic STATUS frames from the same FIFO.
        # A legacy broadcast that collides with this query's seq is then a post-barrier snapshot.
        self.sync_clock()
        frame = self._request(self._client.query(), wire.STATUS)
        self._receive(frame)
        return self._status

    def _read(self, make, kind):
        self._connected()
        return decode_telemetry(self._request(make(), kind), self.now_ms())

    def read_diagnostics(self) -> Diagnostics:
        """UART errors, ADC raw/converted rails, reset flags and actuator diagnostics."""
        return self._read(lambda: self._client.query(diagnostics=True), wire.DIAG)

    def read_auxiliary(self) -> Auxiliary:
        """Board-axis gyro, magnetic field and IMU chip temperature with validity."""
        return self._read(self._client.query_aux, wire.AUX)

    def read_servo(self) -> DeviceInfo:
        """Read actual servo identity/mode and feedback including load, voltage, age and temperature."""
        return self._read(self._client.query_device, wire.DEVICE)

    def _optional_feedback(self):
        return self.read_feedback() if self.supports(Capability.EXTENDED_CONTROL) else None

    def read_wheels(self) -> measurements.Wheels:
        """Wheel counts, speeds, commanded targets and duty. Retains source timing and validity."""
        return measurements.wheels(self.read_status(), self._optional_feedback())

    def read_imu(self) -> measurements.Inertial:
        """Read corrected Z, accelerometer, raw gyro XYZ, field and die temperature; multiple samples."""
        return measurements.inertial(self.read_status(), self.read_auxiliary(), self._optional_feedback())

    def read_power(self) -> measurements.Power:
        """Main battery, motor/servo currents, branch rails and ADC raw values with separate validity."""
        return measurements.power(self.read_status(), self.read_diagnostics())

    def read_pusher(self) -> measurements.PusherReport:
        """Slow equipment inspection: pusher position, homing, release, current, fault, servo and target."""
        return measurements.pusher(self.read_status(), self.read_diagnostics(), self.read_servo(),
                                   self._optional_feedback())

    def _extended(self):
        if not self.supports(Capability.EXTENDED_CONTROL):
            raise UnsupportedFeature("this firmware does not advertise PROFILE/FEEDBACK")

    def read_identity(self) -> Identity:
        """Board purpose and exact commissioned digest. Old boards remain queryable via read_profile."""
        if not self.supports(Capability.IDENTITY):
            raise UnsupportedFeature("board does not advertise commissioned identity")
        return self._read(self._client.query_identity, wire.IDENTITY)

    def vision_ready(self, *, observed_at_ms: int, lease_ms: int = 120) -> Ack:
        """Admit a recent pre-start image. No motor or servo output. The physical KEY starts play."""
        if not self.supports(Capability.IDENTITY):
            raise UnsupportedFeature("board does not advertise pre-start vision admission")
        return self._action(self._client.vision_ready(*self._timing(observed_at_ms, lease_ms)))

    def read_profile(self) -> Profile:
        """Read the active firmware's wheel limits, encoder geometry and pusher calibration."""
        self._extended()
        self.profile = self._read(self._client.query_profile, wire.PROFILE)
        return self.profile

    def read_feedback(self) -> Feedback:
        """Solicited control feedback, true acquisition times, actuator leases and completion."""
        self._extended()
        f = self._read(self._client.query_feedback, wire.FEEDBACK)
        if self._odom is not None:
            if f.encoder_ms is None:
                self.odometry = self._odom.observe_counts(self.session, f.board_ms, None)
            else:
                self.odometry = self._odom.observe_counts(
                    self.session, f.encoder_ms, (f.left_counts, f.right_counts))
        return f

    def wait_for_start(self, timeout_ms: int) -> Status:
        """Wait for physical RUNNING. Return first observed RUNNING snapshot; send no wheel commands."""
        self._connected()
        if type(timeout_ms) is not int or timeout_ms <= 0:
            raise ValueError("positive wait timeout required")
        end = self.now_ms() + timeout_ms
        while (remaining := end - self.now_ms()) > 0:
            if self.clock is None or self.now_ms() - self.clock.host_received_ms >= 500:
                self._sync_clock(min(self._timeout, remaining))
            self.poll()
            if self.now_ms() >= end:
                break
            s = self.latest_status()
            if s is not None:
                if s.match_state == MatchState.RUNNING:
                    return s
                if s.match_state == MatchState.STOPPED:
                    raise RuntimeError(f"match already stopped: {s.stop_reason}")
            self._sleep_ms(min(2, max(0, end - self.now_ms())))
        raise TimeoutError("physical start not observed")

    def _timing(self, observed_at_ms, lease_ms):
        self._connected()
        if self.supports(Capability.EXTENDED_CONTROL) and self.profile is None:
            raise RuntimeError("complete connect() before requesting motion")
        if type(observed_at_ms) is not int or not self._session_started <= observed_at_ms <= self.now_ms():
            raise ValueError("observation must belong to this session and use the camera monotonic clock")
        if type(lease_ms) is not int or not 1 <= lease_ms <= self.welcome.max_lease_ms:
            raise ValueError("invalid command lease")
        if self.clock is None or self.now_ms() - self.clock.host_received_ms >= 500:
            self.sync_clock()
        return observed_at_ms, self.now_ms(), lease_ms

    def _action(self, data):
        sent = wire.decode_block(data[1:-1])
        try:
            frame = self._request(data, wire.ACK)
        except (ReplyTimeout, TransportError) as exc:
            raise OutcomeUnknown(sent.kind, sent.seq, sent.session) from exc
        return decode_telemetry(frame, self.now_ms())

    def set_wheel_speeds(self, left_mm_s: int, right_mm_s: int, *, observed_at_ms: int,
                         lease_ms: int = 100) -> Ack:
        """Physical wheels; forward positive mm/s. ACK confirms acceptance of this one frame."""
        self._connected()
        limit = self.profile.max_wheel_mm_s if self.profile and self.profile.config_valid else 300
        if any(type(v) is not int or abs(v) > min(limit, 300) for v in (left_mm_s, right_mm_s)):
            raise ValueError("wheel speeds must be integer mm/s within the board limit")
        times = self._timing(observed_at_ms, lease_ms)
        return self._action(self._client.wheels(left_mm_s, right_mm_s, *times))

    def set_twist(self, linear_m_s: float, yaw_rad_s: float, *, observed_at_ms: int,
                  lease_ms: int = 100) -> Ack:
        """Vehicle twist: x forward in m/s, positive yaw left in rad/s. Requires measured Geometry."""
        if self.geometry is None:
            raise ValueError("set_twist requires measured track and wheel circumferences")
        limit = self.profile.max_wheel_mm_s if self.profile and self.profile.config_valid else 300
        left, right = self.geometry.wheel_targets(linear_m_s, yaw_rad_s, limit)
        return self.set_wheel_speeds(left, right, observed_at_ms=observed_at_ms, lease_ms=lease_ms)

    def hold(self, *, lease_ms: int = 100) -> Ack:
        """Send one zero-wheel heartbeat now; preserves a running match. Repeat while stationary."""
        return self.set_wheel_speeds(0, 0, observed_at_ms=self.now_ms(), lease_ms=lease_ms)

    def _push(self, operation, extent, observed_at_ms, lease_ms):
        times = self._timing(observed_at_ms, lease_ms)
        return self._action(self._client.push(operation, extent, *times))

    def home_pusher(self, *, observed_at_ms: int, lease_ms: int = 100) -> Ack:
        """Request or renew HOME in SETUP or RUNNING. Verify progress through read_feedback()."""
        return self._push(wire.HOME, 0, observed_at_ms, lease_ms)

    def position_pusher(self, extent_permille: int, *, observed_at_ms: int, lease_ms: int = 100) -> Ack:
        """Request or renew a calibrated target, 0 retracted to 1000 extended. Requires homing."""
        if type(extent_permille) is not int or not 0 <= extent_permille <= 1000:
            raise ValueError("extent must be integer permille in 0..1000")
        return self._push(wire.POSITION, extent_permille, observed_at_ms, lease_ms)

    def retract_pusher(self, *, observed_at_ms: int, lease_ms: int = 100) -> Ack:
        """Request return to the calibrated zero position; torque remains enabled until release."""
        return self.position_pusher(0, observed_at_ms=observed_at_ms, lease_ms=lease_ms)

    def release_pusher(self, *, lease_ms: int = 100) -> Ack:
        """Request torque release now. Observe read_feedback().pusher_stowed before driving."""
        return self._push(wire.RELEASE, 0, self.now_ms(), lease_ms)

    def push_cycle(self, extent_permille: int | None, *, observed_at_ms: int,
                   lease_ms: int = 100) -> Ack:
        """RUNNING only: zero wheels, then HOME (None) or POSITION (0..1000), once per decision.

        Each command gets an independent ACK. If the second fails, the zero-wheel request may
        already have been accepted. No hidden renewals. Reuse the source timestamp unchanged.
        """
        if extent_permille is not None and (type(extent_permille) is not int or not 0 <= extent_permille <= 1000):
            raise ValueError("extent must be None or integer permille in 0..1000")
        self.hold(lease_ms=lease_ms)
        kwargs = dict(observed_at_ms=observed_at_ms, lease_ms=lease_ms)
        return self.home_pusher(**kwargs) if extent_permille is None else self.position_pusher(extent_permille, **kwargs)

    def set_guide_pulse(self, pulse_us: int, *, observed_at_ms: int,
                        lease_ms: int = 100) -> Ack:
        """Request a PWM pulse width in µs in the servo-only KEY SETUP window.

        Zero stops the pulse train and exits SETUP. Repeat a nonzero request to
        keep it active. ACK confirms the request, and the linkage is observed separately.
        """
        if not self.supports(Capability.GUIDE_PWM):
            raise UnsupportedFeature("this firmware does not advertise the SPT5425LV bench")
        times = self._timing(observed_at_ms, lease_ms)
        return self._action(self._client.guide_pwm(pulse_us, *times))

    def emergency_stop(self) -> Ack:
        """Immediate terminal STOP; usable before handshake and without clock synchronization."""
        self._open()
        ack = self._action(self._client.stop())
        if self.session and ack.session != self.session:
            self._invalidate()
        self._status = None  # A snapshot captured before STOP cannot indicate readiness afterward.
        return ack

    def use_board_geometry(self, track_m: float, *, pose: Pose = Pose()) -> Geometry:
        """Configure twist and odometry with measured track plus the board's active wheel settings.

        Anchor at the encoder sample read during this call. Changing geometry intentionally sets
        a new local pose. A failed query or invalid calibration preserves the previous geometry.
        """
        self._extended()
        p = self.profile or self.read_profile()
        if not p.config_valid:
            raise ValueError("board profile is invalid")
        geometry = Geometry(track_m, p.left_circumference_um / 1_000_000,
                            p.right_circumference_um / 1_000_000,
                            p.left_counts_per_turn, p.right_counts_per_turn)
        odom = Odometry(geometry)
        odom.begin_session(self.session, pose)
        f = self.read_feedback()
        stamp = f.board_ms if f.encoder_ms is None else f.encoder_ms
        counts = None if f.encoder_ms is None else (f.left_counts, f.right_counts)
        sample = odom.observe_counts(self.session, stamp, counts)
        self.geometry, self._odom, self.odometry = geometry, odom, sample
        return geometry

    def reset_pose(self, pose: Pose = Pose()) -> OdomSample:
        """Re-anchor host odometry after external localization, preserving match and board session."""
        self._connected()
        if self._odom is None:
            raise ValueError("reset_pose requires Geometry")
        if self.supports(Capability.EXTENDED_CONTROL):
            f = self.read_feedback()
            stamp = f.board_ms if f.encoder_ms is None else f.encoder_ms
            counts = None if f.encoder_ms is None else (f.left_counts, f.right_counts)
        else:
            s = self.read_status()
            stamp = s.board_ms
            counts = None if s.left_counts is None else (s.left_counts, s.right_counts)
        self._odom.begin_session(self.session, pose)
        self.odometry = self._odom.observe_counts(self.session, stamp, counts)
        return self.odometry

    def close(self) -> None:
        """Discard client state, close an owned port. No implicit transmission or motion replay."""
        if not self._closed:
            self._invalidate()
            self._closed = True
            if self._owns_port:
                self._port.close()

    def __enter__(self):
        self._open()
        return self

    def __exit__(self, *_):
        self.close()
