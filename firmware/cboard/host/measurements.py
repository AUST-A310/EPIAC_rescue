"""Business views built from replies of one C-board session.

Each view keeps its source replies and their individual received_at_ms values.
Polling several queries does not produce a simultaneous hardware sample. For
sensor fusion use the individual board acquisition times, when available.
"""
from __future__ import annotations

from dataclasses import dataclass

if __package__:
    from .telemetry import Ack, Auxiliary, DeviceInfo, Diagnostics, Feedback, PushAction, PushFault, PushState, Status
else:
    from telemetry import Ack, Auxiliary, DeviceInfo, Diagnostics, Feedback, PushAction, PushFault, PushState, Status


def _same_session(status, *other):
    if not status.session or any(r is not None and r.session != status.session for r in other):
        raise ValueError("measurement sources require the same nonzero session")


@dataclass(frozen=True)
class Wheels:
    """Physical wheel measurements are forward-positive.

    Counts and mm/s use FEEDBACK if supported, else STATUS. The duty requests
    (signed permille) are from STATUS. Requested speed, lease and local motion
    admission require FEEDBACK. encoder_ms is on the board clock.
    """
    status: Status
    feedback: Feedback | None
    left_counts: int | None
    right_counts: int | None
    left_mm_s: int | None
    right_mm_s: int | None
    left_permille: int
    right_permille: int
    encoder_ms: int | None
    requested_left_mm_s: int | None
    requested_right_mm_s: int | None
    wheel_lease_ms: int | None
    wheels_permitted: bool | None


def wheels(status: Status, feedback: Feedback | None = None) -> Wheels:
    """Group wheel counts, speeds, target and controller output."""
    _same_session(status, feedback)
    drive = feedback if feedback is not None else status
    return Wheels(
        status=status, feedback=feedback, left_counts=drive.left_counts, right_counts=drive.right_counts,
        left_mm_s=drive.left_mm_s, right_mm_s=drive.right_mm_s,
        left_permille=status.left_permille, right_permille=status.right_permille,
        encoder_ms=feedback.encoder_ms if feedback is not None else None,
        requested_left_mm_s=feedback.requested_left_mm_s if feedback is not None else None,
        requested_right_mm_s=feedback.requested_right_mm_s if feedback is not None else None,
        wheel_lease_ms=feedback.wheel_lease_ms if feedback is not None else None,
        wheels_permitted=feedback.wheels_permitted if feedback is not None else None,
    )


@dataclass(frozen=True)
class Inertial:
    """All vectors use the sensor's axes. Corrected Z and accelerometer values
    use FEEDBACK if available, else STATUS. The three-axis uncompensated gyro,
    compass and chip temperature come from AUX. magnetic_age_ms refers to AUX
    generation. gyro_ms and accel_ms are the corrected-Z and accel sample times.
    """
    status: Status
    auxiliary: Auxiliary
    feedback: Feedback | None
    gyro_z_mrad_s: int | None
    raw_gyro_mrad_s: tuple[int, int, int] | None
    accel_mg: tuple[int, int, int] | None
    magnetic_ut: tuple[float, float, float] | None
    temperature_c: float | None
    gyro_ms: int | None
    accel_ms: int | None
    magnetic_age_ms: int | None


def inertial(status: Status, auxiliary: Auxiliary, feedback: Feedback | None = None) -> Inertial:
    """Group bias-corrected rate, raw three-axis rate, acceleration, magnetic field and temperature."""
    _same_session(status, auxiliary, feedback)
    imu = feedback if feedback is not None else status
    return Inertial(
        status=status, auxiliary=auxiliary, feedback=feedback,
        gyro_z_mrad_s=imu.gyro_z_mrad_s, raw_gyro_mrad_s=auxiliary.gyro_mrad_s,
        accel_mg=imu.accel_mg, magnetic_ut=auxiliary.magnetic_ut, temperature_c=auxiliary.temperature_c,
        gyro_ms=feedback.gyro_ms if feedback is not None else None,
        accel_ms=feedback.accel_ms if feedback is not None else None,
        magnetic_age_ms=auxiliary.magnetic_age_ms,
    )


@dataclass(frozen=True)
class Power:
    """Battery voltage and bridge/pusher currents are from STATUS. DIAG reports
    raw ADC codes and independently calibrated rail voltages. ads_raw order is
    left bridge, right bridge, 5 V rail, 6 V rail. DIAG has no board timestamp.
    """
    status: Status
    diagnostics: Diagnostics
    battery_mv: int | None
    left_ma: int | None
    right_ma: int | None
    push_ma: int | None
    battery_raw: int | None
    ads_raw: tuple[int | None, int | None, int | None, int | None]
    rail5_mv: int | None
    rail6_mv: int | None


def power(status: Status, diagnostics: Diagnostics) -> Power:
    """Read independent battery, motor, actuator and supply channels with their physical units."""
    _same_session(status, diagnostics)
    return Power(
        status=status, diagnostics=diagnostics, battery_mv=status.battery_mv, left_ma=status.left_ma,
        right_ma=status.right_ma, push_ma=status.push_ma, battery_raw=diagnostics.battery_raw,
        ads_raw=diagnostics.ads_raw, rail5_mv=diagnostics.rail5_mv, rail6_mv=diagnostics.rail6_mv,
    )


@dataclass(frozen=True)
class PusherReport:
    """Pusher state and alarm (STATUS), controller fault (DIAG), servo feedback
    (DEVICE) and action evidence (optional FEEDBACK). Use FEEDBACK position and its
    sample time when available; the base protocol can report position only.
    The home switch level, homing record and torque readback are distinct facts.
    """
    status: Status
    diagnostics: Diagnostics
    device: DeviceInfo
    feedback: Feedback | None
    state: PushState | int
    fault: PushFault | int
    alarm: int | None
    position_ticks: int | None
    position_ms: int | None
    current_ma: int | None
    home_active: bool | None
    homed: bool
    torque_off_confirmed: bool
    stowed: bool | None
    action: PushAction | int | None
    target_permille: int | None
    started_seq: int | None
    lease_ms: int | None
    at_target: bool | None
    model: int | None
    mode: int | None
    observe_only: bool
    voltage_mv: int | None
    load_permille: int | None
    temperature_c: int | None
    raw_current: int | None
    feedback_age_ms: int | None

    def completed_for(self, first_ack: Ack) -> bool | None:
        """Check this action's identity and physical arrival; None if unsupported."""
        return self.feedback.completed_for(first_ack) if self.feedback is not None else None


def pusher(status: Status, diagnostics: Diagnostics, device: DeviceInfo,
           feedback: Feedback | None = None) -> PusherReport:
    """Group the home input, commanded target, movement feedback, release and fault evidence.

    In the base protocol homed and torque_off_confirmed use DIAG. The extended
    torque flag additionally requires a recent board-side readback. Raw current
    and feedback_age_ms always refer to the same DEVICE reply.
    """
    _same_session(status, diagnostics, device, feedback)
    position = feedback if feedback is not None else status
    mechanism = feedback if feedback is not None else diagnostics
    return PusherReport(
        status=status, diagnostics=diagnostics, device=device, feedback=feedback, state=status.push_state,
        fault=diagnostics.push_fault, alarm=status.push_error, position_ticks=position.push_position_ticks,
        position_ms=feedback.push_feedback_ms if feedback is not None else None,
        current_ma=status.push_ma, home_active=status.home_active, homed=mechanism.homed,
        torque_off_confirmed=mechanism.torque_off_confirmed,
        stowed=feedback.pusher_stowed if feedback is not None else None,
        action=feedback.push_action if feedback is not None else None,
        target_permille=feedback.push_extent_permille if feedback is not None else None,
        started_seq=feedback.push_started_seq if feedback is not None else None,
        lease_ms=feedback.push_lease_ms if feedback is not None else None,
        at_target=feedback.push_complete if feedback is not None else None,
        model=device.model, mode=device.mode, observe_only=device.observe_only, voltage_mv=device.voltage_mv,
        load_permille=device.load_permille, temperature_c=device.temperature_c, raw_current=device.raw_current,
        feedback_age_ms=device.feedback_age_ms,
    )
