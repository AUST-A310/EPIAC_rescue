"""MaixCAM2 foreground control. The vision worker exclusively owns the camera and NPU.

All SDK calls run on the calling thread. A fresh decision owns exactly one frame timestamp.
The C board independently enforces its action deadlines even if Python stops scheduling.
"""

from __future__ import annotations

import math
import time
from collections import deque
from dataclasses import dataclass

from rescue_cboard import Capability, MatchState, Pose
from rescue_cboard.delivery import SingleDelivery

from .process_worker import VisionWorker

__all__ = ["MatchRunner", "RuntimeConfig", "VisionWorker", "run_match"]


@dataclass(frozen=True)
class RuntimeConfig:
    track_m: float
    push_extent_permille: int
    push_stage_timeout_ms: int
    max_scene_age_ms: int = 80
    period_ms: int = 20
    lease_ms: int = 120
    start_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
    drive_only: bool = False  # Raised-wheel alignment, yaw only.
    level_gravity_mg: tuple[float, float, float] = (0.0, 0.0, 1000.0)
    max_plane_tilt_deg: float = 15.0
    rehearsal: bool = False  # Ground navigation with a commissioned wheel-only board.
    expected_profile_sha256: str | None = None

    def __post_init__(self):
        if not math.isfinite(self.track_m) or self.track_m <= 0:
            raise ValueError("track_m requires the measured effective wheel spacing")
        if not all(
            type(v) is int
            for v in (
                self.max_scene_age_ms,
                self.period_ms,
                self.lease_ms,
                self.push_extent_permille,
                self.push_stage_timeout_ms,
            )
        ):
            raise ValueError("timing, lease and pusher extent must be integers")
        if not (
            1 <= self.period_ms < self.lease_ms <= 150
            and 1 <= self.max_scene_age_ms < self.lease_ms - 3
        ):
            raise ValueError(
                "frame age and control period must fit inside the board lease"
            )
        if (
            not 1 <= self.push_extent_permille <= 1000
            or self.push_stage_timeout_ms <= 0
        ):
            raise ValueError("invalid delivery extent or stage timeout")
        if len(self.start_pose) != 3 or not all(
            math.isfinite(n) for n in self.start_pose
        ):
            raise ValueError("start_pose is (world x m, y m, yaw rad)")
        if (
            len(self.level_gravity_mg) != 3
            or not 700 <= math.hypot(*self.level_gravity_mg) <= 1300
            or not 0 < self.max_plane_tilt_deg < 90
        ):
            raise ValueError("use measured level IMU vector and a valid tilt tolerance")
        if type(self.rehearsal) is not bool or (self.drive_only and self.rehearsal):
            raise ValueError(
                "match, wheel-only rehearsal and raised alignment are mutually exclusive"
            )
        digest = self.expected_profile_sha256
        if digest is not None and (
            not isinstance(digest, str)
            or len(digest) != 64
            or any(c not in "0123456789abcdef" for c in digest)
        ):
            raise ValueError(
                "expected_profile_sha256 must be the lowercase manifest digest"
            )
        if type(self.drive_only) is not bool:
            raise ValueError("drive_only must be boolean")


class _PoseHistory:
    """Associate visual observations with wheel pose at exposure on the host monotonic clock."""

    def __init__(self):
        self.samples = deque(maxlen=32)

    def add(self, board, feedback):
        odom = board.odometry
        if (
            feedback.encoder_ms is None
            or odom is None
            or odom.event in ("invalid", "gap", "counter_jump")
        ):
            self.samples.clear()
            return False
        if odom.event != "stale" or not self.samples:
            lo, hi = board.clock.host_interval(
                feedback.encoder_ms, now_ms=board.now_ms()
            )
            stamp = (lo + hi) / 2
            pose = (odom.pose.x_m, odom.pose.y_m, odom.pose.yaw_rad)
            if not self.samples or stamp > self.samples[-1][0]:
                self.samples.append((stamp, pose))
        return True

    def at(self, stamp, max_slip_ms):
        if not self.samples:
            return None
        first_ms, first = self.samples[0]
        if stamp <= first_ms:
            return first if first_ms - stamp <= max_slip_ms else None
        for i in range(1, len(self.samples)):
            end, right = self.samples[i]
            if stamp <= end:
                start, left = self.samples[i - 1]
                if end - start > 2 * max_slip_ms:
                    return None
                t = (stamp - start) / (end - start)
                yaw_delta = math.remainder(right[2] - left[2], 2 * math.pi)
                return (
                    left[0] + t * (right[0] - left[0]),
                    left[1] + t * (right[1] - left[1]),
                    math.remainder(left[2] + t * yaw_delta, 2 * math.pi),
                )
        last_stamp, last = self.samples[-1]
        return last if stamp - last_stamp <= max_slip_ms else None


class MatchRunner:
    """One physical C-board session. start() performs the connection, tick() does one control pass."""

    def __init__(
        self,
        board,
        mission,
        config,
        *,
        log=None,
        relocation=None,
        rear_clear=None,
        localizer=None,
        start_lane=None,
    ):
        self.board, self.mission, self.config = board, mission, config
        self._log = log
        self._relocation, self._rear_clear = relocation, rear_clear
        self._localizer, self._start_lane = localizer, start_lane
        if config.drive_only and (start_lane is not None or localizer is not None):
            raise ValueError("field localization and the start lane require match mode")
        self._stationary_since = self._last_landmark = None
        if localizer is not None:
            localizer.reset()
        self._history = _PoseHistory()
        self._session = 0
        self._last_ready_id = self._last_ready_capture = -1
        self._vision_until_host = -1
        self._prestart_reason = None
        self._pusher_stowed = False
        self._last_id = self._last_capture = -1
        self._last_feedback = self._last_telemetry_log = -10_000
        self._cutoff = 0
        self._state = self._delivery = self._setup_ack = self._relocate_to = None
        self._setup_released = False
        self._pose_lost = self._moved = False
        self._moving = self._active = False
        self._ended = False
        self._last_reason = None

    def _event(self, event, **fields):
        if self._log is not None:
            self._log(
                {
                    "event": event,
                    "now_ms": self.board.now_ms(),
                    "session": self._session,
                    **fields,
                }
            )

    def start(self):
        b, c = self.board, self.config
        if self._session or self._ended:
            raise RuntimeError("a match runner owns exactly one session")
        welcome = b.connect()
        required = (
            Capability.EXTENDED_CONTROL
            | Capability.MOTION_ENABLED
            | Capability.ENCODERS
        )
        required |= Capability.IDENTITY
        if not c.drive_only and not c.rehearsal:
            required |= Capability.PUSHER | Capability.HOME_SWITCH
        if (
            not b.supports(required)
            or b.profile is None
            or not b.profile.config_valid
            or (not c.drive_only and not c.rehearsal and not b.profile.push_calibrated)
        ):
            raise ValueError(
                "motion mode requires the matching commissioned C-board profile"
            )
        identity = b.read_identity()
        purpose = (
            "raised" if c.drive_only else ("rehearsal" if c.rehearsal else "match")
        )
        if identity.mode != purpose or (
            purpose != "match" and b.supports(Capability.PUSHER)
        ):
            raise ValueError(
                f"installed C-board profile is {identity.mode!r}; this run requires {purpose!r}"
            )
        if not c.drive_only and (
            not c.expected_profile_sha256
            or identity.profile_sha256 != c.expected_profile_sha256
        ):
            raise ValueError(
                "C-board profile SHA-256 differs from the measured field manifest"
            )
        if c.lease_ms > welcome.max_lease_ms:
            raise ValueError("configured action lease exceeds the board limit")
        self._session = b.session
        self._active = True  # KEY may change state between two UART polls.
        b.use_board_geometry(c.track_m, pose=Pose(*c.start_pose))
        self._cutoff = b.now_ms()
        self._event(
            "connected",
            mode="align" if c.drive_only else ("rehearse" if c.rehearsal else "match"),
            drive_only=c.drive_only,
            profile_sha256=identity.profile_sha256,
            source_revision=identity.source_revision,
            max_wheel_mm_s=b.profile.max_wheel_mm_s,
        )

    def shutdown(self):
        """One terminal STOP on interruption/error during SETUP or RUNNING, including indeterminate ACK."""
        if not self._ended and self._active:
            self._ended = True
            self.board.emergency_stop()
            self._event("stop", reason="runtime_exit")

    def _hold(self, reason, *, push_revoked=True):
        if self._delivery is not None and push_revoked:
            # Tracking/geometry authority was revoked. A blind retract could move the object too.
            self.shutdown()
            self._event("delivery_aborted", reason=reason)
            return "delivery_aborted"
        self.board.hold(lease_ms=self.config.lease_ms)
        self._moving = False
        if self.board.now_ms() - self._last_feedback >= 50:
            # Preserve odometry through camera outages and wheel coast-down.
            self._feedback()
        if self._last_reason != reason:
            self._event("hold", reason=reason)
        self._last_reason = reason
        return None

    def _feedback(self):
        b = self.board
        f = b.read_feedback()
        if f.session != self._session:
            raise RuntimeError("feedback belongs to a different board session")
        self._last_feedback = b.now_ms()
        continuity = self._history.add(b, f)
        if (
            self._log is not None
            and self._last_feedback - self._last_telemetry_log >= 200
        ):
            self._last_telemetry_log = self._last_feedback
            self._event(
                "feedback",
                board_ms=f.board_ms,
                received_at_ms=f.received_at_ms,
                encoder_ms=f.encoder_ms,
                left_counts=f.left_counts,
                right_counts=f.right_counts,
                flags=int(f.flags),
                last_action_seq=f.last_action_seq,
                last_action_kind=(
                    int(f.last_action_kind) if f.last_action_kind is not None else None
                ),
                wheels_mm_s=[f.left_mm_s, f.right_mm_s],
                requested_mm_s=[f.requested_left_mm_s, f.requested_right_mm_s],
                gyro_z_mrad_s=f.gyro_z_mrad_s,
                accel_mg=f.accel_mg,
                push_position_ticks=f.push_position_ticks,
                wheel_lease_ms=f.wheel_lease_ms,
                push_lease_ms=f.push_lease_ms,
                sync_rtt_ms=b.clock.round_trip_ms,
            )
        if self._state == MatchState.RUNNING and not self.config.drive_only:
            if not continuity and self._moved:
                self._lose_pose("encoder_discontinuity")
            elif not self._in_lane() and f.accel_mg is not None and not self._level(f):
                self._lose_pose("ground_plane_changed")
        return f

    def _in_lane(self):
        return self._start_lane is not None and self._start_lane.active

    def _tilt_deg(self, f):
        g = f.accel_mg
        if g is None:
            return None
        magnitude = math.hypot(*g)
        if not 700 <= magnitude <= 1300:
            return None
        ref = self.config.level_gravity_mg
        cosine = sum(a * b for a, b in zip(g, ref)) / (magnitude * math.hypot(*ref))
        return math.degrees(math.acos(min(1.0, max(-1.0, cosine))))

    def _level(self, f):
        tilt = self._tilt_deg(f)
        return tilt is not None and tilt <= self.config.max_plane_tilt_deg

    def _setup(self):
        # The board enters SETUP only via an intentional long physical KEY press with wheel power inhibited.
        if self.config.drive_only or self.config.rehearsal or self._setup_released:
            return
        b = self.board
        f = self._feedback()
        if self._setup_ack is not None and f.completed_for(self._setup_ack):
            b.release_pusher(lease_ms=self.config.lease_ms)
            self._setup_ack = None
            self._setup_released = True
            self._event("setup_release")
        else:
            ack = b.home_pusher(
                observed_at_ms=b.now_ms(), lease_ms=self.config.lease_ms
            )
            if self._setup_ack is None:
                self._setup_ack = ack
                self._event("setup_home")

    def _fresh(self, scene):
        now = self.board.now_ms()
        # The transport needs its observed path RTT plus its 3 ms clock guard.
        spare = self.config.lease_ms - self.board.clock.round_trip_ms - 4
        return (
            scene is not None
            and self._cutoff <= scene.captured_ms <= now
            and now - scene.captured_ms <= min(self.config.max_scene_age_ms, spare)
        )

    def _lose_pose(self, reason):
        if not self._pose_lost:
            self._pose_lost = True
            self._stationary_since = None
            if self._localizer is not None:
                self._localizer.reset()
            self._event("pose_lost", reason=reason)

    def request_relocalization(self):
        """On the UART-owner thread, invalidate pose after a confirmed referee relocation.

        A level, stationary robot can be carried without a detectable wheel or tilt signal.
        This entry requests an independent landmark fix; it never accepts wheel commands.
        """
        self._lose_pose("authorized_reposition")

    def _apply_pose(self, pose, source):
        if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
            raise ValueError(
                "independent world pose must have three finite coordinates"
            )
        self.board.reset_pose(Pose(*pose))
        self._history.samples.clear()
        self._pose_lost = self._moved = False
        self._cutoff = self.board.now_ms()
        self._relocate_to = self._stationary_since = None
        if self._localizer is not None:
            self._localizer.reset()
        if self._in_lane():
            self._start_lane.cancel()
        self.mission.relocated()
        self._event("relocated", pose=list(pose), source=source)

    def _new_pose(self, status):
        if self._relocate_to is None and self._relocation is not None:
            self._relocate_to = self._relocation(status)
        if self._relocate_to is None:
            return False
        if self._delivery is not None:
            self.shutdown()
            raise RuntimeError("reposition interrupted an active pusher")
        self._hold("referee_reposition")
        f = self._feedback()
        if self._stationary(f) and (self.config.drive_only or self._level(f)):
            self._apply_pose(self._relocate_to, "external")
        return True

    @staticmethod
    def _stationary(f):
        return (
            f.left_mm_s is not None
            and f.right_mm_s is not None
            and max(abs(f.left_mm_s), abs(f.right_mm_s)) <= 15
            and not f.requested_left_mm_s
            and not f.requested_right_mm_s
            and not f.push_lease_active
        )

    def _landmark_fix(self, scene, f, *, periodic):
        """Collect only independent, post-stop exposures. Never inspect landmarks in a stroke."""
        if self._localizer is None:
            return None
        if (
            not self._stationary(f)
            or not self._level(f)
            or f.gyro_z_mrad_s is None
            or abs(f.gyro_z_mrad_s) > 60
            or self._delivery is not None
        ):
            if self._stationary_since is not None:
                self._localizer.reset()
            self._stationary_since = self._last_landmark = None
            return None
        if self._stationary_since is None:
            self._stationary_since = self.board.now_ms()
            self._last_landmark = None
        if scene.captured_ms <= self._stationary_since or not self._fresh(scene):
            return None
        # Keep ordinary field checks below control frequency while allowing tighter calibrated
        # inter-frame windows. An explicitly lost pose consumes every new stationary exposure.
        interval = min(75, max(1, getattr(self._localizer, "max_gap_ms", 140) // 2))
        if (
            periodic
            and self._last_landmark is not None
            and scene.captured_ms - self._last_landmark < interval
        ):
            return None
        self._last_landmark = scene.captured_ms
        fix = self._localizer.observe(scene)
        return (
            fix
            if fix is not None
            and fix.captured_ms == scene.captured_ms
            and self._fresh(scene)
            else None
        )

    def _recover_pose(self, scene, f):
        result = self._hold("waiting_for_independent_pose")
        if result is not None:
            return result
        fix = self._landmark_fix(scene, f, periodic=False)
        if fix is not None:
            self._apply_pose(fix.pose, "landmarks")
        return None

    def _check_landmarks(self, scene, f, pose):
        fix = self._landmark_fix(scene, f, periodic=True)
        if fix is None:
            return False
        distance = math.dist(fix.pose[:2], pose[:2])
        yaw = abs(math.remainder(fix.pose[2] - pose[2], 2 * math.pi))
        # Gross disagreement only. Repeated measurements close to the corrected pose do
        # not restart the mission. At least two named shapes with multiple confirmations
        # have already passed the independent localizer's surveyed-boundary tests.
        if distance <= 0.12 and yaw <= math.radians(15):
            return False
        self._hold("landmarks_disagree_with_odometry")
        self._event(
            "landmark_disagreement", distance_m=distance, yaw_deg=math.degrees(yaw)
        )
        self._apply_pose(fix.pose, "landmark_disagreement")
        return True

    def tick(self, scene):
        """One pass. Return a terminal reason or None. On failure issue STOP before unwinding."""
        try:
            return self._tick(scene)
        except BaseException:
            self.shutdown()
            raise

    def _tick(self, scene):
        if self._ended or not self._session:
            raise RuntimeError("runner has ended or has not started")
        b, c = self.board, self.config
        if b.session != self._session:
            raise RuntimeError("session changed during match")
        b.poll()
        if b.now_ms() - b.clock.host_received_ms >= 450:
            b.sync_clock()
        state = b.latest_status()
        if state is None:
            state = b.read_status()
        if state.session != self._session:
            raise RuntimeError("status belongs to a different board session")
        mode = state.match_state
        if mode == MatchState.STOPPED:
            self._ended = True
            self._event(
                "board_stopped", reason=int(state.stop_reason), faults=int(state.faults)
            )
            return "board_stopped"
        if state.faults:
            raise RuntimeError(f"C board faults: {int(state.faults):#x}")
        if self._state != mode:
            self._event("match_state", state=int(mode))
            self._setup_ack = None
            self._setup_released = False
            if mode == MatchState.RUNNING:
                self._cutoff = b.now_ms()
                b.hold(lease_ms=c.lease_ms)
            self._state = mode
        if mode == MatchState.SETUP:
            self._setup()
            return None
        if mode != MatchState.RUNNING:
            if mode not in (MatchState.LOCKED, MatchState.READY):
                raise RuntimeError("unknown board match state")
            if b.now_ms() - self._last_feedback >= 50:
                self._pusher_stowed = self._feedback().pusher_stowed
            visual_lease = min(c.lease_ms, c.max_scene_age_ms)
            if (
                mode == MatchState.READY
                and not c.drive_only
                and self._fresh(scene)
                and b.now_ms() - scene.captured_ms + b.clock.round_trip_ms + 4
                < visual_lease
                and scene.detections
                and scene.frame_id > self._last_ready_id
                and scene.captured_ms > self._last_ready_capture
            ):
                self._last_ready_id, self._last_ready_capture = (
                    scene.frame_id,
                    scene.captured_ms,
                )
                b.vision_ready(observed_at_ms=scene.captured_ms, lease_ms=visual_lease)
                self._vision_until_host = (
                    scene.captured_ms + visual_lease - b.clock.round_trip_ms - 4
                )
            if mode == MatchState.LOCKED:
                reason = "locked"
            elif not (c.drive_only or c.rehearsal or self._pusher_stowed):
                reason = "setup_required"
            elif not c.drive_only and b.now_ms() >= self._vision_until_host:
                reason = "waiting_for_fresh_vision"
            else:
                reason = "ready_for_key"
            if reason != self._prestart_reason:
                self._event("prestart", reason=reason)
                self._prestart_reason = reason
            return None
        if self._new_pose(state):
            return None
        if not self._fresh(scene):
            return self._hold("vision_missing_or_stale")
        if scene.frame_id < self._last_id or scene.captured_ms < self._last_capture:
            return self._hold("vision_out_of_order")
        if self._last_id == scene.frame_id or scene.captured_ms == self._last_capture:
            # No motion lease is renewed from a previously consumed frame. Its original deadline
            # covers normal gaps between camera frames; when stale the preceding branch intervenes.
            if not self._moving:
                return self._hold("waiting_for_frame", push_revoked=False)
            return None
        self._last_id, self._last_capture = scene.frame_id, scene.captured_ms
        f = self._feedback()
        if self._pose_lost:
            return self._recover_pose(scene, f)
        pose = self._history.at(scene.captured_ms, min(c.max_scene_age_ms, 50))
        if c.drive_only:
            # Bed-mounted cameras may be tilted or upside down. Pixel centering does not
            # project onto the field. The on-board encoder/bridge interlocks still apply.
            if f.encoder_ms is None:
                return self._hold("bench_encoder_unavailable")
            if pose is None:
                odom = b.odometry.pose
                pose = (odom.x_m, odom.y_m, odom.yaw_rad)
        if pose is None:
            return self._hold("no_pose_at_capture")
        remaining = max(0, b.profile.match_duration_ms - state.elapsed_ms)
        decision_ms = b.now_ms()
        intent = None
        source = "decision"
        extra = {}
        stationary = (
            self._stationary(f)
            and f.gyro_z_mrad_s is not None
            and abs(f.gyro_z_mrad_s) <= 60
        )
        if c.rehearsal:
            self.mission.set_wheel_feedback(stationary)
            extra["stationary"] = stationary
        prior_visits = len(self.mission.visits) if c.rehearsal else 0
        if self._in_lane():
            tilt = self._tilt_deg(f)
            if tilt is None:
                return self._hold("start_lane_imu_unavailable")
            intent = self._start_lane.step(scene, pose, decision_ms, remaining, tilt)
            if intent is not None:
                if intent.kind not in ("drive", "hold") or intent.linear_m_s < 0:
                    raise ValueError("start lane may only hold or drive forward")
                source = "start_lane_decision"
                extra["tilt_deg"] = tilt
            elif self._in_lane():
                raise RuntimeError(
                    "start lane must retire before handing over to field navigation"
                )
            else:
                self._event("start_lane_finished", frame_id=scene.frame_id)
        if intent is None:
            if not c.drive_only and not self._level(f):
                return self._hold("unreliable_ground_pose")
            if (
                self._localizer is not None
                and not self._in_lane()
                and self.mission.phase not in ("actuate", "verify")
                and self._check_landmarks(scene, f, pose)
            ):
                return None
            decision_ms = b.now_ms()
            if not self._fresh(scene):
                return self._hold("landmark_check_expired")
            intent = self.mission.step(scene, pose, decision_ms, remaining)
            if c.rehearsal:
                extra["minimum_clearance_m"] = self.mission.minimum_clearance_m
        if self._log is not None:
            self._event(
                source,
                now_ms=decision_ms,
                scene=scene.as_dict(),
                pose=list(pose),
                phase=self.mission.phase,
                score=self.mission.score,
                remaining_ms=remaining,
                intent={
                    "kind": intent.kind,
                    "linear_m_s": intent.linear_m_s,
                    "yaw_rad_s": intent.yaw_rad_s,
                    "reason": intent.reason,
                },
                **extra,
            )
        if c.rehearsal:
            for visit in self.mission.visits[prior_visits:]:
                self._event("rehearsal_visit", visit=visit, frame_id=scene.frame_id)
        if not self._fresh(scene):
            return self._hold("decision_expired")
        if not scene.detections:
            return self._hold("empty_segmentation")
        if intent.kind == "hold":
            return self._hold(intent.reason)
        if intent.kind == "deliver":
            if c.rehearsal or c.drive_only:
                return self._hold("wheel_only_mode_has_no_delivery")
            if self._delivery is None:
                self._delivery = SingleDelivery(
                    c.push_extent_permille, c.push_stage_timeout_ms
                )
            b.hold(lease_ms=c.lease_ms)
            self._moving = False
            # Use the sampled feedback for the previous command. In brake phase a previously
            # nonzero target needs an additional feedback after ACK of wheel zero.
            if f.requested_left_mm_s or f.requested_right_mm_s:
                f = self._feedback()
            previous = self._delivery.phase
            complete = self._delivery.tick(
                b,
                observed_at_ms=scene.captured_ms,
                feedback=f,
                lease_ms=c.lease_ms,
                authorized=lambda: self._fresh(scene),
            )
            if previous != self._delivery.phase:
                self._event(
                    "pusher_phase",
                    phase=self._delivery.phase,
                    frame_id=scene.frame_id,
                    board_ms=f.board_ms,
                    push_position_ticks=f.push_position_ticks,
                    stowed=f.pusher_stowed,
                )
            if complete:
                self._delivery = None
                self.mission.delivery_finished()
                self._event("delivery_finished", frame_id=scene.frame_id)
            return None
        if intent.kind != "drive":
            raise ValueError(f"unknown mission intent: {intent.kind}")
        if self._delivery is not None:
            return self._hold("drive_requested_during_delivery")
        v, w = intent.linear_m_s, intent.yaw_rad_s
        if not math.isfinite(v) or not math.isfinite(w):
            raise ValueError("nonfinite mission twist")
        if c.drive_only and v != 0:
            return self._hold("raised_wheel_yaw_only")
        if v < 0 and (self._rear_clear is None or not self._rear_clear(scene, pose)):
            return self._hold("rear_clearance_unverified")
        if not f.wheels_permitted:
            return self._hold("wheel_interlock")
        # Maintain curvature when the negotiated wheel profile is slower than the navigation target.
        peak = max(abs(v - w * c.track_m / 2), abs(v + w * c.track_m / 2))
        maximum = math.nextafter(b.profile.max_wheel_mm_s / 1000.0, 0.0)
        scale = min(1.0, maximum / peak) if peak else 1.0
        if not self._fresh(scene):
            return self._hold("command_expired")
        called_ms = b.now_ms()
        ack = b.set_twist(
            v * scale, w * scale, observed_at_ms=scene.captured_ms, lease_ms=c.lease_ms
        )
        if self._log is not None:
            self._event(
                "wheel_command",
                seq=ack.seq,
                frame_id=scene.frame_id,
                captured_ms=scene.captured_ms,
                called_ms=called_ms,
                received_at_ms=ack.received_at_ms,
                linear_m_s=v * scale,
                yaw_rad_s=w * scale,
            )
        self._moving = bool(v or w)
        self._moved |= self._moving
        self._last_reason = None
        return None


def run_match(
    board,
    mission,
    worker,
    config,
    *,
    should_exit=lambda: False,
    log=None,
    relocation=None,
    rear_clear=None,
    localizer=None,
    start_lane=None,
    sleep_ms=None,
):
    """Run on the sole UART-owning thread. Worker must already be started, or be a replay source.

    should_exit is polled each control tick; RUNNING/SETUP are stopped on exit. Every new
    process/session requires a new physical launch. Log callbacks should be nonblocking.
    relocation(status) may return one independently confirmed world pose after a referee move.
    localizer optionally supplies independent landmark fixes after an invalidated ground pose.
    start_lane optionally owns the surveyed crossing from the start until it clears the speed bumps.
    rear_clear(scene, pose) requires a current observation spanning the vehicle's rear swept area.
    """
    sleep = sleep_ms if sleep_ms is not None else lambda ms: time.sleep(ms / 1000)
    runner = MatchRunner(
        board,
        mission,
        config,
        log=log,
        relocation=relocation,
        rear_clear=rear_clear,
        localizer=localizer,
        start_lane=start_lane,
    )
    try:
        runner.start()
        while not should_exit():
            start = board.now_ms()
            result = runner.tick(worker.latest())
            if result is not None:
                return result
            delay = config.period_ms - (board.now_ms() - start)
            if delay > 0:
                sleep(delay)
        return "operator_exit"
    finally:
        runner.shutdown()
