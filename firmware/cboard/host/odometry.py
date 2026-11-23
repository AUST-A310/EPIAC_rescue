"""Differential-drive geometry for the rescue car. Body frame x forward, y left, yaw CCW."""

from dataclasses import dataclass
import math

from typing import Optional

if __package__:
    from .rescue_link import U32_MASK, unpack_status
else:
    from rescue_link import U32_MASK, unpack_status


@dataclass(frozen=True)
class Geometry:
    """Loaded wheel circumferences and effective track, in metres; counts per wheel turn."""

    track_m: float
    left_circumference_m: float
    right_circumference_m: float
    left_counts_per_turn: int = 56000
    right_counts_per_turn: int = 56000

    def __post_init__(self):
        dimensions = (self.track_m, self.left_circumference_m, self.right_circumference_m)
        if not all(math.isfinite(v) and v > 0 for v in dimensions):
            raise ValueError("track and wheel circumferences must be finite and positive")
        if any(type(n) is not int or n <= 0 for n in
               (self.left_counts_per_turn, self.right_counts_per_turn)):
            raise ValueError("counts per turn must be positive integers")

    def wheel_targets(self, linear_m_s, yaw_rad_s, limit_mm_s=300):
        """Convert body twist to signed integer (left, right) mm/s for Client.wheels.

        Returns an error if either wheel exceeds the supplied commissioned limit. No silent
        clipping, so a requested trajectory cannot change curvature without the caller's knowledge.
        """
        if not (math.isfinite(linear_m_s) and math.isfinite(yaw_rad_s) and 0 < limit_mm_s <= 300):
            raise ValueError("nonfinite twist or invalid wheel limit")
        turn = self.track_m * yaw_rad_s * 0.5
        left, right = 1000 * (linear_m_s - turn), 1000 * (linear_m_s + turn)
        if max(abs(left), abs(right)) > limit_mm_s:
            raise ValueError("wheel target exceeds the configured limit")
        return round(left), round(right)


@dataclass(frozen=True)
class Pose:
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0


@dataclass(frozen=True)
class OdomSample:
    """A sample at C-board time. Velocities are None when increments cannot be integrated."""

    event: str
    now_ms: int
    pose: Pose
    linear_m_s: Optional[float] = None
    yaw_rate_rad_s: Optional[float] = None


def signed_delta32(current, previous):
    """Shortest signed difference of int32 or uint32 counts (unambiguous below 2^31)."""
    return ((current - previous + 0x80000000) & U32_MASK) - 0x80000000


class Odometry:
    """Integrate encoder-only SE(2) motion over adjacent measurements in one known session.

    max_gap_ms bounds interpolation through missing updates. max_wheel_m_s is a physical
    plausibility limit, including manual movement, rather than the wire command speed limit.
    A gap or jump preserves pose and starts a new baseline; an external observation can reset it.
    """

    def __init__(self, geometry, max_gap_ms=250, max_wheel_m_s=1.5):
        if type(max_gap_ms) is not int or not 0 < max_gap_ms < 0x80000000:
            raise ValueError("invalid maximum sample gap")
        if not math.isfinite(max_wheel_m_s) or max_wheel_m_s <= 0:
            raise ValueError("invalid speed plausibility limit")
        self.geometry = geometry
        self.max_gap_ms = max_gap_ms
        self.max_wheel_m_s = max_wheel_m_s
        self.session = 0
        self.pose = Pose()
        self._stamp = None
        self._counts = None

    def begin_session(self, session, pose=Pose()):
        """Call after a validated WELCOME, or after independent localization at a new pose."""
        if not 1 <= session <= U32_MASK:
            raise ValueError("a nonzero verified session is required")
        if not all(math.isfinite(v) for v in (pose.x_m, pose.y_m, pose.yaw_rad)):
            raise ValueError("reference pose must be finite")
        self.session = session
        self.pose = pose
        self._stamp = self._counts = None

    def observe(self, frame):
        """Consume one matching STATUS; stale/foreign frames cannot change the reference pose."""
        s = unpack_status(frame)
        counts = (s["left_counts"], s["right_counts"]) if s["valid"] & 1 else None
        return self.observe_counts(frame.session, s["now_ms"], counts)

    def observe_counts(self, session, stamp, counts):
        """Integrate a signed count pair at a board measurement time; None reports a missing pair."""
        if not self.session or session != self.session:
            raise ValueError("session mismatch; verify WELCOME before changing odometry reference")
        dt = None if self._stamp is None else (stamp - self._stamp) & U32_MASK
        if dt is not None and (dt == 0 or dt >= 0x80000000):
            return OdomSample("stale", stamp, self.pose)
        self._stamp = stamp
        if counts is None:
            self._counts = None
            return OdomSample("invalid", stamp, self.pose)
        current = counts
        previous, self._counts = self._counts, current
        if previous is None:
            return OdomSample("baseline", stamp, self.pose)
        if dt > self.max_gap_ms:
            return OdomSample("gap", stamp, self.pose)

        g = self.geometry
        dl = signed_delta32(current[0], previous[0]) * g.left_circumference_m / g.left_counts_per_turn
        dr = signed_delta32(current[1], previous[1]) * g.right_circumference_m / g.right_counts_per_turn
        seconds = dt * 0.001
        # One count of tolerance for endpoint quantization on each wheel.
        if (abs(dl) > self.max_wheel_m_s * seconds + g.left_circumference_m / g.left_counts_per_turn or
                abs(dr) > self.max_wheel_m_s * seconds + g.right_circumference_m / g.right_counts_per_turn):
            return OdomSample("counter_jump", stamp, self.pose)

        ds = 0.5 * (dr + dl)
        dyaw = (dr - dl) / g.track_m
        half = dyaw / 2
        arc = ds * (math.sin(half) / half if half else 1.0)
        bearing = self.pose.yaw_rad + half
        self.pose = Pose(self.pose.x_m + arc * math.cos(bearing),
                         self.pose.y_m + arc * math.sin(bearing),
                         math.remainder(self.pose.yaw_rad + dyaw, 2 * math.pi))
        return OdomSample("motion", stamp, self.pose, ds / seconds, dyaw / seconds)
