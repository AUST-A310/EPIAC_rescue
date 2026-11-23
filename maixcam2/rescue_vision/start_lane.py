"""Clear the surveyed starting bumps at low speed before enabling flat-ground projection."""

from math import atan2, cos, isfinite, sin

from .types import Intent


class StartLane:
    """Encoder distance and heading hold, with a fresh camera-space clearance test on every step.

    corridor_uv encloses the swept approach in the mounted camera over the measured pitch
    range. Coordinates are fractions of the original image; bump tops in the surveyed
    starting lane must be annotated as traversable. The car never turns to search here.
    """

    def __init__(
        self,
        start_pose,
        *,
        length_m,
        corridor_uv,
        speed_m_s,
        max_tilt_deg,
        max_lateral_m,
        max_heading_deg,
        timeout_ms,
        exit_tilt_deg=5.0,
    ):
        import cv2
        import numpy as np
        from math import radians

        self.cv2, self.np = cv2, np
        values = (
            length_m,
            speed_m_s,
            max_tilt_deg,
            max_lateral_m,
            max_heading_deg,
            timeout_ms,
            exit_tilt_deg,
        )
        if any(not isinstance(x, (int, float)) or not isfinite(x) for x in values):
            raise ValueError(
                "start lane requires measured distance, clearance and tilt limits"
            )
        if not (
            0 < length_m <= 1.5
            and 0 < speed_m_s <= 0.2
            and 0 < exit_tilt_deg < max_tilt_deg <= 40
            and 0 < max_lateral_m <= 0.20
            and 0 < max_heading_deg <= 30
            and 0 < timeout_ms < 180000
        ):
            raise ValueError("invalid start lane limits")
        if len(corridor_uv) != 4:
            raise ValueError(
                "corridor_uv is [left, top, right, bottom] in normalized image coordinates"
            )
        l, t, r, b = corridor_uv
        if not (0 <= l < r <= 1 and 0 <= t < b <= 1):
            raise ValueError("invalid start lane image corridor")
        self.origin = start_pose
        self.roi = tuple(corridor_uv)
        self.length, self.speed, self.max_tilt = length_m, speed_m_s, max_tilt_deg
        self.lateral_limit, self.heading_limit = max_lateral_m, radians(max_heading_deg)
        self.timeout, self.exit_tilt = timeout_ms, exit_tilt_deg
        self.active, self.started_ms = True, None

    def cancel(self):
        """A corrected pose invalidates the original surveyed starting corridor."""
        self.active = False

    def _clear(self, scene):
        """Require positive free-area evidence at each pixel of the measured forward corridor."""
        l, t, r, b = self.roi
        x, y = int(l * scene.width), int(t * scene.height)
        right, bottom = (
            min(scene.width, int(r * scene.width) + 1),
            min(scene.height, int(b * scene.height) + 1),
        )
        if right <= x or bottom <= y:
            return False
        shape = (bottom - y, right - x)
        ground, occupied = self.np.zeros(shape, "uint8"), self.np.zeros(shape, "uint8")
        for d in scene.detections:
            if d.label == "free" and (not d.precise or d.confidence < 0.55):
                continue
            mask = ground if d.label == "free" else occupied
            poly = self.np.rint(d.outline).astype("int32") - self.np.array(
                [x, y], dtype="int32"
            )
            self.cv2.fillPoly(mask, [poly], 1)
        return bool(ground.all() and not occupied.any())

    def step(self, scene, pose, now_ms, remaining_ms, tilt_deg):
        """Return one bounded twist/hold, or None on level ground beyond the last bump."""
        if self.started_ms is None:
            self.started_ms = now_ms
        if remaining_ms <= 0 or now_ms - self.started_ms > self.timeout:
            return Intent("hold", reason="start_lane_time_limit")
        x, y, heading = pose
        ox, oy, initial = self.origin
        dx, dy = x - ox, y - oy
        forward = dx * cos(initial) + dy * sin(initial)
        lateral = -dx * sin(initial) + dy * cos(initial)
        error = atan2(sin(initial - heading), cos(initial - heading))
        if (
            not isfinite(tilt_deg)
            or tilt_deg > self.max_tilt
            or abs(lateral) > self.lateral_limit
            or abs(error) > self.heading_limit
            or forward < -0.015
        ):
            return Intent("hold", reason="start_lane_pose_out_of_bounds")
        if forward >= self.length:
            if tilt_deg > self.exit_tilt:
                return Intent("hold", reason="start_lane_exit_not_level")
            self.active = False
            return None
        if not self._clear(scene):
            return Intent("hold", reason="start_lane_corridor_not_clear")
        yaw = max(-0.35, min(0.35, 1.3 * error - 2.0 * lateral))
        return Intent("drive", self.speed, yaw, "cross_surveyed_start_lane")
