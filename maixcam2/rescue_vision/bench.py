"""Raised-wheel visual centering. Never emits translation, search sweeps, or actuator requests."""

from .types import Intent


class BenchAlign:
    def __init__(
        self, label="green", *, center=0.5, deadband=0.04, max_yaw=0.45, mirrored=False
    ):
        if not (0 < center < 1 and 0 < deadband < 0.5 and 0 < max_yaw <= 1):
            raise ValueError("invalid bench visual-servo tuning")
        self.label, self.center, self.deadband = label, center, deadband
        self.max_yaw, self.sign = max_yaw, 1 if mirrored else -1
        self.phase, self.score, self.deliveries = "align", 0, ()
        self.relocated()

    def relocated(self):
        self.previous = None
        self.count = 0

    def step(self, scene, pose, now_ms, remaining_ms):
        hits = [d for d in scene.detections if d.label == self.label and d.outline]
        if len(hits) != 1:
            self.relocated()
            return Intent("hold", reason="target_missing_or_multiple")
        # Use the middle of the observed horizontal extent; number/density of contour vertices varies.
        xs = [p[0] for p in hits[0].outline]
        u = (min(xs) + max(xs)) / (2 * scene.width)
        if (
            self.previous is None
            or abs(u - self.previous[1]) > 0.17
            or scene.captured_ms - self.previous[2] > 160
        ):
            self.count = 0
        if self.previous is not None and scene.frame_id <= self.previous[0]:
            return Intent("hold", reason="repeated_frame")
        self.previous = (scene.frame_id, u, scene.captured_ms)
        self.count += 1
        error = u - self.center
        if self.count < 3 or abs(error) <= self.deadband:
            return Intent("hold", reason="confirming_or_centered")
        yaw = self.sign * min(self.max_yaw, max(-self.max_yaw, 1.8 * error))
        return Intent("drive", 0.0, yaw, "center_single_target")
