"""Relocalize a stationary, level robot from named and surveyed field recesses."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .types import Scene


def _edges(polygon):
    return zip(polygon, polygon[1:] + polygon[:1])


def _area_center(poly):
    # Shoelace about a local origin avoids cancellation for world coordinates.
    ox, oy = poly[0]
    twice_area = mx = my = 0.0
    for a, b in _edges(poly):
        ax, ay, bx, by = a[0] - ox, a[1] - oy, b[0] - ox, b[1] - oy
        cross = ax * by - ay * bx
        twice_area += cross
        mx += (ax + bx) * cross
        my += (ay + by) * cross
    if abs(twice_area) < 1e-6:
        raise ValueError("degenerate landmark polygon")
    return abs(twice_area) / 2, (ox + mx / (3 * twice_area), oy + my / (3 * twice_area))


def _distance_to_edge(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(
        0.0,
        min(
            1.0,
            ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / max(dx * dx + dy * dy, 1e-15),
        ),
    )
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _edge_points(poly):
    for a, b in _edges(poly):
        yield a
        yield ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)


def _boundary_error(measured, expected):
    """Both boundaries (including edge midpoints) must agree after applying the same rigid pose."""
    return max(
        max(
            min(_distance_to_edge(p, a, b) for a, b in _edges(right))
            for p in _edge_points(left)
        )
        for left, right in ((measured, expected), (expected, measured))
    )


@dataclass(frozen=True)
class Fix:
    pose: tuple[float, float, float]
    residual_m: float
    labels: tuple[str, ...]
    captured_ms: int


class LandmarkLocalizer:
    def __init__(
        self,
        anchors,
        project,
        *,
        max_residual_m,
        min_separation_m,
        min_confidence,
        confirmations,
        max_gap_ms,
    ):
        self.anchors = anchors
        self._shapes = {name: _area_center(poly) for name, poly in anchors.items()}
        self.project = project
        self.max_residual_m = max_residual_m
        self.min_separation_m = min_separation_m
        self.min_confidence = min_confidence
        self.confirmations = confirmations
        self.max_gap_ms = max_gap_ms
        self.reset()

    @classmethod
    def from_dict(cls, cfg, ground):
        """anchors maps each distinct half-zone label to its surveyed *inner* polygon in world metres."""
        allowed = {
            "anchors",
            "max_residual_m",
            "min_separation_m",
            "min_confidence",
            "confirmations",
            "max_gap_ms",
        }
        if set(cfg) - allowed:
            raise ValueError("unknown localization configuration key")
        anchors = {}
        valid = {f"{c}_{p}" for c in ("red", "blue") for p in ("supply", "medical")}
        for label, points in cfg["anchors"].items():
            if label not in valid or not 3 <= len(points) <= 32:
                raise ValueError(
                    "each anchor needs a named zone and 3..32 ordered survey vertices"
                )
            if any(
                len(p) != 2
                or any(type(v) not in (float, int) or not math.isfinite(v) for v in p)
                for p in points
            ):
                raise ValueError("invalid landmark survey coordinate")
            poly = tuple(tuple(map(float, p)) for p in points)
            if len(set(poly)) != len(poly):
                raise ValueError("landmark polygon repeats a survey vertex")
            _area_center(poly)
            anchors[label] = poly
        if len(anchors) < 2:
            raise ValueError(
                "at least two uniquely named surveyed anchors are required"
            )
        residual = cfg.get("max_residual_m", 0.015)
        separation = cfg.get("min_separation_m", 0.20)
        confidence = cfg.get("min_confidence", 0.85)
        count = cfg.get("confirmations", 3)
        gap = cfg.get("max_gap_ms", 140)
        if not all(
            type(v) in (int, float) and math.isfinite(v)
            for v in (residual, separation, confidence)
        ):
            raise ValueError("invalid localization tolerances")
        if not (
            0 < residual <= 0.05
            and separation >= max(0.12, residual * 8)
            and 0 < confidence <= 1
            and type(count) is int
            and 2 <= count <= 20
            and type(gap) is int
            and 1 <= gap <= 300
        ):
            raise ValueError(
                "localization requires bounded geometric and temporal evidence"
            )
        return cls(
            anchors,
            ground,
            max_residual_m=residual,
            min_separation_m=separation,
            min_confidence=confidence,
            confirmations=count,
            max_gap_ms=gap,
        )

    def reset(self):
        self._count = 0
        self._last_frame = -1
        self._last_stamp = -1
        self._first = None

    def _fit(self, scene):
        observed = {}
        matches = {}
        for d in scene.detections:
            if d.label in self.anchors and d.confidence >= self.min_confidence:
                matches.setdefault(d.label, []).append(d)
        for label, instances in matches.items():
            if len(instances) != 1:
                return None
            d = instances[0]
            if not d.precise:
                continue
            try:
                measured = tuple(self.project(p) for p in d.outline)
                area, center = _area_center(measured)
            except (ValueError, IndexError):
                continue
            expected_area, expected_center = self._shapes[label]
            if abs(area / expected_area - 1) > 0.13:
                return None
            observed[label] = (measured, center, expected_center)
        if len(observed) < 2:
            return None
        values = list(observed.values())
        if (
            max(math.dist(a[2], b[2]) for a in values for b in values)
            < self.min_separation_m
        ):
            return None
        # Multi-point least-squares orientation, constrained to proper rotations and unit scale.
        n = len(values)

        def means(k):
            return tuple(sum(value[k][d] for value in values) / n for d in (0, 1))

        body, world = means(1), means(2)
        dot = cross = 0.0
        for _, m, e in values:
            ax, ay = m[0] - body[0], m[1] - body[1]
            bx, by = e[0] - world[0], e[1] - world[1]
            dot += ax * bx + ay * by
            cross += ax * by - ay * bx
        if math.hypot(dot, cross) < 1e-8:
            return None
        yaw = math.atan2(cross, dot)
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = (
            world[0] - c * body[0] + s * body[1],
            world[1] - s * body[0] - c * body[1],
        )
        residual = 0.0
        for label, (ring, _, _) in observed.items():
            mapped = tuple((x + c * u - s * v, y + s * u + c * v) for u, v in ring)
            residual = max(residual, _boundary_error(mapped, self.anchors[label]))
            if residual > self.max_residual_m:
                return None
        return Fix((x, y, yaw), residual, tuple(sorted(observed)), scene.captured_ms)

    def observe(self, scene: Scene) -> Fix | None:
        """Feed one fresh frame while stationary. Invalid or unstable sequences clear confirmations."""
        if scene.frame_id <= self._last_frame or scene.captured_ms <= self._last_stamp:
            self._count = 0
            self._first = None
            return None
        if scene.captured_ms - self._last_stamp > self.max_gap_ms:
            self._count = 0
            self._first = None
        self._last_frame, self._last_stamp = scene.frame_id, scene.captured_ms
        candidate = self._fit(scene)
        if candidate is None:
            self._count = 0
            self._first = None
            return None
        initial = self._first
        if (
            initial is None
            or initial.labels != candidate.labels
            or (
                math.dist(initial.pose[:2], candidate.pose[:2]) > self.max_residual_m
                or abs(math.remainder(initial.pose[2] - candidate.pose[2], 2 * math.pi))
                > 0.07
            )
        ):
            self._first = candidate
            self._count = 0
        self._count += 1
        return candidate if self._count >= self.confirmations else None
