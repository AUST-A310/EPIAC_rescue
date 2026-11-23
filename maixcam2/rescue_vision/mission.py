"""Single-item ground-pushing policy. World metres; positive yaw turns the nose left."""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise

from .types import Intent

SCORES = {"green": 5, "core": 10, "injured": 15}
# Maximum horizontal distance from a visible ground contact to any point of one item.
SPAN = {"green": 0.057, "core": 0.041, "injured": 0.090, "hazard": 0.057}
ZONES = {f"{team}_{part}" for team in ("red", "blue") for part in ("supply", "medical")}


def _xy(x, name="point"):
    if (
        not isinstance(x, (tuple, list))
        or len(x) != 2
        or not all(type(n) in (int, float) and math.isfinite(n) for n in x)
    ):
        raise ValueError(f"{name} must contain two finite coordinates")
    return tuple(map(float, x))


def _add(a, b, scale=1.0):
    return a[0] + scale * b[0], a[1] + scale * b[1]


def _sub(a, b):
    return a[0] - b[0], a[1] - b[1]


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def _norm(p):
    return math.hypot(*p)


def _unit(a):
    return math.cos(a), math.sin(a)


def _angle(v):
    return math.atan2(v[1], v[0])


def _side(v):
    return -v[1], v[0]


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _cross(a, b, p):
    return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])


def _edges(poly):
    return zip(poly, (*poly[1:], poly[0]))


def _segment_distance(p, a, b):
    delta = _sub(b, a)
    t = max(0.0, min(1.0, _dot(_sub(p, a), delta) / max(1e-15, _dot(delta, delta))))
    return math.dist(p, _add(a, delta, t))


def _inside(p, poly):
    if len(poly) < 3:
        return False
    inside = False
    for a, b in _edges(poly):
        if (a[1] > p[1]) != (b[1] > p[1]):
            at_x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if p[0] < at_x:
                inside = not inside
    return inside


def _fully_inside(inner, outer, margin=1.0):
    """Strict polygon containment. A chord crossing a concave bay fails too."""
    if len(inner) < 3 or len(outer) < 3 or not all(_inside(p, outer) for p in inner):
        return False
    # A cheap bounding-box test skips separated edge pairs on complex masks.
    for a, b in _edges(inner):
        for c, d in _edges(outer):
            if (
                max(a[0], b[0]) + margin < min(c[0], d[0])
                or max(c[0], d[0]) + margin < min(a[0], b[0])
                or max(a[1], b[1]) + margin < min(c[1], d[1])
                or max(c[1], d[1]) + margin < min(a[1], b[1])
            ):
                continue
            if (
                _cross(a, b, c) * _cross(a, b, d) <= 0
                and _cross(c, d, a) * _cross(c, d, b) <= 0
            ):
                return False
            if (
                min(
                    _segment_distance(a, c, d),
                    _segment_distance(b, c, d),
                    _segment_distance(c, a, b),
                    _segment_distance(d, a, b),
                )
                <= margin
            ):
                return False
    return True


def _overlap(a, b):
    if any(_inside(p, b) for p in a) or any(_inside(q, a) for q in b):
        return True
    for p, q in _edges(a):
        for x, y in _edges(b):
            if (
                max(p[0], q[0]) < min(x[0], y[0])
                or max(x[0], y[0]) < min(p[0], q[0])
                or max(p[1], q[1]) < min(x[1], y[1])
                or max(x[1], y[1]) < min(p[1], q[1])
            ):
                continue
            if (
                _cross(p, q, x) * _cross(p, q, y) <= 0
                and _cross(x, y, p) * _cross(x, y, q) <= 0
            ):
                return True
    return False


def _covered_pixels(ring, allowed):
    """Cover the whole strip rather than isolated samples. Keep replay usable without OpenCV."""
    if any(_fully_inside(ring, p, margin=0.0) for p in allowed):
        return True
    # Areas with holes arrive as several disjoint/abutting positive polygons.
    # Test horizontal scanline intervals including narrow breaks at polygon vertices.
    low, high = min(y for _, y in ring), max(y for _, y in ring)
    if high - low < 1.0 or not allowed:
        return False
    rows = {low, high, *(float(y) for y in range(math.ceil(low), math.ceil(high)))}
    for poly in (ring, *allowed):
        rows.update(y for _, y in poly if low < y < high)
    ordered = sorted(rows)

    def spans(poly, y):
        xs = sorted(
            a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            for a, b in _edges(poly)
            if min(a[1], b[1]) <= y < max(a[1], b[1])
        )
        return zip(xs[0::2], xs[1::2])

    for start, end in pairwise(ordered):
        for frac in (0.001, 0.5, 0.999):
            y = start + (end - start) * frac
            for left, right in spans(ring, y):
                for x1, x2 in sorted(
                    segment for p in allowed for segment in spans(p, y)
                ):
                    if x1 > left + 1e-7:
                        break
                    left = max(left, x2)
                    if left >= right - 1e-7:
                        break
                if left < right - 1e-7:
                    return False
    return True


@dataclass(frozen=True)
class Gate:
    entry: tuple[float, float]
    inward_rad: float
    width_m: float
    depth_m: float
    ramp_m: float

    @property
    def normal(self):
        return _unit(self.inward_rad)

    def axes(self, p):
        off = _sub(p, self.entry)
        return _dot(off, self.normal), _dot(off, _side(self.normal))

    def intersects(self, p, r):
        along, across = self.axes(p)
        return (
            math.hypot(
                max(0.0, -along, along - self.depth_m),
                max(0.0, abs(across) - self.width_m / 2),
            )
            <= r
        )

    def contains(self, p, radius):
        along, across = self.axes(p)
        return (
            self.ramp_m + radius < along < self.depth_m - radius
            and abs(across) + radius < self.width_m / 2
        )


@dataclass(frozen=True)
class MissionConfig:
    team: str
    field_bounds: tuple[float, float, float, float]
    gates: dict[str, Gate]
    search_waypoints: tuple[tuple[float, float], ...]
    robot_radius_m: float = 0.11
    contact_m: float = 0.13
    delivery_reach_m: float = 0.12
    max_speed_m_s: float = 0.08
    max_yaw_rad_s: float = 0.65
    blind_front_m: float = 0.14
    max_age_ms: int = 120
    min_confidence: float = 0.70
    stage_offset_m: float = 0.38
    handoff_gap_m: float = 0.018
    verify_frames: int = 3

    @classmethod
    def from_dict(cls, cfg):
        allowed = set(cls.__dataclass_fields__)
        if set(cfg) - allowed:
            raise ValueError(f"unknown mission settings: {sorted(set(cfg) - allowed)}")
        if cfg.get("team") not in ("red", "blue") or set(cfg.get("gates", {})) != ZONES:
            raise ValueError(
                "mission needs the drawn team and four named half-zone gates"
            )
        raw_bounds = cfg.get("field_bounds")
        if (
            not isinstance(raw_bounds, (tuple, list))
            or len(raw_bounds) != 4
            or not all(type(x) in (float, int) and math.isfinite(x) for x in raw_bounds)
        ):
            raise ValueError("field_bounds must be [xmin,ymin,xmax,ymax] in metres")
        x0, y0, x1, y1 = bounds = tuple(map(float, raw_bounds))
        if x1 <= x0 or y1 <= y0:
            raise ValueError("empty field bounds")
        gates = {}
        for name, value in cfg["gates"].items():
            gate = Gate(
                _xy(value["entry"], "gate entry"),
                value["inward_rad"],
                value.get("width_m", 0.33),
                value.get("depth_m", 0.36),
                value.get("ramp_m", 0.03),
            )
            if (
                not all(
                    type(v) in (int, float) and math.isfinite(v)
                    for v in (gate.inward_rad, gate.width_m, gate.depth_m, gate.ramp_m)
                )
                or gate.width_m <= 0
                or not 0 <= gate.ramp_m < gate.depth_m
                or not (x0 <= gate.entry[0] <= x1 and y0 <= gate.entry[1] <= y1)
            ):
                raise ValueError(f"invalid gate {name}")
            gates[name] = gate
        points = tuple(
            _xy(p, "search waypoint")
            for p in cfg.get("search_waypoints", [((x0 + x1) / 2, (y0 + y1) / 2)])
        )
        if not points or any(not (x0 < x < x1 and y0 < y < y1) for x, y in points):
            raise ValueError("search waypoints must be inside the field")
        extra = {
            k: v
            for k, v in cfg.items()
            if k not in ("team", "field_bounds", "gates", "search_waypoints")
        }
        out = cls(cfg["team"], bounds, gates, points, **extra)
        for k in (
            "robot_radius_m",
            "contact_m",
            "delivery_reach_m",
            "max_speed_m_s",
            "max_yaw_rad_s",
            "blind_front_m",
            "stage_offset_m",
            "handoff_gap_m",
        ):
            if (
                type(getattr(out, k)) not in (int, float)
                or not math.isfinite(getattr(out, k))
                or getattr(out, k) <= 0
            ):
                raise ValueError(f"{k} must be finite and positive")
        if (
            not 0 < out.min_confidence <= 1
            or type(out.max_age_ms) is not int
            or not 1 <= out.max_age_ms <= 150
            or type(out.verify_frames) is not int
            or out.verify_frames < 2
        ):
            raise ValueError(
                "invalid confidence, observation age or verification frame count"
            )
        return out


@dataclass(frozen=True)
class _Item:
    detection: object
    p: tuple[float, float]
    radius: float
    full_contact: bool

    @property
    def label(self):
        return self.detection.label


class _View:
    """All image decisions refer to this frame and this exposure's world pose."""

    def __init__(self, cfg, project, frame, pose):
        self.cfg, self.project, self.frame = cfg, project, frame
        self.pos = pose[:2]
        self.yaw = pose[2]
        self.forward, self.left = _unit(self.yaw), _unit(self.yaw + math.pi / 2)
        self.items, self.blocks, self.free, self.zones, self.zone_evidence = (
            [],
            [],
            [],
            {},
            {},
        )
        for det in frame.detections:
            if det.label == "free":
                if det.precise and det.confidence >= cfg.min_confidence:
                    self.free.append(det.outline)
                continue
            if det.label in ZONES:
                if det.confidence >= cfg.min_confidence:
                    self.zone_evidence.setdefault(det.label, []).append(det.outline)
                if det.precise and det.confidence >= cfg.min_confidence:
                    self.zones.setdefault(det.label, []).append(det.outline)
                continue
            self.blocks.append(det)
            world = []
            for pt in det.foot:
                try:
                    bx, by = project(pt)
                except ValueError:
                    continue
                world.append(_add(_add(self.pos, self.forward, bx), self.left, by))
            if not world:
                continue
            xs, ys = zip(*world)
            p = ((max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2)
            r = max(SPAN.get(det.label, 0.09), *(math.dist(p, q) for q in world))
            self.items.append(_Item(det, p, r, len(world) == len(det.foot)))

    def world(self, pixel):
        bx, by = self.project(pixel)
        return _add(_add(self.pos, self.forward, bx), self.left, by)

    def pixel(self, point):
        d = _sub(point, self.pos)
        try:
            return self.project.image((_dot(d, self.forward), _dot(d, self.left)))
        except ValueError:
            return None

    def clear_strip(self, heading, near, far, half_width, target=None, zone=None):
        axis = _unit(heading)
        points = [
            self.pixel(_add(_add(self.pos, axis, x), _side(axis), y))
            for x, y in (
                (near, -half_width),
                (far, -half_width),
                (far, half_width),
                (near, half_width),
            )
        ]
        return self.clear_area(points, target, zone)

    def clear_area(self, points, target=None, zone=None, registered_zone=()):
        if any(p is None for p in points):
            return False
        allowed = list(self.free)
        if target is not None:
            allowed.append(target.detection.outline)
        allowed.extend(self.zones.get(zone, ()))
        if registered_zone:
            allowed.append(registered_zone)
        forbidden = [
            det.outline
            for det in self.blocks
            if target is None or det is not target.detection
        ]
        forbidden.extend(
            ring
            for name, masks in self.zone_evidence.items()
            if name != zone
            for ring in masks
        )
        return not any(
            _overlap(points, poly) for poly in forbidden
        ) and _covered_pixels(points, allowed)

    def field_clear(self, p, r):
        a, b, c, d = self.cfg.field_bounds
        return (
            a + r <= p[0] <= c - r
            and b + r <= p[1] <= d - r
            and not any(g.intersects(p, r) for g in self.cfg.gates.values())
        )

    def obstacles(self, a, b, r, ignore=None):
        return any(
            item is not ignore and _segment_distance(item.p, a, b) <= r + item.radius
            for item in self.items
        )

    def can_move(self, heading, target=None):
        """Check a short, stoppable forward strip; rotation uses the current circumscribed disk."""
        r = self.cfg.robot_radius_m
        direction = _unit(heading)
        lead = max(self.cfg.blind_front_m + 0.06, self.cfg.contact_m + 0.06, r + 0.06)
        stop_center = _add(
            self.pos,
            direction,
            0.012 + self.cfg.max_speed_m_s * 0.12 + self.cfg.max_speed_m_s**2 / 0.60,
        )
        if not self.field_clear(stop_center, r) or self.obstacles(
            self.pos, stop_center, r, target
        ):
            return False
        # The already occupied disk is not visible to a forward camera. Beyond the measured
        # near blind region, require explicit traversable ground across the advancing nose.
        goal = (
            f"{self.cfg.team}_{'medical' if target.label == 'injured' else 'supply'}"
            if target
            else None
        )
        far = max(lead + 0.035, r + math.dist(self.pos, stop_center))
        return self.clear_strip(heading, self.cfg.blind_front_m, far, r, target, goal)

    def pivot_clear(self, target=None):
        radius = max(self.cfg.robot_radius_m, self.cfg.contact_m)
        return (
            self.clear_strip(
                self.yaw,
                max(radius, self.cfg.blind_front_m),
                max(radius, self.cfg.blind_front_m) + 0.045,
                radius,
                target,
            )
            and self.field_clear(self.pos, radius)
            and not self.obstacles(self.pos, self.pos, radius, target)
        )

    def confirmed(self, item):
        return (
            item.full_contact
            and item.detection.precise
            and item.detection.confidence >= self.cfg.min_confidence
        )


class Mission:
    def __init__(self, config, project):
        self.cfg, self.project = config, project
        self.score = 0
        self.deliveries = []  # camera-confirmed estimates, not the referee's score
        self._waypoint = 0
        self._last_frame = self._last_ms = -1
        self.relocated()

    def relocated(self):
        """After an independent pose reset, clear the current operation and retain the ledger."""
        self.phase = "search"
        self.label = None
        self._at = self._candidate = self._stroke = self._zone_ref = None
        self._matches = self._confirmed_frames = 0
        self._seen = 0
        self._leg = None
        self._side_choice = 0
        self._watch_point = self._bypass = self._last_item = self._approach_waypoint = (
            None
        )
        self._watch_ms = 0
        self._deferred = []

    def _retry_elsewhere(self, reason):
        """Release only a stationary/finished job. Revisit its position after a short delay."""
        blocked = [(name, p, t) for name, p, t in self._deferred if t > self._last_ms]
        blocked.append((self.label, self._at, self._last_ms + 12000))
        self.relocated()
        self._deferred = blocked
        return Intent("hold", reason=reason)

    def delivery_finished(self):
        """Called once after the C board confirmed retraction and torque release."""
        if self.phase != "actuate":
            raise RuntimeError("unexpected actuator completion")
        self.phase = "verify"
        self._verify_since = self._last_ms
        self._confirmed_frames = 0

    def _goal(self, label):
        return f"{self.cfg.team}_{'medical' if label == 'injured' else 'supply'}"

    def _prior(self, item):
        return any(
            tag["label"] == item.label and math.dist(item.p, tag["point"]) < 0.085
            for tag in self.deliveries
        )

    def _usable(self, v, item):
        return (
            item.label in SCORES
            and (self.deliveries or item.label == "green")
            and v.confirmed(item)
            and not self._prior(item)
            and not any(
                tag == item.label
                and until > self._last_ms
                and math.dist(p, item.p) < 0.09
                for tag, p, until in self._deferred
            )
            and not any(g.intersects(item.p, 0.008) for g in self.cfg.gates.values())
        )

    def _select(self, v, remaining_ms):
        options = []
        for item in v.items:
            if not self._usable(v, item):
                continue
            if any(
                _inside(pt, ring)
                for pt in item.detection.foot
                for masks in v.zone_evidence.values()
                for ring in masks
            ):
                continue
            gate = self.cfg.gates[self._goal(item.label)]
            reach = math.dist(item.p, gate.entry)
            travel = math.dist(v.pos, item.p) + reach
            cost_s = travel / self.cfg.max_speed_m_s + 4.0
            if remaining_ms < 1000 * cost_s:
                continue
            # Congestion at the object matters before committing to a single-item push.
            leg = self._leg_goal(item, gate)
            n = _unit(_angle(_sub(leg, item.p)))
            behind = _add(item.p, n, -self.cfg.contact_m - 0.045)
            if v.obstacles(
                item.p, _add(item.p, n, min(0.12, reach)), item.radius, item
            ):
                continue
            if not v.field_clear(behind, self.cfg.robot_radius_m) or v.obstacles(
                behind, behind, self.cfg.robot_radius_m, item
            ):
                continue
            options.append((cost_s / SCORES[item.label], item))
        if not options:
            self._candidate, self._matches = None, 0
            return False
        item = min(options, key=lambda x: x[0])[1]
        if (
            self._candidate is None
            or self._candidate.label != item.label
            or math.dist(self._candidate.p, item.p) > 0.045
        ):
            self._matches = 0
        self._candidate, self._matches = item, self._matches + 1
        if self._matches < 2:
            return True
        self.label, self._at, self._seen = item.label, item.p, self._last_ms
        self._last_item = item
        self.phase = "approach"
        self._leg = self._leg_goal(item, self.cfg.gates[self._goal(item.label)])
        self._side_choice = 0
        return True

    def _leg_goal(self, item, gate):
        along, across = gate.axes(item.p)
        if along < 0 and abs(across) < max(0.035, -0.13 * along):
            return _add(gate.entry, gate.normal, -self.cfg.handoff_gap_m)
        return _add(gate.entry, gate.normal, -self.cfg.stage_offset_m)

    def _turn(self, v, error, reason, target=None):
        if not v.pivot_clear(target):
            return Intent("hold", reason="pivot sweep obstructed")
        omega = max(-self.cfg.max_yaw_rad_s, min(self.cfg.max_yaw_rad_s, 2.4 * error))
        return Intent("drive", 0.0, omega, reason)

    def _toward(self, v, point, reason, target=None, max_speed=None, pivot_target=None):
        if target is None and self._bypass is not None:
            original, via, expires = self._bypass
            if (
                self._last_ms < expires
                and math.dist(original, point) < 0.09
                and math.dist(v.pos, via) > 0.035
            ):
                point = via
            else:
                self._bypass = None
        offset = _sub(point, v.pos)
        heading = _angle(offset)
        error = _wrap(heading - v.yaw)
        if abs(error) > 0.25:
            return self._turn(v, error, reason, target or pivot_target)
        if not v.can_move(heading, target):
            if target is None and self._bypass is None:
                for skew in (0.5, -0.5, 0.85, -0.85):
                    alternative = heading + skew
                    waypoint = _add(v.pos, _unit(alternative), 0.16)
                    if (
                        v.can_move(alternative)
                        and v.field_clear(waypoint, self.cfg.robot_radius_m)
                        and not v.obstacles(v.pos, waypoint, self.cfg.robot_radius_m)
                    ):
                        self._bypass = (point, waypoint, self._last_ms + 2500)
                        return self._turn(
                            v, _wrap(alternative - v.yaw), "route around obstacle"
                        )
            return Intent("hold", reason="corridor unknown or obstructed")
        speed = min(
            self.cfg.max_speed_m_s,
            max_speed or self.cfg.max_speed_m_s,
            max(0.015, 0.9 * _norm(offset)),
        )
        yaw = max(-self.cfg.max_yaw_rad_s, min(self.cfg.max_yaw_rad_s, 2.2 * error))
        return Intent("drive", speed, yaw, reason)

    def _search(self, v):
        points = self.cfg.search_waypoints
        p = points[self._waypoint % len(points)]
        if math.dist(v.pos, p) < 0.10:
            if len(points) > 1:
                self._waypoint = (self._waypoint + 1) % len(points)
                p = points[self._waypoint]
            else:
                return self._turn(v, 0.5, "survey field from waypoint")
        return self._toward(v, p, "search via measured field waypoint")

    def _track(self, v, stamp):
        choices = []
        for item in v.items:
            if item.label != self.label:
                continue
            if self.phase in ("actuate", "verify"):
                # The object can advance under the servo while the base remains stationary.
                d = _sub(item.p, self._stroke)
                if (
                    not -0.035
                    <= _dot(d, self._stroke_direction)
                    <= self.cfg.delivery_reach_m + 0.035
                    or abs(_dot(d, _side(self._stroke_direction))) > 0.045
                    or self._prior(item)
                ):
                    continue
            elif math.dist(item.p, self._at) > min(
                0.09, 0.040 + 0.00018 * (stamp - self._seen)
            ):
                continue
            choices.append(item)
        if len(choices) != 1 or not v.confirmed(choices[0]):
            return None
        item = choices[0]
        self._at, self._seen, self._last_item = item.p, stamp, item
        return item

    def _approach(self, v, item, n):
        cfg = self.cfg
        delta = _sub(item.p, v.pos)
        along, lateral = _dot(delta, n), _dot(delta, _side(n))
        if (
            abs(lateral) <= 0.028
            and cfg.contact_m - 0.025 <= along <= cfg.contact_m + 0.095
        ):
            error = _wrap(_angle(n) - v.yaw)
            if abs(error) > 0.15:
                return self._turn(v, error, "face single target along push line", item)
            self.phase = "push"
            self._watch_point, self._watch_ms = item.p, self._last_ms
            return Intent("hold", reason="single push line acquired")
        behind = _add(item.p, n, -cfg.contact_m - 0.06)
        clearance = cfg.robot_radius_m + item.radius + 0.01
        # If the direct approach cuts through the object, use a persistent side on a clearance arc.
        if (
            _segment_distance(item.p, v.pos, behind) < clearance
            and abs(lateral) > 0.028
        ) or along < 0:
            radius = max(clearance + 0.04, cfg.contact_m + 0.085)
            angle_from = _angle(_sub(v.pos, item.p))
            goal_angle = _angle(_sub(behind, item.p))
            if not self._side_choice:
                self._side_choice = 1 if _wrap(goal_angle - angle_from) >= 0 else -1
            for sign in (self._side_choice, -self._side_choice):
                p = _add(item.p, _unit(angle_from + sign * 0.55), radius)
                if v.field_clear(p, cfg.robot_radius_m) and not v.obstacles(
                    v.pos, p, cfg.robot_radius_m, item
                ):
                    behind, self._side_choice = p, sign
                    break
            else:
                return Intent("hold", reason="both sides of target approach blocked")
        self._approach_waypoint = behind
        pivot_target = (
            item
            if math.dist(v.pos, item.p) > max(cfg.robot_radius_m, cfg.contact_m) + 0.022
            else None
        )
        return self._toward(
            v, behind, "approach behind target", pivot_target=pivot_target
        )

    def _stage_turn(self, v, item):
        """Leave the single object on the ground and choose an outward forward tangent."""
        cfg = self.cfg
        # A body already separated may immediately plan a fresh rear approach.
        if (
            math.dist(v.pos, item.p)
            > max(cfg.robot_radius_m, cfg.contact_m) + item.radius + 0.035
        ):
            self.phase = "approach"
            return Intent("hold", reason="plan next push face")
        desired = _unit(_angle(_sub(self._leg, item.p)))
        rear = _add(item.p, desired, -cfg.contact_m - 0.08)
        bearing = _angle(_sub(item.p, v.pos))
        preferred = 1 if _wrap(_angle(_sub(rear, v.pos)) - bearing) >= 0 else -1
        for sign in (preferred, -preferred):
            heading = bearing + sign * 0.61 * math.pi
            end = _add(v.pos, _unit(heading), 0.16)
            if v.field_clear(end, cfg.robot_radius_m) and not v.obstacles(
                v.pos, end, cfg.robot_radius_m, item
            ):
                self._escape_heading = heading
                self._escape_anchor = item.p
                self._escape_stamp = self._last_ms
                self.phase, self._bypass = "separate", None
                return Intent(
                    "hold", reason="staged single item; choose outward tangent"
                )
        return Intent("hold", reason="no clear side for change of push face")

    def _separate(self, v):
        # The target can leave the frontal image while we turn away. Translation only
        # follows a currently visible clear corridor that increases its metric distance.
        if self._last_ms - self._escape_stamp > 7500:
            self.relocated()
            return Intent("hold", reason="staging turn timed out")
        near = [
            item
            for item in v.items
            if item.label == self.label
            and math.dist(item.p, self._escape_anchor) <= 0.10
        ]
        if len(near) > 1 or (
            near
            and (
                not v.confirmed(near[0])
                or math.dist(near[0].p, self._escape_anchor) > 0.035
            )
        ):
            return Intent("hold", reason="staged item displaced or ambiguous")
        item = near[0] if near else None
        if item:
            self._at, self._seen, self._last_item = item.p, self._last_ms, item
        distance = math.dist(v.pos, self._escape_anchor)
        if distance < self.cfg.robot_radius_m + 0.006:
            return Intent("hold", reason="staged object inside chassis sweep")
        if self.phase == "reacquire":
            if item:
                self.phase = "approach"
                return Intent("hold", reason="reacquired staged item")
            error = _wrap(_angle(_sub(self._escape_anchor, v.pos)) - v.yaw)
            return self._turn(v, error, "observe staged item")
        clearance = (
            max(self.cfg.contact_m, self.cfg.robot_radius_m)
            + self._last_item.radius
            + 0.04
        )
        if distance >= clearance:
            self.phase = "reacquire"
            self._escape_stamp = self._last_ms
            return Intent("hold", reason="clear of staged object")
        error = _wrap(self._escape_heading - v.yaw)
        if abs(error) > 0.07:
            return self._turn(
                v, error, "rotate stowed nose away from single item", item
            )
        away = _sub(v.pos, self._escape_anchor)
        if _dot(v.forward, away) <= 0 or not v.can_move(v.yaw, item):
            return Intent("hold", reason="outward tangent is unobserved or occupied")
        return Intent(
            "drive",
            min(0.05, self.cfg.max_speed_m_s),
            0.0,
            "separate along observed forward tangent",
        )

    def _confirmed_reference(self, v, gate, zone):
        """Register visible side witnesses to a pre-stroke clean zone while the base holds."""
        if self._zone_ref is None or not v.zone_evidence.get(zone):
            return None
        prior, poly = self._zone_ref
        if (
            v.frame.captured_ms - prior.frame.captured_ms > 9000
            or math.dist(v.pos, prior.pos) > 0.018
            or abs(_wrap(v.yaw - prior.yaw)) > 0.09
        ):
            return None
        # Check a visible patch on each side of the stroke. The expected object may now
        # occlude the middle of the floor-class mask. Only its pre-stroke clean boundary
        # supplies missing geometry; a coarse current zone detection alone cannot score.
        for sign in (-1, 1):
            visible = False
            for depth in (0.38, 0.60):
                p = _add(
                    _add(gate.entry, gate.normal, gate.depth_m * depth),
                    _side(gate.normal),
                    sign * gate.width_m * 0.32,
                )
                prev_uv, cur_uv = prior.pixel(p), v.pixel(p)
                if (
                    prev_uv is not None
                    and cur_uv is not None
                    and _inside(prev_uv, poly)
                    and any(_inside(cur_uv, q) for q in v.zone_evidence[zone])
                    and not any(_inside(cur_uv, det.outline) for det in v.blocks)
                ):
                    visible = True
                    break
            if not visible:
                return None
        return prior, poly

    def _guard_stroke(self, v, item, gate):
        r = SPAN[item.label]
        direction = self._stroke_direction if self._stroke is not None else v.forward
        start = self._stroke or item.p
        end = _add(start, direction, self.cfg.delivery_reach_m)
        zone = self._goal(item.label)
        if not gate.contains(end, r):
            return False
        if not v.field_clear(v.pos, self.cfg.robot_radius_m) or v.obstacles(
            start, end, r + 0.005, item
        ):
            return False
        if any(
            any(
                other.intersects(
                    _add(start, direction, self.cfg.delivery_reach_m * i / 6), r
                )
                for name, other in self.cfg.gates.items()
                if name != zone
            )
            for i in range(7)
        ):
            return False
        uv = v.pixel(end)
        if uv is None:
            return False
        clean = next(
            (poly for poly in v.zones.get(zone, ()) if _inside(uv, poly)), None
        )
        prior = (
            self._confirmed_reference(v, gate, zone)
            if self._stroke is not None
            else None
        )
        if clean is None:
            if prior is None:
                return False
            old = prior[0].pixel(end)
            if old is None or not _inside(old, prior[1]):
                return False
        swept = [
            v.pixel(_add(p, _side(direction), width))
            for p, width in ((start, -r), (end, -r), (end, r), (start, r))
        ]
        registered = ()
        if prior is not None:
            try:
                warped = tuple(v.pixel(prior[0].world(pt)) for pt in prior[1])
                if all(pt is not None for pt in warped):
                    registered = warped
            except ValueError:
                pass
        if not v.clear_area(swept, item, zone, registered):
            return False
        if self._stroke is None:
            self._zone_ref = (v, clean)
        return True

    def _push(self, v, item, gate, stamp):
        cfg = self.cfg
        handoff = _add(gate.entry, gate.normal, -cfg.handoff_gap_m)
        final_leg = math.dist(self._leg, handoff) < 0.001
        n = (
            gate.normal
            if final_leg and math.dist(item.p, handoff) < 0.15
            else _unit(_angle(_sub(self._leg, item.p)))
        )
        along_gate, across_gate = gate.axes(item.p)
        delta = _sub(item.p, v.pos)
        lateral = _dot(delta, _side(n))
        forward = _dot(delta, n)
        if math.dist(item.p, self._watch_point) >= 0.014:
            self._watch_point, self._watch_ms = item.p, stamp
        if stamp - self._watch_ms > 4000 and forward < cfg.contact_m + 0.035:
            return self._retry_elsewhere("stalled push deferred for another approach")
        if (
            final_leg
            and abs(along_gate + cfg.handoff_gap_m) <= 0.025
            and abs(across_gate) <= 0.03
            and abs(_dot(delta, v.left)) <= 0.03
            and abs(_wrap(gate.inward_rad - v.yaw)) <= 0.16
            and cfg.contact_m - 0.025 <= _dot(delta, v.forward) <= cfg.contact_m + 0.025
        ):
            if not self._guard_stroke(v, item, gate):
                return Intent(
                    "hold", reason="delivery sweep or intended zone lacks evidence"
                )
            self._stroke = item.p
            self._stroke_direction = v.forward
            self.phase = "actuate"
            return Intent("deliver", reason="single object at validated correct gate")
        if not final_leg and math.dist(item.p, self._leg) < 0.032:
            self._leg = handoff
            self._side_choice = 0
            return self._stage_turn(v, item)
        if (
            abs(lateral) > 0.040
            or abs(_wrap(_angle(n) - v.yaw)) > 0.42
            or forward < cfg.contact_m - 0.025
        ):
            return self._stage_turn(v, item)
        if v.obstacles(item.p, _add(item.p, n, 0.085), item.radius, item):
            return Intent("hold", reason="another instance in single-item push path")
        if stamp - self._watch_ms > 2200 and forward < cfg.contact_m + 0.035:
            return Intent("hold", reason="no measurable target progress")
        desired = _add(item.p, n, 0.14)
        return self._toward(
            v, desired, "push single object on observed ground", item, 0.060
        )

    def _verify(self, v, item, gate):
        zones = v.zones.get(self._goal(item.label), ())
        radius = SPAN[item.label]
        image_inside = any(
            _fully_inside(item.detection.outline, poly) for poly in zones
        )
        if not image_inside:
            ref = self._confirmed_reference(v, gate, self._goal(item.label))
            if ref is not None:
                try:
                    transformed = tuple(
                        ref[0].pixel(v.world(pt)) for pt in item.detection.outline
                    )
                    image_inside = all(
                        p is not None for p in transformed
                    ) and _fully_inside(transformed, ref[1])
                except ValueError:
                    image_inside = False
        full = gate.contains(item.p, radius) and image_inside and not self._prior(item)
        self._confirmed_frames = self._confirmed_frames + 1 if full else 0
        if self._confirmed_frames < self.cfg.verify_frames:
            return Intent(
                "hold", reason="verify full object after release on fresh frames"
            )
        self.deliveries.append(
            {
                "label": item.label,
                "point": item.p,
                "zone": self._goal(item.label),
                "stamp_ms": self._last_ms,
            }
        )
        self.score += SCORES[item.label]
        self.relocated()
        return Intent("hold", reason="visual delivery confirmed")

    def step(self, scene, pose, now_ms, remaining_ms):
        """Consume one new inference at its exposure pose. Reasons are suitable for structured logs."""
        if (
            scene.frame_id <= self._last_frame
            or scene.captured_ms <= self._last_ms
            or not 0 <= now_ms - scene.captured_ms <= self.cfg.max_age_ms
        ):
            self._confirmed_frames = 0
            return Intent("hold", reason="missing, stale or repeated camera frame")
        if (
            remaining_ms <= 0
            or len(pose) != 3
            or not all(math.isfinite(n) for n in pose)
        ):
            return Intent("hold", reason="clock expired or pose unavailable")
        gap = scene.captured_ms - self._last_ms
        self._last_frame, self._last_ms = scene.frame_id, scene.captured_ms
        if gap > max(120, self.cfg.max_age_ms):
            self._confirmed_frames = self._matches = 0
            self._candidate = None
            if self.phase == "actuate":
                return Intent(
                    "hold", reason="new visual authority interrupted during stroke"
                )
        v = _View(self.cfg, self.project, scene, pose)
        if self.phase == "verify" and self._last_ms - self._verify_since > 6000:
            return self._retry_elsewhere("unconfirmed delivery deferred without points")
        if self.phase in ("separate", "reacquire"):
            return self._separate(v)
        if self.phase == "search":
            if self._select(v, remaining_ms):
                return Intent("hold", reason="confirm or lock a single target")
            if not v.free:
                return Intent("hold", reason="no observed traversable ground")
            return self._search(v)
        item = self._track(v, scene.captured_ms)
        if item is None:
            self._confirmed_frames = 0
            age = scene.captured_ms - self._seen
            ambiguous = any(
                other.label == self.label and math.dist(other.p, self._at) <= 0.10
                for other in v.items
            )
            if (
                self.phase == "approach"
                and self._last_item
                and not ambiguous
                and age <= 3500
            ):
                v.items.append(self._last_item)
                distance = math.dist(v.pos, self._at)
                padding = max(self.cfg.robot_radius_m, self.cfg.contact_m)
                pivot_target = self._last_item if distance > padding + 0.022 else None
                # On an empty flank maneuver the target can leave the frontal camera. Follow
                # the previously selected waypoint briefly using current free-space evidence
                # and the last measured object as an obstacle, then turn to identify it again.
                if (
                    self._approach_waypoint
                    and 0 < age <= 1500
                    and distance > padding + 0.030
                    and math.dist(v.pos, self._approach_waypoint) > 0.035
                ):
                    return self._toward(
                        v,
                        self._approach_waypoint,
                        "visible flank to reacquire target",
                        pivot_target=pivot_target,
                    )
                error = _wrap(_angle(_sub(self._at, v.pos)) - v.yaw)
                if abs(error) > 0.20 and v.free:
                    return self._turn(
                        v,
                        error,
                        "reacquire fixed target after staging turn",
                        pivot_target,
                    )
            if self.phase in ("approach", "push") and age > 1100:
                self.relocated()
            return Intent("hold", reason="target lost, ambiguous or partially observed")
        gate = self.cfg.gates[self._goal(item.label)]
        if self.phase == "actuate":
            if self._guard_stroke(v, item, gate):
                return Intent(
                    "deliver", reason="active single-item stroke remains clear"
                )
            return Intent("hold", reason="actuator clearance no longer confirmed")
        if self.phase == "verify":
            return self._verify(v, item, gate)
        if self.phase == "approach":
            return self._approach(v, item, _unit(_angle(_sub(self._leg, item.p))))
        return self._push(v, item, gate, scene.captured_ms)
