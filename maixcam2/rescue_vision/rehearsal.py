"""On-field non-contact visits. Both ends require fresh observations and stopped wheel feedback."""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, replace

from .mission import (
    SCORES,
    Mission,
    _add,
    _angle,
    _inside,
    _segment_distance,
    _side,
    _sub,
    _unit,
    _View,
    _wrap,
)
from .types import Intent


@dataclass(frozen=True)
class RehearsalConfig:
    clearance_m: float
    gate_standoff_m: float
    association_m: float = 0.075
    confirm_frames: int = 3
    stop_ms: int = 180
    target_band_m: float = 0.055

    @classmethod
    def from_dict(cls, row):
        try:
            out = cls(**row)
        except TypeError as exc:
            raise ValueError(
                "rehearsal requires clearance_m, gate_standoff_m and known keys"
            ) from exc
        for name, lo, hi in (
            ("clearance_m", 0.01, 0.5),
            ("gate_standoff_m", 0.1, 1.5),
            ("association_m", 0.02, 0.20),
            ("target_band_m", 0.025, 0.20),
        ):
            n = getattr(out, name)
            if type(n) not in (int, float) or not math.isfinite(n) or not lo <= n <= hi:
                raise ValueError(f"invalid rehearsal {name} (metres)")
        if (
            type(out.confirm_frames) is not int
            or not 2 <= out.confirm_frames <= 20
            or type(out.stop_ms) is not int
            or not 60 <= out.stop_ms <= 2000
        ):
            raise ValueError(
                "rehearsal confirmations require fresh frames and a brake dwell"
            )
        return out


@dataclass
class _Mark:
    label: str
    p: tuple[float, float]
    radius: float
    stamp: int


class FieldRehearsal(Mission):
    """The match navigator's empty-vehicle steering, with a separate observation-only state machine."""

    def __init__(self, config, project, rehearsal):
        self.rehearsal = rehearsal
        self.visits = []
        self.minimum_clearance_m = None
        self.hull = max(config.robot_radius_m, config.contact_m)
        effective = self.hull + rehearsal.clearance_m
        if rehearsal.gate_standoff_m < effective + 0.035:
            raise ValueError(
                "gate observation distance cannot clear the measured complete chassis"
            )
        super().__init__(replace(config, robot_radius_m=effective), project)

    def relocated(self):
        super().relocated()
        self._marks = []
        self._route = []
        self._planning = None
        self._route_goal = self._observer = self._item_evidence = None
        self.minimum_clearance_m = None
        self._wheel_stopped = False
        self._reset_dwell()

    def _reset_dwell(self):
        self._count = 0
        self._dwell_since = None

    def set_wheel_feedback(self, stationary):
        if type(stationary) is not bool:
            raise ValueError("stationary requires fresh wheel and gyro evidence")
        self._wheel_stopped = stationary

    def delivery_finished(self):
        raise RuntimeError(
            "an actuator completion is invalid during a non-contact rehearsal"
        )

    def _update_marks(self, v, stamp):
        # Stationary training props remain obstacles when they leave the front camera. A
        # referee relocation discards this map; the separately evidenced visit ledger persists.
        self._marks = [
            m
            for m in self._marks
            if m.label not in ("opponent", "unknown") or stamp - m.stamp <= 900
        ]
        used = set()
        for item in v.items:
            matches = [
                m
                for m in self._marks
                if id(m) not in used
                and m.label == item.label
                and math.dist(m.p, item.p) < 0.045
            ]
            if matches:
                mark = min(matches, key=lambda m: math.dist(m.p, item.p))
                mark.p, mark.stamp, mark.radius = (
                    item.p,
                    stamp,
                    max(mark.radius, item.radius),
                )
            else:
                mark = _Mark(item.label, item.p, item.radius, stamp)
                self._marks.append(mark)
            used.add(id(mark))
        self.minimum_clearance_m = min(
            (math.dist(v.pos, m.p) - self.hull - m.radius for m in self._marks),
            default=None,
        )

    def _segment(self, v, a, b):
        """Conservative continuous configuration-space segment for an empty chassis."""
        r = self.cfg.robot_radius_m
        if any(_segment_distance(m.p, a, b) <= r + m.radius for m in self._marks):
            return False
        xmin, ymin, xmax, ymax = self.cfg.field_bounds
        if any(
            not (xmin + r <= x <= xmax - r and ymin + r <= y <= ymax - r)
            for x, y in (a, b)
        ):
            return False
        for gate in self.cfg.gates.values():
            x, y = gate.axes(a)
            end_x, end_y = gate.axes(b)
            lo, hi = 0.0, 1.0
            # Segment against the conservatively inflated rectangular gate, including its toe.
            for p, dp, l, h in (
                (x, end_x - x, -r, gate.depth_m + r),
                (y, end_y - y, -gate.width_m / 2 - r, gate.width_m / 2 + r),
            ):
                if abs(dp) < 1e-10:
                    if p < l or p > h:
                        lo, hi = 1, 0
                        break
                else:
                    t0, t1 = sorted(((l - p) / dp, (h - p) / dp))
                    lo, hi = max(lo, t0), min(hi, t1)
            if lo <= hi:
                return False
        return True

    def _detour(self, v, goal):
        """Bounded 8-neighbour A* on surveyed geometry. Live ground masks authorize each motion."""
        if self._segment(v, v.pos, goal):
            self._route = []
            self._planning = None
            return goal
        if self._route_goal is None or math.dist(goal, self._route_goal) > 0.045:
            self._route = []
            self._planning = None
        while self._route and math.dist(v.pos, self._route[0]) < 0.040:
            self._route.pop(0)
        if self._route and self._segment(v, v.pos, self._route[0]):
            return self._route[0]
        self._route = []
        self._route_goal = goal
        if not self._segment(v, v.pos, v.pos) or not self._segment(v, goal, goal):
            return None
        # Anchor the grid at the actual pose, so there is no untested start-cell jump.
        step = 0.075
        if self._planning is None:
            start = (0, 0)
            queue = [(math.dist(v.pos, goal), 0.0, start)]
            prev, best = {start: None}, {start: 0.0}
            self._planning = (v.pos, queue, prev, best)
        origin, queue, prev, best = self._planning
        if math.dist(origin, v.pos) > 0.035:
            self._planning = None
            return None

        def world(cell):
            return origin[0] + cell[0] * step, origin[1] + cell[1] * step

        directions = [
            (1, 0),
            (-1, 0),
            (0, 1),
            (0, -1),
            (1, 1),
            (-1, 1),
            (1, -1),
            (-1, -1),
        ]
        # At most eight expansions per exposure, irrespective of processor speed. A pending
        # or impossible plan authorizes no movement; the next fresh camera frame resumes it.
        for _ in range(8):
            if not queue or len(best) > 1900:
                self._planning = None
                return None
            _, cost, cell = heapq.heappop(queue)
            if cost > best[cell]:
                continue
            p = world(cell)
            if self._segment(v, p, goal):
                path = [goal]
                while prev[cell] is not None:
                    path.append(world(cell))
                    cell = prev[cell]
                path.reverse()
                # String-pull the prefix; only a few waypoints are then needed around a prop.
                self._route = path
                self._planning = None
                while len(self._route) > 1 and self._segment(v, origin, self._route[1]):
                    self._route.pop(0)
                return (
                    self._route[0] if self._segment(v, v.pos, self._route[0]) else None
                )
            for dx, dy in directions:
                nxt = (cell[0] + dx, cell[1] + dy)
                d = cost + step * math.hypot(dx, dy)
                if d >= best.get(nxt, math.inf) or not self._segment(v, p, world(nxt)):
                    continue
                best[nxt], prev[nxt] = d, cell
                heapq.heappush(queue, (d + math.dist(world(nxt), goal), d, nxt))
        return None

    def _navigate(self, v, goal, reason):
        via = self._detour(v, goal)
        if via is None:
            return Intent("hold", reason="no non-contact route to observation point")
        error = _wrap(_angle(_sub(via, v.pos)) - v.yaw)
        if abs(error) > 0.14:
            return self._turn(v, error, reason)
        if not v.can_move(v.yaw):
            return Intent(
                "hold", reason="non-contact corridor lacks current ground evidence"
            )
        d = math.dist(v.pos, via)
        return Intent(
            "drive",
            min(self.cfg.max_speed_m_s, 0.8 * d),
            max(-self.cfg.max_yaw_rad_s, min(self.cfg.max_yaw_rad_s, 2 * error)),
            reason,
        )

    def _eligible(self, v, i):
        if (
            i.label not in SCORES
            or (not self.visits and i.label != "green")
            or not v.confirmed(i)
        ):
            return False
        if any(g.intersects(i.p, i.radius) for g in self.cfg.gates.values()):
            return False
        if any(
            t["label"] == i.label
            and math.dist(i.p, t["point"]) <= self.rehearsal.association_m
            for t in self.visits
        ):
            return False
        return not any(
            j is not i
            and j.label == i.label
            and math.dist(i.p, j.p) <= self.rehearsal.association_m
            for j in v.items
        )

    def _gate_visible(self, v):
        name = self._goal(self.label)
        gate = self.cfg.gates[name]
        masks = v.zones.get(name, ())
        if len(masks) != 1:
            return False
        # The expected label covering a few image pixels is insufficient: reject a
        # distant half-zone, oversized blob or truncated polygon at the wrong depth.
        try:
            projected = [gate.axes(v.world(uv)) for uv in masks[0]]
        except ValueError:
            return False
        depths, sides = zip(*projected)
        tolerance = max(0.030, 2 * self.project.validation_max_error_m)
        bounds = (min(depths), max(depths), min(sides), max(sides))
        surveyed = (gate.ramp_m, gate.depth_m, -gate.width_m / 2, gate.width_m / 2)
        if any(
            abs(actual - expected) > tolerance
            for actual, expected in zip(bounds, surveyed)
        ):
            return False
        for depth, side in ((0.30, -0.22), (0.30, 0.22), (0.70, 0.0)):
            p = _add(
                _add(
                    gate.entry,
                    gate.normal,
                    gate.ramp_m + (gate.depth_m - gate.ramp_m) * depth,
                ),
                _side(gate.normal),
                gate.width_m * side,
            )
            pixel = v.pixel(p)
            if (
                pixel is None
                or not _inside(pixel, masks[0])
                or any(_inside(pixel, d.outline) for d in v.blocks)
                or any(
                    _inside(pixel, ring)
                    for label, polys in v.zone_evidence.items()
                    if label != name
                    for ring in polys
                )
            ):
                return False
        return True

    def _stopped(self, stamp, feedback):
        if not feedback:
            self._reset_dwell()
            return False
        self._count += 1
        if self._dwell_since is None:
            self._dwell_since = stamp
        return (
            self._count >= self.rehearsal.confirm_frames
            and stamp - self._dwell_since >= self.rehearsal.stop_ms
        )

    def _clear_job(self):
        self.phase, self.label = "search", None
        self._route, self._candidate, self._matches = [], None, 0
        self._item_evidence = self._observer = None
        self._planning = None
        self._reset_dwell()

    def _search_visit(self, v, stamp):
        options = [i for i in v.items if self._eligible(v, i)]
        if options:
            chosen = min(
                options,
                key=lambda i: (
                    (
                        math.dist(v.pos, i.p)
                        + math.dist(i.p, self.cfg.gates[self._goal(i.label)].entry)
                    )
                    / SCORES[i.label]
                ),
            )
            if (
                self._candidate is None
                or self._candidate.label != chosen.label
                or math.dist(self._candidate.p, chosen.p) > self.rehearsal.association_m
            ):
                self._matches = 0
            self._matches += 1
            self._candidate = chosen
            if self._matches >= 2:
                self._anchor = chosen.p
                self.phase, self.label, self._at, self._seen = (
                    "observe_item",
                    chosen.label,
                    chosen.p,
                    stamp,
                )
                self._route = []
            return Intent("hold", reason="confirm single rehearsal target")
        self._matches, self._candidate = 0, None
        p = self.cfg.search_waypoints[self._waypoint % len(self.cfg.search_waypoints)]
        if math.dist(v.pos, p) < 0.08:
            self._waypoint = (self._waypoint + 1) % len(self.cfg.search_waypoints)
            p = self.cfg.search_waypoints[self._waypoint]
            if math.dist(v.pos, p) < 0.08:
                return self._turn(v, 0.5, "scan from measured rehearsal waypoint")
        return self._navigate(v, p, "search on real field")

    def _observe_item(self, v, stamp, stopped):
        seen = [
            i
            for i in v.items
            if i.label == self.label
            and math.dist(i.p, self._at) <= self.rehearsal.association_m
        ]
        if len(seen) != 1 or not self._eligible(v, seen[0]):
            self._reset_dwell()
            if stamp - self._seen > 1000:
                self._clear_job()
            return Intent("hold", reason="rehearsal target uncertain")
        item = seen[0]
        self._at, self._seen = item.p, stamp
        bearing = _angle(_sub(item.p, v.pos))
        brake = 0.012 + self.cfg.max_speed_m_s * 0.12 + self.cfg.max_speed_m_s**2 / 0.60
        minimum = self.cfg.robot_radius_m + item.radius + brake
        ceiling = minimum + self.rehearsal.target_band_m
        distance = math.dist(item.p, v.pos)
        error = _wrap(bearing - v.yaw)
        if distance > ceiling:
            self._reset_dwell()
            goal = _add(
                item.p, _unit(bearing), -(minimum + self.rehearsal.target_band_m / 2)
            )
            return self._navigate(v, goal, "approach rehearsal observation distance")
        if distance < minimum:
            self._reset_dwell()
            return Intent("hold", reason="rehearsal target too close")
        if abs(error) > 0.10:
            self._reset_dwell()
            return self._turn(v, error, "align on stationary real target")
        if self._stopped(stamp, stopped):
            self._item_evidence = {
                "label": self.label,
                "point": item.p,
                "item_frame_id": v.frame.frame_id,
                "item_ms": stamp,
                "item_pose": (*v.pos, v.yaw),
                "item_clearance_m": self.minimum_clearance_m,
            }
            self.phase = "observe_gate"
            self._route = []
            self._reset_dwell()
        return Intent("hold", reason="stopped visual observation of rehearsal target")

    def _observe_gate(self, v, stamp, stopped):
        name = self._goal(self.label)
        g = self.cfg.gates[name]
        centre = _add(g.entry, g.normal, -self.rehearsal.gate_standoff_m)
        if self._observer is None or not self._segment(
            v, self._observer, self._observer
        ):
            # A stationary prop can occupy the centreline viewpoint. Use a surveyed
            # exterior flank and look in toward the actual labelled scoring interior.
            choices = [
                _add(centre, _side(g.normal), g.width_m * offset)
                for offset in (0, -0.6, 0.6, -1.1, 1.1)
            ]
            self._observer = next(
                (
                    p
                    for p in choices
                    if self._segment(v, p, p)
                    and math.dist(p, self._item_evidence["item_pose"][:2]) > 0.09
                ),
                None,
            )
            if self._observer is None:
                self._reset_dwell()
                return Intent("hold", reason="no clear exterior gate viewpoint")
        goal = self._observer
        if math.dist(v.pos, goal) > 0.030:
            self._reset_dwell()
            return self._navigate(v, goal, "travel empty to own gate observation point")
        look = _add(g.entry, g.normal, g.depth_m * 0.5)
        yaw_error = _wrap(_angle(_sub(look, v.pos)) - v.yaw)
        if abs(yaw_error) > 0.11:
            self._reset_dwell()
            return self._turn(v, yaw_error, "align on own gate from outside")
        if math.dist(
            v.pos, self._item_evidence["item_pose"][:2]
        ) < 0.060 or not self._gate_visible(v):
            self._reset_dwell()
            return Intent("hold", reason="own gate or distinct endpoint unconfirmed")
        if self._stopped(stamp, stopped):
            self.visits.append(
                dict(
                    self._item_evidence,
                    zone=name,
                    gate_frame_id=v.frame.frame_id,
                    gate_ms=stamp,
                    gate_pose=(*v.pos, v.yaw),
                    gate_clearance_m=self.minimum_clearance_m,
                )
            )
            self._clear_job()
            return Intent("hold", reason="non-contact field visit confirmed")
        return Intent("hold", reason="stopped visual observation of own gate")

    def step(self, scene, pose, now_ms, remaining_ms):
        stopped, self._wheel_stopped = self._wheel_stopped, False
        self.minimum_clearance_m = None
        if (
            scene.frame_id <= self._last_frame
            or scene.captured_ms <= self._last_ms
            or remaining_ms <= 0
            or not 0 <= now_ms - scene.captured_ms <= self.cfg.max_age_ms
            or len(pose) != 3
            or not all(math.isfinite(x) for x in pose)
        ):
            self._reset_dwell()
            return Intent("hold", reason="missing fresh rehearsal scene, clock or pose")
        if scene.captured_ms - self._last_ms > self.cfg.max_age_ms:
            self._reset_dwell()
            self._candidate, self._matches = None, 0
        stamp = scene.captured_ms
        self._last_frame, self._last_ms = scene.frame_id, stamp
        v = _View(self.cfg, self.project, scene, pose)
        self._update_marks(v, stamp)
        if self.phase in ("observe_item", "observe_gate"):
            near = [
                i
                for i in v.items
                if i.label == self.label
                and v.confirmed(i)
                and math.dist(i.p, self._anchor) <= self.rehearsal.association_m
            ]
            movement = max(0.025, 2 * self.project.validation_max_error_m)
            if len(near) == 1 and math.dist(near[0].p, self._anchor) > movement:
                self.phase = "inspect_prop"
        if self.phase == "inspect_prop":
            self._reset_dwell()
            return Intent("hold", reason="fixed rehearsal prop appears to have moved")
        if (
            not v.free
            or not v.field_clear(v.pos, self.cfg.robot_radius_m)
            or (
                self.minimum_clearance_m is not None
                and self.minimum_clearance_m < self.rehearsal.clearance_m
            )
        ):
            self._reset_dwell()
            return Intent("hold", reason="rehearsal chassis clearance unavailable")
        if self.phase == "search":
            return self._search_visit(v, stamp)
        if self.phase == "observe_item":
            return self._observe_item(v, stamp, stopped)
        return self._observe_gate(v, stamp, stopped)
