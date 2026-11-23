"""Generate a 180 s SYNTHETIC, wheel-integrated rehearsal. No serial port, hardware or models."""

import argparse
import json
import math
import sys
from copy import deepcopy
from dataclasses import asdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from generate import GROUND, MISSION, rect_points
from rescue_vision.geometry import GroundMap
from rescue_vision.mission import MissionConfig
from rescue_vision.rehearsal import FieldRehearsal, RehearsalConfig
from rescue_vision.types import Scene

PERIOD_MS = 40
DURATION_MS = 180000
TRACK_M = 0.16
REHEARSAL = {"clearance_m": 0.035, "gate_standoff_m": 0.26}
PROPS = (
    ("green", (1.23, 1.05)),
    ("injured", (1.22, 1.88)),
    ("core", (0.85, 2.05)),
    ("hazard", (0.62, 1.62)),
)


def world(point, team):
    return tuple(point) if team == "red" else (3.0 - point[0], 3.0 - point[1])


def configuration(team):
    cfg = deepcopy(MISSION)
    cfg.pop("delivery_reach_m")
    cfg["team"] = team
    cfg["search_waypoints"] = [
        world(p, team) for p in ((0.87, 1.32), (0.71, 1.77), (1.06, 1.74))
    ]
    gates = {}
    for label, gate in cfg["gates"].items():
        gate["entry"] = world(gate["entry"], team)
        if team == "blue":
            gate["inward_rad"] += math.pi
            side, kind = label.split("_")
            label = ("blue" if side == "red" else "red") + "_" + kind
        gates[label] = gate
    cfg["gates"] = gates
    return {
        "mode": "rehearse",
        "source": "synthetic",
        "vision": {"width": 640, "height": 480},
        "ground": "ground.json",
        "max_projection_error_m": 0.012,
        "mission": cfg,
        "rehearsal": REHEARSAL,
    }


def render(index, pose, gates, props):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)

    def pixel(p):
        dx, dy = p[0] - x, p[1] - y
        return (320 - 400 * (-dx * s + dy * c), 460 - 400 * (dx * c + dy * s))

    def record(label, outline, foot):
        return {
            "label": label,
            "confidence": 0.99,
            "outline": outline,
            "foot": foot,
            "precise": True,
        }

    screen = rect_points(2, 2, 637, 477)
    ds = [record("free", screen, screen)]
    for label, g in gates.items():
        axis = (math.cos(g.inward_rad), math.sin(g.inward_rad))
        poly = [
            pixel(
                (
                    g.entry[0] + a * axis[0] - b * axis[1],
                    g.entry[1] + a * axis[1] + b * axis[0],
                )
            )
            for a, b in rect_points(g.ramp_m, -g.width_m / 2, g.depth_m, g.width_m / 2)
        ]
        ds.append(record(label, poly, poly))
    for label, (px, py) in props:
        h = 0.04 if label == "injured" else 0.02
        poly = [pixel(p) for p in rect_points(px - h, py - 0.02, px + h, py + 0.02)]
        foot = [
            pixel(p) for p in rect_points(px - 0.001, py - 0.01, px + 0.001, py + 0.01)
        ]
        ds.append(record(label, poly, foot))
    # This ideal camera emits full visible instances only. It does not simulate model errors.
    ds = [
        d for d in ds if all(1 <= u <= 638 and 1 <= v <= 478 for u, v in d["outline"])
    ]
    return Scene.from_dict(
        {
            "frame_id": index,
            "captured_ms": 1000 + index * PERIOD_MS,
            "width": 640,
            "height": 480,
            "detections": ds,
        }
    )


def generate(out, team):
    profile = configuration(team)
    cfg = MissionConfig.from_dict(profile["mission"])
    strategy = FieldRehearsal(
        cfg, GroundMap.from_dict(GROUND), RehearsalConfig.from_dict(REHEARSAL)
    )
    props = [(label, world(point, team)) for label, point in PROPS]
    x, y = world((0.85, 1.05), team)
    yaw = 0.0 if team == "red" else math.pi
    out.mkdir(parents=True, exist_ok=False)
    for name, obj in (("ground.json", GROUND), ("rehearse.json", profile)):
        (out / name).write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8")
    left = right = 0.0
    emitted = 0
    with (out / "events.jsonl").open("x", encoding="utf-8") as stream:

        def event(kind, now, **fields):
            stream.write(
                json.dumps(
                    dict(event=kind, now_ms=now, **fields),
                    separators=(",", ":"),
                    allow_nan=False,
                )
                + "\n"
            )

        event(
            "run_profile",
            1000,
            source="synthetic",
            mode="rehearse",
            fixed_world_props=props,
            description="Ideal planar scene and encoder motion, no real hardware or field scores",
        )
        event("connected", 1000, mode="rehearse", source="synthetic")
        event("match_state", 1000, state=2)
        for index in range(DURATION_MS // PERIOD_MS):
            pose = (x, y, yaw)
            scene = render(index, pose, cfg.gates, props)
            stamp = scene.captured_ms
            stopped = (
                max(abs(left), abs(right)) <= 0.003
                and abs((right - left) / TRACK_M) <= 0.06
            )
            if index % 5 == 0:
                event(
                    "feedback",
                    stamp,
                    encoder_ms=stamp,
                    wheels_mm_s=[round(left * 1000), round(right * 1000)],
                )
            strategy.set_wheel_feedback(stopped)
            remaining = DURATION_MS - index * PERIOD_MS
            a = strategy.step(scene, pose, stamp + 5, remaining)
            event(
                "decision",
                stamp + 5,
                scene=scene.as_dict(),
                pose=pose,
                stationary=stopped,
                remaining_ms=remaining,
                intent=asdict(a),
                phase=strategy.phase,
                score=strategy.score,
                minimum_clearance_m=strategy.minimum_clearance_m,
            )
            for visit in strategy.visits[emitted:]:
                event("rehearsal_visit", stamp + 5, visit=visit)
                emitted += 1
            if a.kind == "deliver" or strategy.score != 0:
                raise AssertionError(
                    "unexpected real delivery in a non-contact rehearsal"
                )
            left, right = (
                a.linear_m_s - a.yaw_rad_s * TRACK_M / 2,
                a.linear_m_s + a.yaw_rad_s * TRACK_M / 2,
            )
            dt = PERIOD_MS / 1000
            x += dt * a.linear_m_s * math.cos(yaw)
            y += dt * a.linear_m_s * math.sin(yaw)
            yaw += dt * a.yaw_rad_s
            for name, p in props:
                # Independent ground truth uses the furthest actual corner, despite blind spots.
                span = math.hypot(0.04 if name == "injured" else 0.02, 0.02)
                if math.dist((x, y), p) <= strategy.hull + span:
                    raise AssertionError(
                        "simulated chassis touched a fixed physical prop"
                    )
        event("board_stopped", 1000 + DURATION_MS, reason=5)
        event("end_log", 1000 + DURATION_MS, dropped=0)
    labels = [visit["label"] for visit in strategy.visits]
    if (
        len(labels) != 3
        or labels[0] != "green"
        or set(labels) != {"green", "core", "injured"}
    ):
        raise AssertionError(
            "three distinct supply/medical visits must follow real geometry and wheel intents"
        )
    print(
        json.dumps(
            {
                "source": "synthetic",
                "mode": "rehearse",
                "team": team,
                "duration_ms": DURATION_MS,
                "visits": len(strategy.visits),
                "score": 0,
                "output": str(out),
            }
        )
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--team", choices=("red", "blue"), default="red")
    opts = p.parse_args()
    generate(opts.out, opts.team)
