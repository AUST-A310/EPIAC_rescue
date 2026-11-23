"""Generate a small, deterministic, synthetic field sequence. No camera, UART or robot access."""

import argparse
import json
import math
from pathlib import Path


def rect_points(x0, y0, x1, y1):
    return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))


IMAGE = (640, 480)
GROUND = {
    "image_size": IMAGE,
    "domain": rect_points(0, 0, 640, 480),
    "matrix": [[0, -1 / 400, 460 / 400], [-1 / 400, 0, 320 / 400], [0, 0, 1]],
    "inverse": [[0, -400, 320], [-400, 0, 460], [0, 0, 1]],
    "validation_max_error_m": 0,
    "validation_rms_m": 0,
}
MISSION = {
    "team": "red",
    "field_bounds": [0, 0, 3, 3],
    "search_waypoints": [[1.16, 1.45], [1.17, 1.8]],
    "robot_radius_m": 0.10,
    "contact_m": 0.13,
    "delivery_reach_m": 0.145,
    "gates": {},
}
for name, x, y, inward in (
    ("red_supply", 1.40, 1.45, 0),
    ("red_medical", 1.40, 1.79, 0),
    ("blue_supply", 2.80, 2.55, math.pi),
    ("blue_medical", 2.80, 2.21, math.pi),
):
    MISSION["gates"][name] = {
        "entry": [x, y],
        "inward_rad": inward,
        "width_m": 0.32,
        "depth_m": 0.32,
        "ramp_m": 0.025,
    }


def detection(name, xy, pose, width=0.040, precise=True):
    def project(p):
        dx, dy = p[0] - pose[0], p[1] - pose[1]
        bx = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
        by = -dx * math.sin(pose[2]) + dy * math.cos(pose[2])
        return (320 - 400 * by, 460 - 400 * bx)

    if name in ("red_supply", "red_medical"):
        wx, wy = xy
        outline = tuple(
            project(p) for p in rect_points(wx + 0.025, wy - 0.16, wx + 0.32, wy + 0.16)
        )
        foot = outline
    else:
        wx, wy = xy
        outline = tuple(
            project(p)
            for p in rect_points(
                wx - width / 2, wy - width / 2, wx + width / 2, wy + width / 2
            )
        )
        foot = tuple(
            project(p)
            for p in rect_points(wx - 0.001, wy - 0.01, wx + 0.001, wy + 0.01)
        )
    return {
        "label": name,
        "confidence": 0.98,
        "outline": outline,
        "foot": foot,
        "precise": precise,
    }


def frame(index, pose, items=(), *, zone=True, occluded=False):
    ring = rect_points(2, 2, 637, 477)
    ds = [
        {
            "label": "free",
            "confidence": 0.99,
            "outline": ring,
            "foot": ring,
            "precise": True,
        }
    ]
    if zone:
        ds.append(detection("red_supply", (1.40, 1.45), pose, precise=not occluded))
    ds.extend(detection(name, pos, pose) for name, pos in items)
    return {
        "frame_id": index,
        "captured_ms": 1000 + 40 * index,
        "width": IMAGE[0],
        "height": IMAGE[1],
        "detections": ds,
    }


def events():
    i = 0

    def event(pose, items=(), **kw):
        nonlocal i
        scene = frame(i, pose, items, **kw)
        i += 1
        row = {
            "event": "decision",
            "scene": scene,
            "pose": pose,
            "now_ms": scene["captured_ms"] + 8,
            "remaining_ms": 178000 - 40 * i,
        }
        # Independent expected outputs at decisive frames, intentionally not obtained from Mission.
        checkpoints = {
            0: ("drive", 0.08, "search via measured field waypoint"),
            3: ("hold", 0.0, "single push line acquired"),
            5: ("hold", 0.0, "another instance in single-item push path"),
            6: ("drive", 0.06, "push single object on observed ground"),
            97: ("drive", 0.06, "push single object on observed ground"),
            113: ("deliver", 0.0, "single object at validated correct gate"),
            124: ("hold", 0.0, "verify full object after release on fresh frames"),
            126: ("hold", 0.0, "visual delivery confirmed"),
        }
        if scene["frame_id"] in checkpoints:
            kind, speed, reason = checkpoints[scene["frame_id"]]
            row["intent"] = {
                "kind": kind,
                "linear_m_s": speed,
                "yaw_rad_s": 0.0,
                "reason": reason,
            }
        return row

    # First inspect an empty approach. The scripted encoder trajectory simulates
    # a base behind one green object and a second briefly occupied push corridor.
    yield event((0.9, 1.45, 0))
    body = (0.97, 1.45, 0)
    for _ in range(4):
        yield event(body, [("green", (1.10, 1.45))])
    yield event(body, [("green", (1.10, 1.45)), ("hazard", (1.15, 1.45))])
    # 60 mm/s at 25 FPS. Halt before the surveyed slope toe.
    for n in range(1, 114):
        x = min(1.3592, 1.10 + n * 0.0024)
        yield event((x - 0.13, 1.45, 0), [("green", (x, 1.45))])
    body = (1.3592 - 0.13, 1.45, 0)
    for x in (1.382, 1.404, 1.434, 1.463, 1.49):
        yield event(body, [("green", (x, 1.45))], occluded=x > 1.434)
    yield {"event": "delivery_finished"}
    for _ in range(4):
        yield event(body, [("green", (1.49, 1.45))], occluded=True)


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("out", type=Path)
    path = args.parse_args().out
    path.mkdir(parents=True, exist_ok=False)
    files = {
        "ground.json": GROUND,
        "replay.json": {
            "vision": {"width": 640, "height": 480},
            "ground": "ground.json",
            "max_projection_error_m": 0.012,
            "mission": MISSION,
        },
    }
    for name, obj in files.items():
        (path / name).write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8")
    with (path / "events.jsonl").open("w", encoding="utf-8") as f:
        for row in events():
            f.write(json.dumps(row, separators=(",", ":")) + "\n")


if __name__ == "__main__":
    main()
