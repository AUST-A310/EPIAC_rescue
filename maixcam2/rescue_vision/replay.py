"""Replay observed decisions with their original pose, timing, mode and feedback."""

import json
from dataclasses import asdict
from hashlib import sha256

from .profiles import _json, _mission
from .types import Scene


def _print(obj):
    print(json.dumps(obj, ensure_ascii=False, allow_nan=False))


def replay(args):
    s = _json(args.profile)
    mode = s.get("mode", "match")
    mission = _mission(s, args.profile, mode)
    recorded_visits = []
    lane = None
    if s.get("start_lane") is not None:
        from .start_lane import StartLane

        lane = StartLane(s["runtime"]["start_pose"], **s["start_lane"])
    count = 0
    disagreements = 0
    compared = 0
    dropped = 0
    from_runtime = False
    ended = False
    source_files = {}
    with args.trace.open(encoding="utf8") as f:
        for line in f:
            row = json.loads(line)
            event = row.get("event")
            if ended:
                raise ValueError("unexpected data after the journal footer")
            from_runtime |= "session" in row or event == "connected"
            if event == "run_profile":
                for name, path in (
                    ("profile_sha256", args.profile),
                    ("ground_sha256", args.profile.parent / s["ground"]),
                ):
                    if row.get(name) is not None:
                        source_files[name] = (
                            sha256(path.read_bytes()).hexdigest() == row[name]
                        )
                if args.compare and not all(source_files.values()):
                    raise ValueError(
                        "replay requires the field profile and ground map deployed for this run"
                    )
            if event == "connected" and row.get("mode", mode) != mode:
                raise ValueError("trace and configuration use different modes")
            if event == "rehearsal_visit":
                recorded_visits.append(row["visit"])
            if event == "end_log":
                ended = True
                dropped += row["dropped"]
            elif event == "delivery_finished":
                if mode == "rehearse":
                    raise ValueError("actuator completion in a no-contact rehearsal")
                mission.delivery_finished()
            elif event == "relocated":
                mission.relocated()
                if lane:
                    lane.cancel()
            elif event == "start_lane_finished" and lane:
                lane.cancel()
            elif event in ("decision", "start_lane_decision"):
                scene = Scene.from_dict(row["scene"])
                if (scene.width, scene.height) != (
                    s["vision"]["width"],
                    s["vision"]["height"],
                ):
                    raise ValueError("replay image dimensions differ from calibration")
                inputs = scene, tuple(row["pose"]), row["now_ms"], row["remaining_ms"]
                if event == "start_lane_decision":
                    if lane is None or not lane.active:
                        raise ValueError(
                            "missing or inconsistent start lane replay configuration"
                        )
                    decision = lane.step(*inputs, row["tilt_deg"])
                    if decision is None:
                        raise ValueError(
                            "start lane replay completed earlier than the trace"
                        )
                else:
                    if mode == "rehearse":
                        if type(row.get("stationary")) is not bool:
                            raise ValueError(
                                "rehearsal decision is missing measured wheel feedback"
                            )
                        mission.set_wheel_feedback(row["stationary"])
                    decision = mission.step(*inputs)
                intent = asdict(decision)
                count += 1
                expected = row.get("intent")
                if expected is not None:
                    compared += 1
                    disagreements += int(intent != expected)
                if args.decisions:
                    _print(
                        {
                            "frame": scene.frame_id,
                            "intent": intent,
                            "phase": str(mission.phase),
                        }
                    )
    visits = getattr(mission, "visits", [])
    if mode == "rehearse" and json.loads(json.dumps(visits)) != recorded_visits:
        disagreements += 1
    if not count:
        raise ValueError(
            "no decisions in trace; use a match decision log, not raw camera captures"
        )
    _print(
        {
            "decisions": count,
            "compared": compared,
            "dropped": dropped,
            "changed_decisions": disagreements,
            "source_files_match": source_files,
            "score": mission.score,
            "visits": len(visits),
            "phase": str(mission.phase),
        }
    )
    if args.compare and (
        disagreements or not compared or dropped or (from_runtime and not ended)
    ):
        raise ValueError(
            "comparison requires expected decisions, matching outputs and a complete runtime journal"
        )
