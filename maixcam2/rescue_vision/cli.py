"""Command-line entry point for the MaixCAM2 app. Hardware is opened only by explicit live commands."""

import argparse
from dataclasses import asdict
from functools import partial
import json
import math
from pathlib import Path
import time

from .bench import BenchAlign
from .geometry import GroundMap, fit_ground
from .types import Scene


def _json(path):
    return json.loads(Path(path).read_text(encoding="utf8"))


def _print(obj):
    print(json.dumps(obj, ensure_ascii=False, allow_nan=False, default=str))


def _vision(settings, profile):
    cfg = dict(settings["vision"])
    if cfg.get("model"):
        cfg["model"] = str((profile.parent / cfg["model"]).resolve())
    return cfg


def _mission(settings, profile):
    from .mission import Mission, MissionConfig

    ground = GroundMap.from_dict(_json(profile.parent / settings["ground"]))
    max_err = settings["max_projection_error_m"]
    if (
        not math.isfinite(max_err)
        or not 0 < max_err
        or ground.validation_max_error_m > max_err
    ):
        raise ValueError("ground map failed the configured held-out error limit")
    size = settings["vision"]["width"], settings["vision"]["height"]
    if size != ground.image_size:
        raise ValueError("calibration resolution differs from source image")
    return Mission(MissionConfig.from_dict(settings["mission"]), ground)


def _runtime_settings(s):
    from .runtime import RuntimeConfig

    vals = dict(s["runtime"])
    if any(
        vals.get(k) is None
        for k in (
            "track_m",
            "push_extent_permille",
            "push_stage_timeout_ms",
            "start_pose",
            "level_gravity_mg",
        )
    ):
        raise ValueError(
            "complete the measured runtime settings and selected start pose first"
        )
    if vals.get("drive_only"):
        raise ValueError("use align for raised-wheel commissioning")
    return RuntimeConfig(**vals)


def calibrate(args):
    model = fit_ground(_json(args.points))
    with args.output.open("x", encoding="utf8") as f:
        json.dump(model.as_dict(), f, ensure_ascii=False, indent=2)
    _print(
        {
            "independent_max_mm": 1000 * model.validation_max_error_m,
            "independent_rms_mm": 1000 * model.validation_rms_m,
        }
    )


def preflight(args):
    from rescue_cboard import CBoard, Capability

    with CBoard.open_maix() as board:
        info = board.connect()
        _print({"welcome": asdict(info), "status": asdict(board.read_status())})
        if board.supports(Capability.EXTENDED_CONTROL):
            _print(
                {
                    "profile": asdict(board.profile),
                    "feedback": asdict(board.read_feedback()),
                }
            )


def camera_session(args):
    from maix import app
    from .perception import open_perception, paint_overlay

    profile = args.profile
    cfg = _vision(_json(profile), profile)
    recording = args.cmd == "capture"
    if recording:
        cfg.update(backend="lab", lab_thresholds={})
        cfg.pop("model", None)
    # A new directory preserves originals, masks and an unambiguous session split.
    dest = args.output
    dest.mkdir(parents=True, exist_ok=False)
    if recording:
        (dest / "images").mkdir()
        (dest / "labels").mkdir()
    elif args.save_overlays:
        (dest / "overlays").mkdir()
    screen = None
    if args.display:
        from maix import display, image

        screen = display.Display()
    saved = 0
    with (
        open_perception(cfg) as live,
        (dest / "frames.jsonl").open("x", encoding="utf8") as journal,
    ):
        last = -math.inf
        last_frame = time.monotonic()
        while saved < args.count and not app.need_exit():
            cap = live.read_image()
            if cap is None:
                if time.monotonic() - last_frame > 3:
                    raise TimeoutError("camera has not returned an image for 3 seconds")
                continue
            last_frame = time.monotonic()
            if recording:
                if screen:
                    screen.show(cap.image)
                if cap.captured_ms - last < args.interval_ms:
                    continue
                name = f"{cap.frame_id:08}.jpg"
                cap.save_jpeg(dest / "images" / name)
                row = {
                    "frame_id": cap.frame_id,
                    "captured_ms": cap.captured_ms,
                    "file": "images/" + name,
                }
            else:
                scene = live.detect(cap)
                row = scene.as_dict()
                if screen or args.save_overlays:
                    overlay = paint_overlay(cap.rgb(), scene.detections)
                    if screen:
                        screen.show(image.cv2image(overlay, bgr=False))
                    if args.save_overlays:
                        import cv2

                        if not cv2.imwrite(
                            str(dest / "overlays" / f"{cap.frame_id:08}.jpg"),
                            cv2.cvtColor(overlay, cv2.COLOR_RGB2BGR),
                        ):
                            raise OSError("failed to save overlay")
            journal.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
            last = cap.captured_ms
            saved += 1
    _print({"saved": saved, "directory": str(dest)})


def replay(args):
    s = _json(args.profile)
    mission = _mission(s, args.profile)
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
    with args.trace.open(encoding="utf8") as f:
        for line in f:
            row = json.loads(line)
            event = row.get("event")
            if ended:
                raise ValueError("unexpected data after the journal footer")
            from_runtime |= "session" in row or event == "connected"
            if event == "end_log":
                ended = True
                dropped += row["dropped"]
            elif event == "delivery_finished":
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
            "score": mission.score,
            "phase": str(mission.phase),
        }
    )
    if args.compare and (
        disagreements or not compared or dropped or (from_runtime and not ended)
    ):
        raise ValueError(
            "comparison requires expected decisions, matching outputs and a complete runtime journal"
        )


def _match_parts(settings, profile, vision):
    """Validate a full match configuration without opening the camera, NPU or UART."""
    from .ax_segment import read_mud

    required = {
        "vision": ("camera_lag_ms", "model"),
        "mission": (
            "team",
            "field_bounds",
            "robot_radius_m",
            "contact_m",
            "delivery_reach_m",
        ),
        "runtime": (
            "track_m",
            "start_pose",
            "level_gravity_mg",
            "push_extent_permille",
            "push_stage_timeout_ms",
        ),
    }
    missing = [
        f"{group}.{key}"
        for group, keys in required.items()
        for key in keys
        if settings.get(group, {}).get(key) is None
    ]
    gates = settings.get("mission", {}).get("gates", {})
    for name in ("red_supply", "red_medical", "blue_supply", "blue_medical"):
        for key in ("entry", "inward_rad", "width_m", "depth_m", "ramp_m"):
            if not isinstance(gates.get(name), dict) or gates[name].get(key) is None:
                missing.append(f"mission.gates.{name}.{key}")
    if missing:
        raise ValueError("fill measured settings: " + ", ".join(missing))
    if (
        vision["backend"] != "yolo11_seg"
        or type(vision["camera_lag_ms"]) is not int
        or vision["camera_lag_ms"] < 0
    ):
        raise ValueError(
            "match requires an AX segmentation model and measured nonnegative input lag in ms"
        )
    read_mud(vision["model"])
    mission = _mission(settings, profile)
    cfg = _runtime_settings(settings)
    x, y, _ = cfg.start_pose
    xmin, ymin, xmax, ymax = mission.cfg.field_bounds
    if not (xmin < x < xmax and ymin < y < ymax):
        raise ValueError("drawn starting pose is outside the surveyed playing field")
    options = {}
    if settings.get("localization") is not None:
        from .localizer import LandmarkLocalizer

        options["localizer"] = LandmarkLocalizer.from_dict(
            settings["localization"], mission.project
        )
    if settings.get("start_lane") is not None:
        from .start_lane import StartLane

        options["start_lane"] = StartLane(cfg.start_pose, **settings["start_lane"])
    return mission, cfg, options


def check_profile(args):
    settings = _json(args.profile)
    vision = _vision(settings, args.profile)
    mission, cfg, options = _match_parts(settings, args.profile, vision)
    _print(
        {
            "team": mission.cfg.team,
            "start_pose": cfg.start_pose,
            "wheel_track_m": cfg.track_m,
            "ground_max_error_mm": 1000 * mission.project.validation_max_error_m,
            "model": vision["model"],
            "camera_lag_ms": vision["camera_lag_ms"],
            "start_lane": "start_lane" in options,
            "landmark_localization": "localizer" in options,
        }
    )


def live_run(args):
    from maix import app
    from rescue_cboard import CBoard
    from .perception import open_perception
    from .runtime import RuntimeConfig, VisionWorker, run_match

    s = _json(args.profile)
    v = _vision(s, args.profile)
    options = {}
    if args.cmd == "match":
        mission, cfg, options = _match_parts(s, args.profile, v)
    else:
        if not 20 < args.track_mm < 400:
            raise ValueError("enter measured wheel track in mm")
        mission = BenchAlign(**s.get("align", {}))
        cfg = RuntimeConfig(
            track_m=args.track_mm / 1000,
            push_extent_permille=1,
            push_stage_timeout_ms=1000,
            drive_only=True,
        )
    from .journal import DecisionJournal

    with (
        DecisionJournal(args.log) as journal,
        VisionWorker(partial(open_perception, v)) as worker,
        CBoard.open_maix() as board,
    ):
        end = run_match(
            board,
            mission,
            worker,
            cfg,
            should_exit=app.need_exit,
            log=journal.write,
            **options,
        )
    _print({"end": end, "score": mission.score, "trace": str(args.log)})


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser(
        "probe", help="establish a pre-match read-only UART session"
    ).set_defaults(fn=preflight)
    for cmd in ("capture", "observe"):
        a = sub.add_parser(cmd)
        a.add_argument("profile", type=Path)
        a.add_argument("output", type=Path)
        a.add_argument("--count", type=int, default=100)
        a.add_argument("--display", action="store_true")
        if cmd == "capture":
            a.add_argument("--interval-ms", type=int, default=250)
        else:
            a.add_argument("--save-overlays", action="store_true")
        a.set_defaults(fn=camera_session)
    a = sub.add_parser("calibrate")
    a.add_argument("points", type=Path)
    a.add_argument("output", type=Path)
    a.set_defaults(fn=calibrate)
    a = sub.add_parser(
        "check-profile",
        help="check measured match configuration and model files offline",
    )
    a.add_argument("profile", type=Path)
    a.set_defaults(fn=check_profile)
    for cmd in ("align", "match"):
        a = sub.add_parser(cmd)
        a.add_argument("profile", type=Path)
        a.add_argument("--log", type=Path, required=True)
        if cmd == "align":
            a.add_argument("--track-mm", type=float, required=True)
        a.set_defaults(fn=live_run)
    a = sub.add_parser("replay")
    a.add_argument("profile", type=Path)
    a.add_argument("trace", type=Path)
    a.add_argument("--compare", action="store_true")
    a.add_argument("--decisions", action="store_true")
    a.set_defaults(fn=replay)
    args = p.parse_args(argv)
    if getattr(args, "count", 1) <= 0 or getattr(args, "interval_ms", 0) < 0:
        p.error("count must be positive and interval nonnegative")
    return args.fn(args)
