"""Command-line entry point for the MaixCAM2 app. Hardware is opened only by explicit live commands."""

import argparse
import json
import math
import time
from dataclasses import asdict
from functools import partial
from pathlib import Path

from .bench import BenchAlign
from .profiles import _match_parts, _vision
from .replay import replay


def profile_hash(path):
    from hashlib import sha256

    return sha256(path.read_bytes()).hexdigest()


def _json(path):
    return json.loads(Path(path).read_text(encoding="utf8"))


def _print(obj):
    print(json.dumps(obj, ensure_ascii=False, allow_nan=False, default=str))


def calibrate(args):
    from .survey import fit_and_report

    result = fit_and_report(
        args.points, args.output, report_dir=args.report_dir, image_path=args.image
    )
    _print(
        {
            "independent_max_mm": result["check_max_mm"],
            "independent_rms_mm": result["check_rms_mm"],
            "regions": result["regions"],
        }
    )


def preflight(args):
    from rescue_cboard import Capability, CBoard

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
    from .perception import validate_vision

    cfg = validate_vision(cfg, mode=args.cmd) or cfg
    # A new directory preserves originals, masks and an unambiguous session split.
    dest = args.output
    dest.mkdir(parents=True, exist_ok=False)
    (dest / "session.json").write_text(
        json.dumps(
            {
                "mode": args.cmd,
                "vision": cfg,
                "profile_sha256": profile_hash(profile),
                "camera_lag_measured": _json(profile)["vision"].get("camera_lag_ms")
                is not None,
            },
            indent=2,
        )
        + "\n",
        encoding="utf8",
    )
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


def check_profile(args):
    settings = _json(args.profile)
    vision = _vision(settings, args.profile)
    mission, cfg, options = _match_parts(
        settings, args.profile, vision, settings.get("mode", "match")
    )
    _print(
        {
            "mode": settings.get("mode", "match"),
            "expected_board_profile_sha256": cfg.expected_profile_sha256,
            "mount_id": vision.get("mount_id"),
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

    from .perception import open_perception, validate_vision
    from .runtime import RuntimeConfig, VisionWorker, run_match

    s = _json(args.profile)
    v = _vision(s, args.profile)
    options = {}
    if args.cmd in ("match", "rehearse"):
        mission, cfg, options = _match_parts(s, args.profile, v, args.cmd)
    else:
        validate_vision(v, mode="align")
        if s.get("mode") not in (None, "align"):
            raise ValueError("align requires a raised-wheel alignment profile")
        if not 20 < args.track_mm < 400:
            raise ValueError("enter measured wheel track in mm")
        mission = BenchAlign(**s.get("align", {}))
        cfg = RuntimeConfig(
            track_m=args.track_mm / 1000,
            push_extent_permille=1,
            push_stage_timeout_ms=1000,
            drive_only=True,
        )
    from .evidence import FrameEvidence
    from .journal import DecisionJournal

    evidence_size = (
        (v["width"], v["height"]) if args.cmd in ("rehearse", "match") else None
    )

    with (
        DecisionJournal(args.log) as journal,
        VisionWorker(
            partial(open_perception, v, mode=args.cmd), evidence_size=evidence_size
        ) as worker,
        FrameEvidence(args.log, journal.write, worker.raw_frames) as evidence,
        CBoard.open_maix() as board,
    ):
        journal.write(
            {
                "event": "run_profile",
                "source": "board",
                "mode": args.cmd,
                "profile_sha256": profile_hash(args.profile),
                "ground_sha256": profile_hash(args.profile.parent / s["ground"])
                if "ground" in s
                else None,
            }
        )
        end = run_match(
            board,
            mission,
            worker,
            cfg,
            should_exit=app.need_exit,
            log=evidence.record,
            **options,
        )
    _print(
        {
            "end": end,
            "score": mission.score,
            "visits": len(getattr(mission, "visits", [])),
            "trace": str(args.log),
        }
    )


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
    a.add_argument("--report-dir", type=Path)
    a.add_argument("--image", type=Path)
    a.set_defaults(fn=calibrate)
    from .diagnostics import run_doctor
    from .round_report import write_report
    from .survey import point_editor, prepare_field

    a = sub.add_parser(
        "doctor", help="collect a read-only camera/UART commissioning report"
    )
    a.add_argument("profile", type=Path)
    a.add_argument("--report", required=True, type=Path)
    a.add_argument("--only", choices=("camera", "uart", "both"), default="both")
    a.add_argument("--samples", type=int, default=40)
    a.add_argument("--timeout", type=float, default=30)
    a.set_defaults(fn=run_doctor)
    a = sub.add_parser(
        "bench-wheels", help="signed KEY-gated pulses with wheels raised"
    )
    a.add_argument(
        "--case",
        choices=(
            "all",
            "left-forward",
            "left-reverse",
            "right-forward",
            "right-reverse",
        ),
        default="all",
    )
    a.add_argument("--speed-mm-s", type=int, default=50)
    a.add_argument("--pulse-ms", type=int, default=160)
    a.add_argument("--wiring", choices=("legacy", "compact"), default="legacy")
    a.add_argument("--log", required=True, type=Path)

    def launch_wheel_bench(args):
        from .wheel_bench import bench_wheels

        bench_wheels(args)

    a.set_defaults(fn=launch_wheel_bench)
    from .guide_bench import bench_guide

    a = sub.add_parser("bench-guide", help="test PA9 SPT5425LV after a long physical KEY press")
    a.add_argument("--pulse-us", required=True, type=int)
    a.add_argument("--duration-ms", type=int, default=700)
    a.set_defaults(fn=bench_guide)
    a = sub.add_parser("ground-pick", help="generate an offline click-to-survey editor")
    a.add_argument("image", type=Path)
    a.add_argument("output", type=Path)
    a.set_defaults(fn=point_editor)
    a = sub.add_parser(
        "prepare-field", help="bind measurements to ground map, board profile and model"
    )
    a.add_argument("measurements", type=Path)
    for key in ("ground", "board", "model", "output"):
        a.add_argument("--" + key, required=True, type=Path)
    a.set_defaults(fn=prepare_field)
    a = sub.add_parser("report", help="summarize full rounds to Markdown and JSON")
    a.add_argument("logs", nargs="+", type=Path)
    a.add_argument("--referee", type=Path)
    a.add_argument("--output", required=True, type=Path)
    a.set_defaults(fn=write_report)
    a = sub.add_parser(
        "check-profile",
        help="check measured match configuration and model files offline",
    )
    a.add_argument("profile", type=Path)
    a.set_defaults(fn=check_profile)
    for cmd in ("align", "rehearse", "match"):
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
