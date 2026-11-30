"""Read-only dual-board commissioning. Diagnostic errors are retained alongside valid samples."""

import json
import math
import multiprocessing
import platform
import time
from contextlib import ExitStack
from dataclasses import asdict
from itertools import pairwise

from .profiles import _json, _vision


def distribution(values):
    values = sorted(values)

    def percentile(p):
        return values[math.ceil(len(values) * p) - 1] if values else None

    return {
        "n": len(values),
        "p50": percentile(0.5),
        "p95": percentile(0.95),
        "max": percentile(1),
    }


def counter_delta(first, last):
    """Firmware diagnostic counters saturate or wrap; a decrease cannot certify a clean link."""
    keys = ("uart_errors", "bad_frames", "tx_drops")
    return {
        k: getattr(last, k) - getattr(first, k)
        if getattr(last, k) >= getattr(first, k)
        else None
        for k in keys
    }


def read_board(board, count, pause):
    from rescue_cboard import Capability, MatchState

    if type(count) is not int or not 1 <= count <= 500:
        raise ValueError("read_board requires 1–500 samples")
    result = {"samples": [], "errors": []}
    first_host_bad = board.host_rx_bad_frames
    try:
        hello = board.connect()
        result["welcome"] = asdict(hello)
        result["wiring"] = (
            "compact" if board.supports(Capability.COMPACT_TB6612) else "legacy"
        )
        result["guide_pwm"] = board.supports(Capability.GUIDE_PWM)
        if board.supports(Capability.IDENTITY):
            result["identity"] = asdict(board.read_identity())
        if board.profile:
            result["profile"] = asdict(board.profile)
        first = board.read_diagnostics()
        for _ in range(count):
            try:
                sync = board.sync_clock()
                st = board.read_status()
                if st.match_state in (MatchState.RUNNING, MatchState.SETUP):
                    raise RuntimeError(
                        "physical KEY activated during read-only inspection"
                    )
                row = {
                    "board_ms": st.board_ms,
                    "state": int(st.match_state),
                    "faults": int(st.faults),
                    "rtt_ms": sync.round_trip_ms,
                }
                if board.supports(Capability.EXTENDED_CONTROL):
                    fb = board.read_feedback()
                    row.update(
                        left_counts=fb.left_counts,
                        right_counts=fb.right_counts,
                        encoder_age_ms=fb.encoder_age_ms,
                        accel_mg=fb.accel_mg,
                    )
                result["samples"].append(row)
            except (OSError, TimeoutError, ValueError) as exc:
                result["errors"].append(str(exc))
            pause(0.04)
        last = board.read_diagnostics()
        result["board_counter_delta"] = counter_delta(first, last)
        result["board_final_diagnostics"] = asdict(last)
    except Exception as exc:  # noqa: BLE001 - retain vendor/SDK errors in the diagnostic report
        result["errors"].append(f"{type(exc).__name__}: {exc}")
    result["host_rx_bad_frames_delta"] = board.host_rx_bad_frames - first_host_bad
    result["rtt_ms"] = distribution(r["rtt_ms"] for r in result["samples"])
    result["ok"] = (
        len(result["samples"]) == count
        and not result["errors"]
        and result["host_rx_bad_frames_delta"] == 0
        and all(x == 0 for x in result.get("board_counter_delta", {}).values())
        and all(not r["faults"] for r in result["samples"])
    )
    return result


def _camera_probe(tx, config, count):
    try:
        from .perception import open_perception

        with open_perception(config) as cam:
            while count:
                before = time.monotonic_ns() // 1_000_000
                cap = cam.read_image()
                got = time.monotonic_ns() // 1_000_000
                if cap is None:
                    continue
                scene = cam.detect(cap)
                end = time.monotonic_ns() // 1_000_000
                tx.send(
                    {
                        "frame": scene.frame_id,
                        "captured_ms": scene.captured_ms,
                        "inference_done_ms": end,
                        "read_ms": got - before,
                        "inference_ms": end - got,
                        "age_ms": end - scene.captured_ms,
                        "detections": len(scene.detections),
                    }
                )
                count -= 1
    except Exception as exc:  # noqa: BLE001 - retain vendor/SDK errors in the diagnostic report
        tx.send({"error": f"{type(exc).__name__}: {exc}"})
    finally:
        tx.close()


def camera_report(samples, errors, requested, *, lag_ms, max_scene_age_ms):
    """Exposure-to-inference completion on one Maix clock. A read can pass with uncalibrated lag."""
    if type(max_scene_age_ms) is not int or not 1 <= max_scene_age_ms < 150:
        raise ValueError("max_scene_age_ms must be an integer in [1, 149]")
    metrics = {
        name: distribution(row[name] for row in samples)
        for name in ("read_ms", "inference_ms", "age_ms")
    }
    interval = (
        samples[-1]["captured_ms"] - samples[0]["captured_ms"]
        if len(samples) > 1
        else 0
    )
    over = sum(r["age_ms"] > max_scene_age_ms for r in samples)
    monotonic = all(
        b["frame"] > a["frame"] and b["captured_ms"] > a["captured_ms"]
        for a, b in pairwise(samples)
    )
    ok = len(samples) == requested and not errors
    reasons = []
    if not ok:
        reasons.append("incomplete_acquisition")
    if type(lag_ms) is not int or not 0 <= lag_ms <= 1000:
        reasons.append("camera_lag_unmeasured")
    if over:
        reasons.append("over_age_frames")
    if not monotonic or any(row["age_ms"] < 0 for row in samples):
        reasons.append("inconsistent_frame_clock")
    return {
        "ok": ok,
        "errors": errors,
        "fps": (len(samples) - 1) * 1000 / interval if interval > 0 else None,
        "max_scene_age_ms": max_scene_age_ms,
        "over_age_count": over,
        "timing_suitable_for_motion": not reasons,
        "timing_reasons": reasons,
        "samples": samples,
        **metrics,
    }


def run_doctor(args):
    """The camera runs independently while the UART owner records STATUS/SYNC. No actuator API calls."""
    from .perception import validate_vision

    settings = _json(args.profile)
    cfg = _vision(settings, args.profile)
    runtime = settings.get("runtime", {})
    max_age_ms = runtime.get("max_scene_age_ms", 80)
    lease_ms = runtime.get("lease_ms", 120)
    report = {
        "schema": 1,
        "mode": "doctor",
        "host": platform.platform(),
        "requested_samples": args.samples,
        "profile": args.profile.name,
        "camera_lag_ms": cfg.get("camera_lag_ms"),
    }
    args.report.parent.mkdir(parents=True, exist_ok=True)
    if not 2 <= args.samples <= 500 or not 1 <= args.timeout <= 180:
        raise ValueError("use 2–500 samples and a 1–180 second camera timeout")
    with args.report.open("x", encoding="utf-8") as output, ExitStack() as stack:
        if args.only != "uart":
            ctx = multiprocessing.get_context("spawn")
            rx, tx = ctx.Pipe(False)
            stack.callback(rx.close)
            config = validate_vision(cfg, mode="observe")
            worker = ctx.Process(
                target=_camera_probe, args=(tx, config, args.samples), daemon=True
            )
            worker.start()
            tx.close()

            def stop():
                if worker.is_alive():
                    worker.terminate()
                worker.join(1)
                if worker.is_alive():
                    worker.kill()
                    worker.join(1)
                worker.close()

            stack.callback(stop)
            until = time.monotonic() + args.timeout
        if args.only != "camera":
            try:
                from rescue_cboard import CBoard

                with CBoard.open_maix() as board:
                    report["uart"] = read_board(board, args.samples, time.sleep)
            except Exception as exc:  # noqa: BLE001 - retain vendor/SDK errors in the diagnostic report
                report["uart"] = {"ok": False, "errors": [str(exc)]}
        if args.only != "uart":
            samples = []
            errors = []
            while len(samples) < args.samples:
                if rx.poll(max(0, until - time.monotonic())):
                    try:
                        row = rx.recv()
                    except EOFError:
                        break
                    if "error" in row:
                        errors.append(row["error"])
                        break
                    if row["inference_done_ms"] > until * 1000:
                        errors.append(
                            "camera deadline elapsed before inference finished"
                        )
                        break
                    samples.append(row)
                else:
                    errors.append("camera deadline elapsed")
                    break
            report["camera"] = camera_report(
                samples,
                errors,
                args.samples,
                lag_ms=cfg.get("camera_lag_ms"),
                max_scene_age_ms=max_age_ms,
            )
        report["ok"] = all(report[k]["ok"] for k in ("camera", "uart") if k in report)
        # These are sampled timing checks. Electrical waveforms and future load remain independent.
        report["combined_motion_timing_ok"] = None
        if "uart" in report and "camera" in report:
            cam, uart = report["camera"], report["uart"]
            rtt = uart.get("rtt_ms", {}).get("max")
            peak_age = cam["age_ms"]["max"]
            report["combined_motion_timing_ok"] = (
                uart["ok"]
                and cam["timing_suitable_for_motion"]
                and rtt is not None
                and peak_age is not None
                and peak_age + rtt + 4 < min(lease_ms, max_age_ms)
            )
        json.dump(report, output, ensure_ascii=False, indent=2)
    print(
        json.dumps(
            {
                "ok": report["ok"],
                "combined_motion_timing_ok": report["combined_motion_timing_ok"],
                "report": str(args.report),
            },
            ensure_ascii=False,
        )
    )
    if not report["ok"]:
        raise SystemExit(1)
