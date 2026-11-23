"""Summarize independent 180 s runs. Rehearsal visits and referee-confirmed points stay separate."""

import json
import math
import os
import tempfile
from hashlib import sha256
from pathlib import Path
from urllib.parse import quote

from .evidence import evidence_dir, image_name
from .inspect_log import _describe, inspect

# The production writer samples actual wheel feedback at 5 Hz. A long gap breaks a stationary run.
MAX_GAP_MS = 400


def _raw_endpoint(path, frame, stamp, receipts, source):
    if type(frame) is not int or type(stamp) is not int:
        return {"status": "frame_identity_missing"}
    key = (frame, stamp)
    result = {"frame_id": frame, "captured_ms": stamp}
    if source == "synthetic":
        return dict(result, status="synthetic_no_camera")
    receipt = receipts.get(key)
    if not receipt:
        return dict(result, status="no_receipt")
    if receipt.get("status") != "saved":
        return dict(result, status=receipt.get("status", "no_receipt"))
    directory = evidence_dir(path)
    image = directory / image_name(frame, stamp)
    if directory.is_symlink() or image.is_symlink() or not image.is_file():
        return dict(result, status="file_missing")
    try:
        payload = image.read_bytes()
    except OSError:
        return dict(result, status="file_unreadable")
    if not payload.startswith(b"\x89PNG\r\n\x1a\n") or sha256(
        payload
    ).hexdigest() != receipt.get("sha256"):
        return dict(result, status="file_mismatch")
    return dict(
        result, status="saved", path=str(image.resolve()), sha256=receipt["sha256"]
    )


def summarize(path, referee=None):
    with path.open("rb") as f:
        telemetry = inspect(f)
    start = last_encoder = last_host = stationary_since = last_score_at = None
    mode = "unknown"
    source = "unmarked"
    score = 0
    unknown_ms = longest_ms = 0
    stop_reason = stop_ms = None
    steps = []
    visits = []
    first_green = None
    phases = []
    receipts = {}
    with path.open(encoding="utf8", errors="replace") as f:
        for line in f:
            try:
                row = json.loads(line)
            except (ValueError, UnicodeError):
                continue
            if not isinstance(row, dict):
                continue
            event = row.get("event")
            now = row.get("now_ms")
            if event == "frame_evidence":
                key = (row.get("frame_id"), row.get("captured_ms"))
                if all(type(n) is int for n in key) and (
                    key not in receipts or receipts[key].get("status") != "saved"
                ):
                    receipts[key] = row
            if event in ("connected", "run_profile"):
                mode = row.get("mode", mode)
                source = row.get("source", source)
            if event == "match_state" and row.get("state") == 2 and start is None:
                start = now
            if event in ("stop", "board_stopped"):
                stop_reason = row.get("reason")
                stop_ms = now
            if start is None or not isinstance(now, int) or now < start:
                continue
            if event in ("decision", "start_lane_decision"):
                phase = row.get("phase")
                if phase and (not phases or phases[-1]["phase"] != phase):
                    phases.append(
                        {
                            "phase": phase,
                            "at_ms": now - start,
                            "frame": row.get("scene", {}).get("frame_id"),
                            "captured_ms": row.get("scene", {}).get("captured_ms"),
                        }
                    )
                current = row.get("score")
                if mode == "match" and type(current) is int and current > score:
                    if score == 0 and current == 5:
                        first_green = now - start
                    steps.append(
                        {
                            "points": current - score,
                            "at_ms": now - start,
                            "cycle_ms": now - (last_score_at or start),
                        }
                    )
                    score = current
                    last_score_at = now
            if event == "rehearsal_visit":
                visits.append({"at_ms": now - start, "visit": row.get("visit")})
            if event == "feedback":
                encoder = row.get("encoder_ms")
                wheels = row.get("wheels_mm_s")
                if not (
                    type(encoder) is int
                    and isinstance(wheels, list)
                    and len(wheels) == 2
                    and all(type(v) is int for v in wheels)
                ):
                    stationary_since = None
                    continue
                if encoder == last_encoder:
                    continue
                if last_host is not None:
                    gap = now - last_host
                    if gap > MAX_GAP_MS or gap < 0:
                        unknown_ms += max(0, gap)
                        stationary_since = None
                last_host, last_encoder = now, encoder
                if max(map(abs, wheels)) <= 3:
                    if stationary_since is None:
                        stationary_since = now
                    longest_ms = max(longest_ms, now - stationary_since)
                else:
                    stationary_since = None
    for entry in visits:
        visit = entry["visit"] if isinstance(entry["visit"], dict) else {}
        entry["raw_evidence"] = {
            end: _raw_endpoint(
                path,
                visit.get(end + "_frame_id"),
                visit.get(end + "_ms"),
                receipts,
                source,
            )
            for end in ("item", "gate")
        }
    for entry in phases:
        entry["raw_evidence"] = _raw_endpoint(
            path, entry["frame"], entry["captured_ms"], receipts, source
        )
    integrity = telemetry["journal"]
    complete = bool(
        integrity["has_final_footer"]
        and integrity["writer_dropped"] == 0
        and not integrity["invalid_lines"]
    )
    return {
        "file": path.name,
        "source": source,
        "mode": mode,
        "started": start is not None,
        "observed_first_green_ms": first_green,
        "estimated_points": score if mode == "match" else 0,
        "referee_points": referee,
        "visits": visits,
        "deliveries": steps,
        "phase_changes": phases,
        "longest_observed_stationary_ms": longest_ms
        if last_encoder is not None
        else None,
        "missing_inter_sample_ms": unknown_ms,
        "stop_reason": stop_reason,
        "running_ms": stop_ms - start
        if type(start) is int and type(stop_ms) is int and stop_ms >= start
        else None,
        "complete_trace": complete,
        "telemetry": telemetry,
    }


def aggregate(rounds):
    eligible = [
        r
        for r in rounds
        if r["mode"] == "match" and r["started"] and r["source"] == "board"
    ]
    successes = [
        r["observed_first_green_ms"]
        for r in eligible
        if r["complete_trace"] and r["observed_first_green_ms"] is not None
    ]
    pts = sorted(
        r["referee_points"] for r in eligible if r["referee_points"] is not None
    )
    return {
        "started_live_matches": len(eligible),
        "confirmed_first_greens_in_complete_traces": len(successes),
        "first_green_success_ms": _describe(successes),
        "incomplete_traces": sum(not r["complete_trace"] for r in eligible),
        "referee_scored_matches": len(pts),
        "referee_mean": sum(pts) / len(pts) if pts else None,
        "referee_p10": pts[math.ceil(0.10 * len(pts)) - 1] if pts else None,
    }


def write_report(args):
    if len({p.name for p in args.logs}) != len(args.logs):
        raise ValueError("log basenames must be unique")
    referee = json.loads(args.referee.read_text()) if args.referee else {}
    if (
        not isinstance(referee, dict)
        or set(referee) - {p.name for p in args.logs}
        or any(type(v) is not int for v in referee.values())
    ):
        raise ValueError(
            "referee JSON maps an input log basename to an integer official score"
        )
    rounds = [summarize(p, referee.get(p.name)) for p in args.logs]
    for row in rounds:
        if row["referee_points"] is not None and (
            row["mode"] != "match" or row["source"] != "board" or not row["started"]
        ):
            raise ValueError(
                f"referee score requires a started physical match: {row['file']}"
            )
    totals = aggregate(rounds)
    dest = args.output
    if dest.exists():
        raise FileExistsError(dest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dest.parent) as t:
        d = Path(t) / "report"
        d.mkdir()
        (d / "rounds.json").write_text(
            json.dumps(
                {"rounds": rounds, "aggregate": totals}, ensure_ascii=False, indent=2
            )
            + "\n"
        )
        lines = [
            "# 实车运行复盘",
            "",
            "|记录|模式|完整日志|访问|估分|裁判分|首绿用时（秒）|最长观测停轮（秒）|运行（秒）|停车原因|",
            "|---|---|---|---:|---:|---:|---:|---:|---:|---|",
        ]

        def seconds(ms):
            return "—" if ms is None else f"{ms / 1000:.2f}"

        for r in rounds:
            name = r["file"].replace("|", "\\|")
            why = r["stop_reason"]
            if type(why) is int:
                from rescue_cboard.telemetry import StopReason

                try:
                    why = StopReason(why).name
                except ValueError:
                    why = str(why)
            lines.append(
                f"|{name}|{r['mode']}|{'是' if r['complete_trace'] else '缺失'}|{len(r['visits'])}|{r['estimated_points']}|{r['referee_points'] if r['referee_points'] is not None else '—'}|{seconds(r['observed_first_green_ms'])}|{seconds(r['longest_observed_stationary_ms'])}|{seconds(r['running_ms'])}|{why or '—'}|"
            )
        if any(r["visits"] for r in rounds):
            lines += [
                "",
                "### 双端原始帧",
                "",
                "| 记录 | 目标 | 物块端 | 区域端 |",
                "|---|---|---|---|",
            ]

            def describe(raw):
                label = f"{raw.get('frame_id', '?')} · {raw['status']}"
                if raw["status"] == "saved":
                    relative = quote(os.path.relpath(raw["path"], dest))
                    return f"[{label}]({relative})"
                return label

            for r in rounds:
                for entry in r["visits"]:
                    evidence = entry["raw_evidence"]
                    lines.append(
                        f"|{r['file'].replace('|', ' ')}|{(entry['visit'] or {}).get('label', '?')}|{describe(evidence['item'])}|{describe(evidence['gate'])}|"
                    )
        lines += [
            "",
            f"正式实车已起跑 {totals['started_live_matches']} 轮，完整记录中确认首绿 {totals['confirmed_first_greens_in_complete_traces']} 轮。成功样本 P95 为 {seconds(totals['first_green_success_ms']['p95'])} 秒。",
            "",
            "每轮的访问两端、阶段与帧号、停轮原因、未知采样间隔和命令应答在同目录 rounds.json。仅有真实裁判记录的场次参与裁判平均分与低十分位统计。",
        ]
        (d / "report.md").write_text("\n".join(lines) + "\n")
        d.rename(dest)
    print(dest)
