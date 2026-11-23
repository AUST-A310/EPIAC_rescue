"""Summarize one Maix decision journal offline. All elapsed times use the host monotonic clock."""

import argparse
import json
import math
from collections import Counter
from pathlib import Path


def _integer(value):
    return type(value) is int and value >= 0


def _elapsed(end, start):
    if _integer(end) and _integer(start) and end >= start:
        return end - start
    return None


def _describe(values):
    """Nearest-rank percentiles over valid samples, without interpolation."""
    samples = sorted(v for v in values if v is not None)
    n = len(samples)
    if n == 0:
        return {"n": 0, "min": None, "p50": None, "p95": None, "max": None}
    return {
        "n": n,
        "min": samples[0],
        "p50": samples[math.ceil(0.50 * n) - 1],
        "p95": samples[math.ceil(0.95 * n) - 1],
        "max": samples[-1],
    }


class _Measurements:
    def __init__(self):
        self.ages, self.ack_times = [], []
        self.events, self.holds, self.policy_holds = Counter(), Counter(), Counter()
        self.relocations, self.lost = Counter(), Counter()
        self.stops, self.phases = [], []
        self.decisions, self.acks = {}, {}
        self.command_pairs = self.echoes = self.wheel_echoes = 0
        self.wheels = {
            side: {"measured_mm_s": [], "requested_mm_s": [], "absolute_error_mm_s": []}
            for side in ("left", "right")
        }

    def accept(self, row):
        kind = row["event"]
        self.events[kind] += 1
        session = row.get("session")
        if kind in ("decision", "start_lane_decision"):
            scene, intent = row.get("scene"), row.get("intent")
            if not isinstance(scene, dict):
                return
            stamp, frame = scene.get("captured_ms"), scene.get("frame_id")
            self.ages.append(_elapsed(row.get("now_ms"), stamp))
            if isinstance(intent, dict):
                if intent.get("kind") == "drive" and all(
                    _integer(v) for v in (session, stamp, frame)
                ):
                    self.decisions[(session, frame)] = stamp
                if intent.get("kind") == "hold":
                    self.policy_holds[str(intent.get("reason", "unknown"))] += 1
        elif kind == "wheel_command":
            seq, frame = row.get("seq"), row.get("frame_id")
            stamp, receipt = row.get("captured_ms"), row.get("received_at_ms")
            self.ack_times.append(_elapsed(receipt, row.get("called_ms")))
            if (
                all(_integer(v) for v in (session, frame, stamp))
                and self.decisions.get((session, frame)) == stamp
            ):
                self.command_pairs += 1
            if all(_integer(v) for v in (session, seq, receipt)):
                self.acks[(session, seq)] = receipt
        elif kind == "feedback":
            self._feedback(row, session)
        elif kind == "hold":
            self.holds[str(row.get("reason", "unknown"))] += 1
        elif kind == "pusher_phase":
            self.phases.append(
                {
                    k: row.get(k)
                    for k in ("phase", "now_ms", "push_position_ticks", "stowed")
                }
            )
        elif kind == "relocated":
            self.relocations[str(row.get("source", "unknown"))] += 1
        elif kind == "pose_lost":
            self.lost[str(row.get("reason", "unknown"))] += 1
        elif kind in ("stop", "board_stopped", "delivery_aborted"):
            self.stops.append(
                {k: row.get(k) for k in ("event", "reason", "faults", "now_ms")}
            )

    def _feedback(self, row, session):
        seq = row.get("last_action_seq")
        if row.get("last_action_kind") == 0x10 and _integer(seq) and _integer(session):
            self.wheel_echoes += 1
            delta = _elapsed(row.get("received_at_ms"), self.acks.get((session, seq)))
            # Wheel feedback is sampled every 200 ms; avoid matching a reused sequence after wrap.
            if delta is not None and delta <= 250:
                self.echoes += 1
        for i, side in enumerate(("left", "right")):
            pair = []
            for field, metric in (
                ("wheels_mm_s", "measured_mm_s"),
                ("requested_mm_s", "requested_mm_s"),
            ):
                values = row.get(field)
                value = (
                    values[i] if isinstance(values, list) and len(values) == 2 else None
                )
                if type(value) is int:
                    self.wheels[side][metric].append(value)
                    pair.append(value)
            if len(pair) == 2:
                self.wheels[side]["absolute_error_mm_s"].append(abs(pair[0] - pair[1]))

    def report(self):
        return {
            "events": dict(self.events),
            "decision_frame_age_ms": _describe(self.ages),
            "acknowledgments": {
                "wheel_commands": self.events["wheel_command"],
                "matched_drive_decisions": self.command_pairs,
                "host_call_to_ack_ms": _describe(self.ack_times),
                "feedback_with_wheel_action": self.wheel_echoes,
                "feedback_matched_to_command": self.echoes,
            },
            "wheel_feedback": {
                side: {name: _describe(values) for name, values in metrics.items()}
                for side, metrics in self.wheels.items()
            },
            "policy_hold_decisions": dict(self.policy_holds),
            "runtime_hold_entries": dict(self.holds),
            "pusher_phases": self.phases,
            "actuator_cycles_finished": self.events["delivery_finished"],
            "pose_lost": dict(self.lost),
            "relocated": dict(self.relocations),
            "stop_events": self.stops,
        }


def inspect(lines):
    """Read one journal in chronological file order; preserve valid rows in an interrupted run."""
    measurements = _Measurements()
    footers, bad, rows, last_valid = [], [], 0, None
    for number, line in enumerate(lines, 1):
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except (ValueError, UnicodeError):
            row = None
        if not isinstance(row, dict) or type(row.get("event")) is not str:
            bad.append(number)
            last_valid = None
            continue
        rows += 1
        last_valid = row["event"]
        if last_valid == "end_log":
            footers.append(row.get("dropped"))
        measurements.accept(row)
    footer_ok = len(footers) == 1 and last_valid == "end_log" and _integer(footers[0])
    report = measurements.report()
    report["journal"] = {
        "rows": rows,
        "invalid_lines": bad,
        "has_final_footer": footer_ok,
        "writer_dropped": footers[0] if footer_ok else None,
    }
    return report


def main(argv=None):
    p = argparse.ArgumentParser(description="离线检查 MaixCAM2 控制日志与采样覆盖率")
    p.add_argument("journal", type=Path, help="单次运行的 JSONL 文件")
    args = p.parse_args(argv)
    try:
        with args.journal.open("rb") as stream:
            print(json.dumps(inspect(stream), ensure_ascii=False, indent=2))
    except OSError as exc:
        p.exit(2, f"{exc}\n")


if __name__ == "__main__":
    main()
