"""Synthetic C-board CI fixtures. Values in this module are for tests only."""

import argparse
import json


def synthetic_measurements(mode="match"):
    """Return fresh synthetic measurements shared by host validation and ARM linking."""
    if mode not in ("match", "rehearsal"):
        raise ValueError("unsupported test mode")
    values = {
        "driver": "tb6612",
        "drive": {
            "circumference_mm": [183.4, 184.4],
            "counts_per_turn": [56001, 55998],
            "low_progress_timeout_ms": 1400,
            "kp": 0.5,
            "ki": 2.0,
            "feedforward": 1.0,
            "accel_mm_s2": 280,
            "max_mm_s": 90,
            "max_permille": 90,
        },
        "servo": {
            "servo_id": 1,
            "expected_model": 123,
            "home_ticks": 2050,
            "end_ticks": 850,
            "tolerance_ticks": 10,
            "speed_ticks_s": 1000,
            "acceleration": 20,
            "torque_limit": 240,
            "max_current_raw": 90,
            "current_uA_per_count": 0,
            "travel_timeout_ms": 1000,
        },
        "battery": None,
        "ads": None,
    }
    if mode == "rehearsal":
        values["servo"] = None
    return values


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("match", "rehearsal"))
    parser.add_argument("--wiring", choices=("legacy", "compact"), default="legacy")
    args = parser.parse_args()
    data = synthetic_measurements(args.mode)
    if args.wiring == "compact":
        data["wiring"] = args.wiring
    print(json.dumps(data, indent=2))
