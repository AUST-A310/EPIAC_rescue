"""Generate one C-board match profile from team measurements. No hardware or SDK imports."""

import argparse
import hashlib
import json
import math
from pathlib import Path

DRIVE = {
    "low_progress_timeout_ms": (250, 10000),
    "kp": (0, 10),
    "ki": (0, 100),
    "feedforward": (0, 10),
    "accel_mm_s2": (10, 2000),
    "max_mm_s": (1, 300),
    "max_permille": (1, 1000),
}
SERVO = {
    "servo_id": (0, 253),
    "expected_model": (1, 65534),
    "home_ticks": (0, 4095),
    "end_ticks": (0, 4095),
    "tolerance_ticks": (1, 127),
    "speed_ticks_s": (1, 32767),
    "acceleration": (1, 255),
    "torque_limit": (1, 1000),
    "max_current_raw": (1, 32767),
    "current_uA_per_count": (0, 65535),
    "travel_timeout_ms": (100, 65535),
}
BATTERY = {
    "raw_low": (0, 4095),
    "raw_high": (0, 4095),
    "mv_low": (0, 30000),
    "mv_high": (0, 30000),
    "cutoff_mv": (0, 30000),
}
ADC = {"raw_zero": (-32768, 32767), "units_per_kcount": (-(2**31), 2**31 - 1)}


def template(mode="match", wiring="legacy"):
    return {
        "driver": "tb6612",
        **({"wiring": wiring} if wiring != "legacy" else {}),
        "drive": {
            "circumference_mm": [None, None],
            "counts_per_turn": [None, None],
            **dict.fromkeys(DRIVE),
        },
        "servo": dict.fromkeys(SERVO) if mode == "match" else None,
        "battery": None,
        "ads": None,
    }


def _keys(obj, expected, name):
    if not isinstance(obj, dict) or obj.keys() != set(expected):
        raise ValueError(f"{name} expects precisely: {', '.join(expected)}")


def _number(value, field, low, high, *, integral=True):
    accepted = type(value) is int if integral else type(value) in (int, float)
    if not accepted or not low <= value <= high or not math.isfinite(value):
        raise ValueError(
            f"{field} requires {'integer' if integral else 'number'} in [{low}, {high}]"
        )
    return str(value)


def _fields(obj, ranges, *, floats=()):
    return [
        f".{key} = {_number(obj[key], key, *bounds, integral=key not in floats)}"
        for key, bounds in ranges.items()
    ]


def _aggregate(fields):
    return "{ " + ", ".join(fields) + " }"


def profile_sha256(data, mode):
    canonical = json.dumps(
        {"schema": 1, "mode": mode, "measurements": data},
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    )
    return hashlib.sha256(canonical.encode("ascii")).hexdigest()


def generate(data, mode="match"):
    """Validate values and format trusted field names with numeric-only C literals."""
    if mode not in ("match", "rehearsal"):
        raise ValueError("mode must be match or rehearsal")
    fields = set(template(mode))
    if isinstance(data, dict) and "wiring" in data:
        fields.add("wiring")
    _keys(data, fields, "top level")
    wiring = data.get("wiring", "legacy")
    if wiring not in ("legacy", "compact"):
        raise ValueError("wiring must be legacy or compact")
    drivers = {"tb6612": "BOARD_TB6612", "drv8874": "BOARD_DRV8874"}
    if not isinstance(data["driver"], str) or data["driver"] not in drivers:
        raise ValueError(
            "driver must be tb6612 or drv8874 according to physical wiring"
        )
    d, s, b, adc = (data[k] for k in ("drive", "servo", "battery", "ads"))
    if wiring == "compact" and (data["driver"] != "tb6612" or mode != "rehearsal" or adc is not None):
        raise ValueError("compact wiring requires TB6612 rehearsal and ads=null")
    _keys(d, template()["drive"], "drive")
    if mode == "match":
        _keys(s, SERVO, "servo")
    elif s is not None:
        raise ValueError("wheel-only rehearsal requires servo=null")
    drive = _fields(d, DRIVE, floats=("kp", "ki", "feedforward", "accel_mm_s2"))
    for name, low, high in (
        ("circumference_mm", 80, 400),
        ("counts_per_turn", 64, 100000),
    ):
        pair = d[name]
        if not isinstance(pair, list) or len(pair) != 2:
            raise ValueError(f"{name} requires a [left, right] pair")
        drive.append(
            f".{name} = "
            + _aggregate(
                [
                    _number(v, name, low, high, integral=name == "counts_per_turn")
                    for v in pair
                ]
            )
        )
    devices = [".servo_enabled = false"]
    board = [f".driver = {drivers[data['driver']]}"]
    if wiring == "compact":
        board.append(".compact_tb6612 = true")
    if mode == "match":
        devices = [".servo_enabled = true", *_fields(s, SERVO)]
        if abs(s["end_ticks"] - s["home_ticks"]) <= 2 * s["tolerance_ticks"]:
            raise ValueError("measured servo travel must exceed twice tolerance_ticks")
        board.append(".servo_present = true")
    if adc is not None:
        _keys(adc, ("address", "channels"), "ads")
        addr = _number(adc["address"], "ads.address", 0x48, 0x4B)
        if not isinstance(adc["channels"], list) or len(adc["channels"]) != 4:
            raise ValueError("ads.channels requires four AIN calibration records")
        channels = []
        for channel in adc["channels"]:
            _keys(channel, ADC, "ADS channel")
            channels.append(_aggregate(_fields(channel, ADC)))
        devices.extend(
            [
                ".ads_enabled = true",
                f".ads_address = {addr}",
                ".adc_cal = " + _aggregate(channels),
            ]
        )
        board.append(".i2c_present = true")
    fields = [
        f".mode = PROFILE_{mode.upper()}",
        ".profile_digest = "
        + _aggregate([hex(v) for v in bytes.fromhex(profile_sha256(data, mode))]),
        ".board = " + _aggregate(board),
        ".drive = " + _aggregate(drive),
        ".devices = " + _aggregate(devices),
    ]
    if b is not None:
        _keys(b, BATTERY, "battery")
        fields.append(".battery = " + _aggregate(_fields(b, BATTERY)))
        if not (
            b["raw_high"] > b["raw_low"]
            and b["mv_high"] > b["mv_low"]
            and b["cutoff_mv"] <= b["mv_high"]
        ):
            raise ValueError("inconsistent PF10 calibration endpoints or cutoff")
    fields.append(".allow_motion = true")
    continuation = " " + chr(92) + "\n"
    return (
        "/* Generated from measured competition settings. */\n#define APP_PROFILE"
        + continuation
        + "{ "
        + ("," + continuation + "  ").join(fields)
        + " }\n"
    )


def checked_object(pairs):
    result = {}
    for name, value in pairs:
        if name in result:
            raise ValueError(f"duplicate field {name}")
        result[name] = value
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    blank = commands.add_parser(
        "template", help="print the blank measurement form as JSON"
    )
    build = commands.add_parser(
        "build", help="validate measurements and generate APP_PROFILE"
    )
    build.add_argument("json_path", type=Path)
    build.add_argument("header_path", type=Path)
    for sub in (blank, build):
        sub.add_argument("--mode", choices=("match", "rehearsal"), default="match")
    blank.add_argument("--wiring", choices=("legacy", "compact"), default="legacy")
    build.add_argument("--manifest", type=Path)
    args = parser.parse_args()
    if args.action == "template":
        if args.wiring == "compact" and args.mode != "rehearsal":
            parser.error("compact wiring uses --mode rehearsal")
        print(json.dumps(template(args.mode, args.wiring), indent=2))
        return
    try:
        if args.header_path.resolve() == args.json_path.resolve():
            raise ValueError("JSON and generated header must be separate files")
        source = json.loads(
            args.json_path.read_text(encoding="utf-8"), object_pairs_hook=checked_object
        )
        if args.manifest and args.manifest.resolve() in (
            args.json_path.resolve(),
            args.header_path.resolve(),
        ):
            raise ValueError("manifest requires a distinct file")
        header = generate(source, args.mode)
        args.header_path.write_text(header, encoding="utf-8")
        if args.manifest:
            manifest = {
                "schema": 1,
                "mode": args.mode,
                "profile_sha256": profile_sha256(source, args.mode),
            }
            args.manifest.write_text(
                json.dumps(manifest, indent=2) + "\n", encoding="utf-8"
            )
    except (ValueError, OSError) as error:
        parser.exit(2, f"match_profile: {error}\n")


if __name__ == "__main__":
    main()
