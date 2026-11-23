"""Shared field configuration and offline validation; opening hardware is a separate step."""

import json
import math
from pathlib import Path

from .geometry import GroundMap


def _json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _vision(settings, profile):
    cfg = dict(settings["vision"])
    if cfg.get("model"):
        cfg["model"] = str((profile.parent / cfg["model"]).resolve())
    return cfg


def verify_survey(ground, vision):
    """Ground-motion configurations bind the installed lens and the three working distances."""
    mount = ground.get("mount_id")
    if (
        not isinstance(mount, str)
        or not mount.strip()
        or mount != vision.get("mount_id")
    ):
        raise ValueError(
            "use the surveyed camera mount ID on both the ground map and vision profile"
        )
    counts = ground.get("check_regions")
    regions = ("near", "center", "gate")
    if not isinstance(counts, dict) or any(
        type(counts.get(key)) is not int or counts[key] < 1 for key in regions
    ):
        raise ValueError(
            "measure independent checkpoints at the nose, central array and gate"
        )


def _mission(settings, profile, mode="match", *, live=False):
    from .mission import Mission, MissionConfig

    calibration = _json((profile.parent / settings["ground"]).resolve())
    if live:
        verify_survey(calibration, settings["vision"])
    elif calibration.get("mount_id") != settings["vision"].get("mount_id"):
        raise ValueError(
            "ground map and vision configuration refer to different camera mounts"
        )
    ground = GroundMap.from_dict(calibration)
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
    data = dict(settings["mission"])
    if mode == "rehearse":
        from .rehearsal import FieldRehearsal, RehearsalConfig

        # Rehearsals never use actuator reach. MissionConfig also owns the shared field geometry.
        data.pop("delivery_reach_m", None)
        return FieldRehearsal(
            MissionConfig.from_dict(data),
            ground,
            RehearsalConfig.from_dict(settings["rehearsal"]),
        )
    return Mission(MissionConfig.from_dict(data), ground)


def _match_parts(settings, profile, vision, mode="match"):
    """Validate a full match configuration without opening the camera, NPU or UART."""
    from .runtime import RuntimeConfig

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
    if mode not in ("rehearse", "match"):
        raise ValueError("expected rehearse or match")
    declared = settings.get("mode", "match")
    if mode != declared:
        raise ValueError(f"this profile is for {declared}, requested {mode}")
    if mode == "rehearse":
        required["mission"] = tuple(
            k for k in required["mission"] if k != "delivery_reach_m"
        )
        required["runtime"] = ("track_m", "start_pose", "level_gravity_mg")
        required["rehearsal"] = ("clearance_m", "gate_standoff_m")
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
    from .perception import validate_vision

    validate_vision(vision, mode=mode)
    from .ax_segment import read_mud

    read_mud(vision["model"])
    mission = _mission(settings, profile, mode, live=True)
    vals = dict(settings["runtime"])
    if vals.pop("drive_only", False) or "rehearsal" in vals:
        raise ValueError("select the chassis operation through the profile mode")
    if mode == "rehearse":
        vals.update(push_extent_permille=1, push_stage_timeout_ms=1000, rehearsal=True)
    fingerprint = vals.get("expected_profile_sha256")
    if (
        not isinstance(fingerprint, str)
        or len(fingerprint) != 64
        or any(c not in "0123456789abcdef" for c in fingerprint)
    ):
        raise ValueError(
            "runtime.expected_profile_sha256 must match the commissioned board manifest"
        )
    cfg = RuntimeConfig(**vals)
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
