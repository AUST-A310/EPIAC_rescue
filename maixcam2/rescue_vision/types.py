"""Camera pixels use (u right, v down); vehicle coordinates use (x forward, y left), metres."""

from dataclasses import asdict, dataclass
from math import isfinite

LABELS = (
    "green",
    "core",
    "injured",
    "hazard",
    "red_supply",
    "red_medical",
    "blue_supply",
    "blue_medical",
    "opponent",
    "free",
    "unknown",
)
Point = tuple[float, float]


@dataclass(frozen=True)
class Detection:
    label: str
    confidence: float
    outline: tuple[Point, ...]  # Ordered instance boundary in original camera pixels.
    foot: tuple[
        Point, ...
    ]  # Visible contact/base evidence; not a reconstructed hidden footprint.
    precise: bool = True


@dataclass(frozen=True)
class Scene:
    frame_id: int
    captured_ms: (
        int  # Maix monotonic clock; never replaced by inference completion time.
    )
    width: int
    height: int
    detections: tuple[Detection, ...]

    def as_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, row):
        integer_fields = ("frame_id", "captured_ms", "width", "height")
        if any(type(row[k]) is not int or row[k] < 0 for k in integer_fields):
            raise ValueError("invalid frame id, timestamp or image dimensions")
        w, h = row["width"], row["height"]
        if not w or not h:
            raise ValueError("empty image dimensions")

        def points(values):
            pts = tuple((float(u), float(v)) for u, v in values)
            if any(not (0 <= u <= w and 0 <= v <= h) for u, v in pts):
                raise ValueError("pixel outside source image")
            return pts

        objects = []
        for d in row["detections"]:
            label, conf = d["label"], float(d["confidence"])
            precise = d["precise"]
            outline, foot = points(d["outline"]), points(d["foot"])
            if (
                label not in LABELS
                or not 0 <= conf <= 1
                or type(precise) is not bool
                or len(outline) < 3
            ):
                raise ValueError("invalid scene detection")
            objects.append(Detection(label, conf, outline, foot, precise))
        return cls(row["frame_id"], row["captured_ms"], w, h, tuple(objects))


@dataclass(frozen=True)
class Intent:
    kind: str
    linear_m_s: float = 0.0
    yaw_rad_s: float = 0.0
    reason: str = ""

    def __post_init__(self):
        if self.kind not in ("hold", "drive", "deliver") or not all(
            isfinite(x) for x in (self.linear_m_s, self.yaw_rad_s)
        ):
            raise ValueError("invalid mission intent")
        if self.kind != "drive" and (self.linear_m_s or self.yaw_rad_s):
            raise ValueError("only drive may specify velocity")
