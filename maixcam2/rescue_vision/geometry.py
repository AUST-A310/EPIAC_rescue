"""Fit a pixel-to-ground homography. Runtime projection uses only the Python standard library."""

from dataclasses import asdict, dataclass
from math import hypot, isfinite


def _hull(points):
    pts = sorted(set(map(tuple, points)))

    def turn(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and turn(out[-2], out[-1], p) <= 0:
                out.pop()
            out.append(p)
        return out[:-1]

    return half(pts) + half(reversed(pts))


def _apply(h, point):
    x, y = point
    w = h[2][0] * x + h[2][1] * y + h[2][2]
    if not isfinite(w) or abs(w) < 1e-10:
        raise ValueError("pixel lies on the ground-plane horizon")
    xy = tuple((r[0] * x + r[1] * y + r[2]) / w for r in h[:2])
    if not all(map(isfinite, xy)):
        raise ValueError("nonfinite projected point")
    return xy


@dataclass(frozen=True)
class GroundMap:
    image_size: tuple[int, int]
    domain: tuple[
        tuple[float, float], ...
    ]  # Counterclockwise image hull in signed 2-D coordinates.
    matrix: tuple
    inverse: tuple
    validation_max_error_m: float
    validation_rms_m: float

    def __call__(self, uv):
        u, v = uv
        for i, (x, y) in enumerate(self.domain):
            a, b = self.domain[(i + 1) % len(self.domain)]
            if (a - x) * (v - y) - (b - y) * (u - x) < -1e-7:
                raise ValueError("point outside measured ground-plane coverage")
        return _apply(self.matrix, (u, v))

    def image(self, xy):
        uv = _apply(self.inverse, xy)
        self(uv)  # Enforce the same measured coverage in both directions.
        return uv

    def as_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, data):
        size = tuple(data["image_size"])
        if len(size) != 2 or any(type(v) is not int or v <= 0 for v in size):
            raise ValueError("invalid calibrated image size")
        pts = [tuple(map(float, p)) for p in data["domain"]]
        if any(not (0 <= u <= size[0] and 0 <= v <= size[1]) for u, v in pts):
            raise ValueError("calibration vertex outside image")
        hull = tuple(_hull(pts))
        if len(hull) < 3:
            raise ValueError("calibration needs non-collinear coverage")

        def matrix(name):
            m = tuple(tuple(map(float, r)) for r in data[name])
            if len(m) != 3 or any(len(r) != 3 or not all(map(isfinite, r)) for r in m):
                raise ValueError("invalid 3x3 ground warp")
            return m

        err, rms = (
            float(data["validation_max_error_m"]),
            float(data["validation_rms_m"]),
        )
        if not 0 <= rms <= err or not isfinite(err):
            raise ValueError("invalid held-out errors")
        model = cls(size, hull, matrix("matrix"), matrix("inverse"), err, rms)
        den = [sum(a * b for a, b in zip(model.matrix[2], (*pt, 1))) for pt in hull]
        if min(den) <= 0 <= max(den):
            raise ValueError("calibration horizon intersects the working area")
        for pt in hull:
            uv = _apply(model.inverse, model(pt))
            if hypot(pt[0] - uv[0], pt[1] - uv[1]) > 0.05:
                raise ValueError("ground warp and inverse disagree")
        return model


def fit_ground(data):
    """Fit with training points and report error on independently measured validation points."""
    import numpy as np  # Only needed on the calibration workstation.

    size = data["image_size"]

    def pairs(name, n):
        a = np.asarray(data[name], dtype=float)
        if a.ndim != 2 or a.shape[0] < n or a.shape[1] != 4 or not np.isfinite(a).all():
            raise ValueError(f"{name} needs at least {n} rows [u,v,forward_m,left_m]")
        if len(set(map(tuple, a[:, :2]))) != len(a):
            raise ValueError(f"duplicate image point in {name}")
        if (a[:, :2] < 0).any() or (a[:, :2] > size).any():
            raise ValueError("calibration point outside image")
        return a

    fit, check = pairs("fit", 4), pairs("check", 2)
    if set(map(tuple, fit[:, :2])) & set(map(tuple, check[:, :2])):
        raise ValueError("held-out points must differ from fitting points")

    def normalize(coords):
        mean = coords.mean(axis=0)
        dist = np.linalg.norm(coords - mean, axis=1).mean()
        if dist <= 1e-9 or np.linalg.matrix_rank(coords - mean) < 2:
            raise ValueError("collinear calibration points")
        k = 2**0.5 / dist
        t = np.array([[k, 0, -k * mean[0]], [0, k, -k * mean[1]], [0, 0, 1.0]])
        return (coords - mean) * k, t

    px, a = normalize(fit[:, :2])
    ground, b = normalize(fit[:, 2:])
    equations = []
    for (u, v), (x, y) in zip(px, ground):
        equations.extend(
            (
                [-u, -v, -1, 0, 0, 0, x * u, x * v, x],
                [0, 0, 0, -u, -v, -1, y * u, y * v, y],
            )
        )
    _, sv, vh = np.linalg.svd(equations, full_matrices=True)
    if sv[7] < sv[0] * 1e-8:
        raise ValueError("ill-conditioned correspondences")
    h = np.linalg.solve(b, vh[-1].reshape((3, 3))) @ a
    if np.linalg.cond(h) > 1e12:
        raise ValueError("singular ground calibration")
    args = dict(
        image_size=size,
        domain=_hull(fit[:, :2]),
        matrix=h.tolist(),
        inverse=np.linalg.inv(h).tolist(),
        validation_max_error_m=0.0,
        validation_rms_m=0.0,
    )
    model = GroundMap.from_dict(args)
    errors = [hypot(*(np.asarray(model(row[:2])) - row[2:])) for row in check]
    return GroundMap.from_dict(
        dict(
            args,
            validation_max_error_m=max(errors),
            validation_rms_m=(sum(e * e for e in errors) / len(errors)) ** 0.5,
        )
    )
