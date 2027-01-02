"""Offline parking-lot scene fitting. No vehicle interface.

The geometric review cue is computed independently in across.py. Here we can
use the entire recording to fit a pose and appearance for the 3D replay.
"""

from collections import defaultdict
from dataclasses import dataclass
import math
from math import atan2, cos, pi, sin
from statistics import median
import numpy as np
from across import slopes, cues

VAN = (5.12, 1.96, 1.76)
CAR = (4.6, 1.85, 1.56)


def rot(a):
    return np.array([[cos(a), -sin(a)], [sin(a), cos(a)]])


def unit(a):
    return np.array([cos(a), sin(a)])


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


@dataclass
class View:
    i: int
    e: np.ndarray
    q: dict
    l: float
    r: float
    rgb: list
    head: bool

    @property
    def mid(self):
        return (self.l + self.r) / 2

    @property
    def h(self):
        return (self.q["box"][3] - self.q["box"][1]) * 1208 / 2648

    @property
    def aspect(self):
        return (self.r - self.l) / self.h

    @property
    def angle(self):
        return self.e[2] + atan2(self.mid, 1.0)

    def point(self, x, k=None):
        return self.e[:2] + rot(self.e[2]) @ np.array(
            [x, x * (self.mid if k is None else k)]
        )


def gather(obs, pixels, faces):
    groups = defaultdict(list)
    poses = np.array(obs["ego"])
    for row in obs["rows"]:
        i = row["i"]
        if not row["ok"]:
            continue
        for q in row["t"]:
            if q["k"] not in (2, 7) or not q["seen"]:
                continue
            d = str(q["det"])
            l, r = slopes(row["pose"], q["box"])
            if r - l < 0.008 or q["box"][3] - q["box"][1] < 0.018:
                continue
            groups[q["u"], q["det"]].append(
                View(
                    i,
                    poses[i],
                    q,
                    l,
                    r,
                    pixels.get(str(i), {}).get(d, [0] * 7),
                    faces.get(str(i), {}).get(d) == "head",
                )
            )
    return groups


def smooth(x, y, at, span, noise):
    """Robust local line with compact support in camera frames."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    result = []
    for k in at:
        t = (x - k) / span
        w = np.maximum(0, 1 - t * t) ** 2
        if (w > 0).sum() < 3:
            result.append(float(np.interp(k, x, y)))
            continue
        g = w
        for _ in range(4):
            a, b, c = np.sum(g), g @ t, g @ (t * t)
            d, f = g @ y, g @ (t * y)
            base = (c * d - b * f) / (a * c - b * b)
            slope = (a * f - b * d) / (a * c - b * b)
            g = w * np.minimum(1.0, noise / np.maximum(1e-9, abs(y - base - slope * t)))
        result.append(base)
    return np.array(result)


def shape_vote(views):
    # Broad side visible, bright low-chroma sheet metal below a dark window band.
    whole = [
        v
        for v in views
        if not (v.q["cut"] or v.q["hid"]) and v.h > 0.028 and v.aspect > 2.03
    ]
    if len(whole) < 8 or median(v.aspect for v in whole) < 2.25:
        return None
    light = [
        v
        for v in whole
        if v.rgb[0] > 62 and v.rgb[1] < 0.6 * v.rgb[0] and v.rgb[0] > v.rgb[2] + 38
    ]
    if len(light) < max(6, 0.45 * len(whole)):
        return None

    # Single bright tail at one end, or an amber front corner on the other.
    def side(v):
        p, c, g, l, r, a, b = v.rgb
        if max(l, r) > 18 and max(l, r) > 3 * min(l, r):
            return 1 if l > r else -1
        if max(a, b) >= 7 and max(a, b) > 3 * min(a, b):
            return 1 if b > a else -1
        return 0

    votes = sum(map(side, whole))
    if abs(votes) < 4:
        return None
    return 1 if votes > 0 else -1


def across_fit(views, sign):
    # Keep partial boxes out of width estimates. Project a tall vehicle, putting
    # the centre behind the near face. Use bearings on each frame, not a
    # stationary point fitted over a sliding window. No pull to a lane centre.
    valid = [
        v
        for v in views
        if not v.q["hid"] and not v.q["cut"] and 2.15 < v.aspect < 3.35 and v.h > 0.03
    ]
    if len(valid) < 8:
        return {}
    frames = np.arange(views[0].i, views[-1].i + 1, 2)
    I = [v.i for v in valid]
    L, W, H = VAN
    yaw = []
    ranges = []
    for v in valid:
        # Apparent side length shrinks in an oblique view. The end facing
        # us carries the red lamps. Orthogonal is the limiting case.
        side = np.arcsin(np.clip(v.aspect / 2.76, 0.75, 0.995))
        yaw.append(v.angle + sign * side)
        height = H / v.h + W * 0.5
        breadth = L / (v.r - v.l)
        ranges.append(0.6 * height + 0.4 * breadth)
    angle = smooth(I, np.unwrap(yaw), frames, 19, 0.12)
    dist = smooth(I, ranges, frames, 20, 0.9)
    # When another car occludes the van at first, use the first clear fit
    # and motion of the observing camera, never divide by a partial width.
    points = []
    for v in valid:
        # Extreme rays of a rotated box are not symmetric around its centre.
        yaw_at = angle[(v.i - frames[0]) // 2] - v.e[2]
        offsets = (
            np.array([[j * L / 2, k * W / 2] for j in (-1, 1) for k in (-1, 1)])
            @ rot(yaw_at).T
        )
        depth = dist[(v.i - frames[0]) // 2]
        y = depth * v.mid
        for _ in range(2):
            r = (y + offsets[:, 1]) / (depth + offsets[:, 0])
            y += depth * (v.mid - (r.min() + r.max()) * 0.5)
        points.append(v.point(depth, y / depth))
    # Solve positions jointly. Cross-body displacement is much smaller
    # than the range jitter of side-on, partially obscured detections.
    n = len(frames)
    basis = np.eye(n * 2).reshape(n, 2, -1)
    rows = []
    targets = []
    for v, point in zip(valid, points):
        obs = basis[(v.i - frames[0]) // 2]
        for scale, alpha in [(1.5, v.angle), (0.13, v.angle + pi / 2)]:
            rows.append((unit(alpha) @ obs) / scale)
            targets.append(float(unit(alpha) @ point) / scale)
    for j in range(1, n):
        step = basis[j] - basis[j - 1]
        rows.extend(
            [unit(angle[j] + pi / 2) @ step / 0.027, unit(angle[j]) @ step / 0.25]
        )
        targets.extend([0.0, 0.08])
        if j > 1:
            rows.extend((step - basis[j - 1] + basis[j - 2]) / 0.016)
            targets.extend([0.0, 0.0])
    M = np.array(rows)
    positions = np.linalg.solve(M.T @ M, M.T @ np.array(targets)).reshape(n, 2)
    first = I[0]
    for j, i in enumerate(frames):
        if i < first:
            angle[j] = angle[(first - frames[0]) // 2]
    return {int(i): (p, float(a)) for i, p, a in zip(frames, positions, angle)}


def stationary(views, sign, axis):
    """Triangulate fixed curbside body from its inner end and visible height."""
    ok = [v for v in views if v.h > 0.034 and not v.q["hid"] and v.r - v.l > 0.08]
    if len(ok) < 6:
        return {}
    yaw = axis + sign * pi / 2
    L, W, H = VAN
    pts = []
    for v in ok:
        # At a side crop only the inner end of the body constrains the fit.
        # Estimate where the nearest corner of that end meets the ground.
        slope = v.l if v.mid > 0 else v.r
        rail = unit(axis)
        off = unit(axis + pi / 2)
        inner = -np.sign(v.mid) * off * L / 2
        z = H / v.h
        if v.q.get("rg") and 0.6 * z < v.q["rg"] < 1.5 * z:
            z = 0.65 * z + 0.35 * v.q["rg"]
        pts.append(v.point(z, slope) - inner + 0.30 * W * rail)
    position, yaw = static_box(ok, np.median(pts, axis=0), yaw, VAN)
    return {i: (position, yaw) for i in range(views[0].i, views[-1].i + 1, 2)}


def initial(obs, pixels, faces):
    groups = gather(obs, pixels, faces)
    flags = cues(obs)
    fits = {}
    axis = float(np.median(np.unwrap(np.array(obs["ego"])[-25:, 2])))
    for (uid, det), vs in groups.items():
        sign = shape_vote(vs)
        if not sign:
            continue
        mobile = any(uid in flags[v.i] for v in vs)
        if mobile:
            fit = across_fit(vs, sign)
        elif sum(v.q["cut"] for v in vs) > len(vs) / 4:
            fit = stationary(vs, sign, axis)
        else:
            continue
        if fit:
            fits[uid, det] = (fit, "van", int(mobile), 1)
    return groups, flags, fits, axis


def row_fit(groups, axis):
    """Look for multiple near ends aligned beside the aisle. Never snap
    a solitary car to a perpendicular stall. Work in fixed world coordinates.
    """
    along = unit(axis)
    side = unit(axis + pi / 2)
    survey = []
    for key, vs in groups.items():
        clear = [
            v
            for v in vs
            if 0.052 < v.h < 0.19
            and v.mid > 0.13
            and v.l > 0.055
            and abs(wrap(v.e[2] - axis)) < 0.32
            and v.aspect < 2.1
        ]
        if len(clear) < 8 or sum(v.head for v in clear) > 1:
            continue
        samples = []
        for v in clear:
            z = 1.61 / v.h
            # Upper bound on bearing error matters more than a single bad
            # depth when the near end is partly behind its neighbour.
            if v.q.get("rg") and 0.67 * z < v.q["rg"] < 1.42 * z:
                z = 0.68 * z + 0.32 * v.q["rg"]
            samples.append(v.point(z, v.l))
        xy = np.array(samples)
        x, y = xy @ along, xy @ side
        if (
            np.median(abs(y - np.median(y))) > 0.58
            or np.ptp(np.percentile(x, [20, 80])) > 4.5
        ):
            continue
        near = np.median(x)
        survey.append((key, vs, float(near), float(np.median(y))))
    if len(survey) < 3:
        return {}
    line = float(np.median([p[3] for p in survey]))
    cluster = [v for v in survey if abs(v[3] - line) < 0.8]
    stations = sorted(p[2] for p in cluster)
    if (
        len(stations) < 3
        or sum(np.diff(stations) > 1.9) < 2
        or not any(
            len({key[0] for key, vs, _, _ in cluster if vs[0].i <= i <= vs[-1].i}) >= 3
            for i in [vs[0].i for key, vs, _, _ in cluster]
        )
    ):
        return {}
    fits = {}
    for key, vs, x, y in cluster:
        # Lower scatter of the inner ends than the fitted sedan centres.
        pos = along * (x - 0.45) + side * (0.65 * line + 0.35 * y + CAR[0] / 2)
        pos, yaw = static_box(vs, pos, axis + pi / 2, CAR, slot=True)
        level = median(v.rgb[0] for v in vs)
        kind = "charcoal" if level < 46 else "pearl" if level > 72 else "silver"
        fits[key] = (
            {i: (pos, yaw) for i in range(vs[0].i, vs[-1].i + 1, 2)},
            kind,
            0,
            0,
        )
    return fits


def static_box(vs, center, yaw, dimensions, slot=False):
    """Multi-view search around a row/curb hypothesis. Fit the inside
    edge even if the camera crops the outside. A neighbour can occlude
    the outer flank, so never shrink a car to a partly visible width.
    """
    L, W, H = dimensions
    keep = [v for v in vs if v.h > 0.033 and v.r - v.l > 0.03]
    if len(keep) < 5:
        return center, yaw
    xy = np.array([v.e[:2] for v in keep])
    a = np.array([v.e[2] for v in keep])
    l = np.array([v.l for v in keep])
    r = np.array([v.r for v in keep])
    cut = np.array([v.q["cut"] for v in keep], bool)
    hid = np.array([v.q["hid"] for v in keep], bool)
    c, s = np.cos(a), np.sin(a)
    left = np.stack([-s - l * c, c - l * s], 1)
    right = np.stack([-s - r * c, c - r * s], 1)
    X = np.stack([c, s], 1)
    vec = lambda a: np.stack([np.cos(a), np.sin(a)], 1)
    z = H / np.array([v.h for v in keep])

    def evaluate(U):
        pts = center + U[:, :2] @ rot(yaw).T
        angle = yaw + U[:, 2]
        f = vec(angle) * L / 2
        g = vec(angle + pi / 2) * W / 2

        def res(axis):
            return pts @ axis.T - np.sum(xy * axis, 1), abs(f @ axis.T) + abs(
                g @ axis.T
            )

        a1, b1 = res(left)
        a2, b2 = res(right)
        a3, b3 = res(X)

        def robust(x):
            return np.hypot(1, x) - 1.0

        err = robust((a1 - b1) / (0.09 + 0.003 * z))
        outer = (a2 + b2) / (0.15 + 0.003 * z)
        err += np.where(
            cut,
            robust(np.minimum(0.0, outer)),
            robust(outer) * np.where(hid, 0.23, 0.8),
        )
        err += 0.55 * robust((a3 - b3 - z) / (0.7 + 0.14 * z))
        score = err.mean(1) + 0.16 * np.sum(
            (U / [0.55, 1.1, 0.9 if slot else 0.52]) ** 2, axis=1
        )
        k = int(score.argmin())
        return U[k], pts[k], float(angle[k])

    best = np.zeros(3)
    for step in (1.0, 0.24, 0.06):
        grid = (
            np.array(
                np.meshgrid(
                    np.linspace(-0.9, 0.9, 9),
                    np.linspace(-1.8, 1.8, 11),
                    np.linspace(-0.77, 0.77, 13),
                )
            )
            .reshape(3, -1)
            .T
        )
        best, pt, angle = evaluate(best + grid * step)
    return pt, angle


def independent_segments(groups, fits):
    """A tracker ID can be recycled for unrelated boxes. A change of
    detector together with an incompatible bearing or size breaks the fit.
    Estimate fragmented static tracks from their own views only.
    """
    splits = {}
    latest = {}
    for key, vs in sorted(groups.items(), key=lambda a: a[1][0].i):
        uid, det = key
        old = latest.get(uid)
        latest[uid] = vs[-1]
        if not old:
            continue
        new = vs[0]
        if not (
            abs(wrap(old.angle - new.angle)) > 0.09
            or abs(math.log(old.h / new.h)) > 0.50
            or new.i - old.i > 10
        ):
            continue
        if key in fits:
            continue
        if len(vs) < 6:
            continue
        angles = [v.angle for v in vs]
        # Whole car seen at small scale. Isolate the new bearing series.
        # At the horizon most of the road-contact estimate comes from pitch.
        p = np.median([v.point(min(60, 1.55 / v.h) + 1.7) for v in vs], axis=0)
        yaw = float(np.median(angles))
        if median(v.aspect for v in vs) > 1.9:
            yaw += pi / 2
        p, yaw = static_box(vs, p, yaw, CAR)
        splits[key] = (
            {i: (p, yaw) for i in range(vs[0].i, vs[-1].i + 1, 2)},
            "silver",
            0,
            0,
        )
    return splits
