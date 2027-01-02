"""A multi-view parking survey for the offline renderer.

A detector often crops the outer side of a parked car at its neighbour. Fitting
both sides as if they were visible pulls a body into the aisle. Fit the aisle
edge of each bumper across views instead. These survey marks and body classes
are human annotations. They never enter crossing review or the live tracker.
"""

import math
from dataclasses import dataclass

import numpy as np

from across import slopes
from lot import unit
from place import corners, local, sat

# Typical dimensions used as rendering priors, not measured vehicle dimensions.
BODY = {
    "compact": (4.24, 1.79, 1.51),
    "car": (4.60, 1.85, 1.56),
    "suv": (4.77, 1.92, 1.73),
    "large": (5.00, 1.99, 1.79),
}


@dataclass
class Stall:
    near: np.ndarray
    center: np.ndarray
    facing: float
    profile: str
    paint: str
    marks: list
    size: tuple


def fit_row(cars, poses, ego, axis, side=1):
    """Jointly fit bumper corners, with a soft spacing and alignment prior.

    Entries are consecutive stalls ordered from near to far. The measured
    point is the end of the bumper giving the inside silhouette in the image.
    Reject contradictory views and insufficient parallax. Retain individual
    parking offsets instead of snapping the observations to a straight line.
    """
    n = len(cars)
    if n < 3 or side not in (1, -1):
        raise ValueError("A parking row requires three or more consecutive cars")
    along, across = unit(axis), side * unit(axis + math.pi / 2)
    eye = np.eye(2 * n).reshape(n, 2, 2 * n)
    rays, rhs, priors, want, owners = [], [], [], [], []
    for j, car in enumerate(cars):
        marks = car["marks"]
        ids = [i for i, _ in marks]
        if len(set(ids)) != len(ids) or len(ids) < 4 or ids != sorted(ids):
            raise ValueError("Use distinct, ordered views for each bumper")
        angles = []
        for i, pixel in marks:
            if i not in poses or not 0 < pixel < 964 or not 0 <= i < len(ego):
                raise ValueError("Unmatched camera mark")
            x, y, a = ego[i]
            ray = slopes(poses[i], [pixel / 964, 0.5, pixel / 964, 0.5])[0]
            theta = a + math.atan(ray)
            angles.append(theta)
            normal = unit(theta + math.pi / 2)
            rays.append(normal @ eye[j])
            rhs.append(normal @ [x, y])
            owners.append(j)
        if np.ptp(np.unwrap(angles)) < 0.012 or np.linalg.norm(ego[ids[-1], :2] - ego[ids[0], :2]) < 3:
            raise ValueError("Insufficient parallax for a row")
        if j:
            step = eye[j] - eye[j - 1]
            priors.extend([across @ step / 0.22, along @ step / 0.32])
            want.extend([0.0, 2.66 / 0.32])
    m, y = np.asarray(rays), np.asarray(rhs)
    weight = np.ones(len(y))
    for _ in range(5):
        A = np.vstack([m * weight[:, None] / 0.083, priors])
        b = np.r_[y * weight / 0.083, want]
        sol, _, rank, _ = np.linalg.lstsq(A, b, rcond=None)
        if rank < len(sol) or not np.isfinite(sol).all():
            raise ValueError("Ambiguous parking geometry")
        error = abs(m @ sol - y)
        weight = np.sqrt(np.minimum(1.0, 0.105 / np.maximum(1e-6, error)))
    row = []
    for j, (p, car) in enumerate(zip(sol.reshape(-1, 2), cars, strict=True)):
        residual = error[np.asarray(owners) == j]
        if np.median(residual) > 0.15 or max(residual) > 0.45:
            raise ValueError(f"Inconsistent bumper {j} in metres {residual}")
        if any(local(ego[i], p)[0] < 3 for i, _ in car["marks"]):
            raise ValueError("Bumper did not stay in front of the camera")
        size = BODY[car["profile"]]
        L, W, _ = size
        pos = p + 0.5 * (L * across - W * along)
        yaw = axis + side * math.pi / 2 + (math.pi if car["front"] else 0.0)
        if row and (pos - row[-1].center) @ along < (W + row[-1].size[1]) / 2 + 0.09:
            raise ValueError("Conflicting parking spaces")
        row.append(Stall(p, pos, yaw, car["profile"], car["paint"], car["marks"], size))
    return row


def silhouette(box, e):
    """Horizontal near and far edges of the oriented footprint in camera slopes."""
    x, y = local(e, box.center)
    c = corners(x, y, box.facing - e[2], *box.size[:2])
    if min(c[:, 0]) <= 1:
        return None
    angles = c[:, 1] / c[:, 0]
    return float(min(angles)), float(max(angles))


def associate(groups, stalls, right, detail):
    """Match a whole track fragment, never an isolated box.

    The approach uses the nearer silhouette edge and limits the height error.
    A second crop can corroborate an edge. It is the same image, so it never
    counts as another camera frame. An uncertain assignment stays unmerged.
    """
    merged = {}
    for (uid, det), views in groups.items():
        if len(views) < 3 or sum(v.head for v in views) >= 3:
            continue
        score = []
        for j, s in enumerate(stalls):
            errors, hits, extra = [], 0, 0
            for v in views:
                if not s.marks[0][0] - 8 <= v.i <= s.marks[-1][0] + 24:
                    continue
                extent = silhouette(s, v.e)
                if not extent:
                    continue
                lo, hi = extent
                depth = local(v.e, s.near)[0]
                ratio = v.h * depth / s.size[2]
                if not (0.43 < ratio < 1.8 and min(v.r, hi) > max(v.l, lo)):
                    continue
                err = abs(v.l - lo if right else v.r - hi)
                edge = lo if right else hi
                tolerance = 0.010 + 0.28 / depth
                hits += err < tolerance
                errors.append(err / tolerance)
                if any(abs(t - edge) < tolerance for t in detail.get(v.i, ())):
                    extra += 1
            if hits >= max(3, len(views) * 0.45):
                score.append((np.median(errors) - 0.1 * extra / len(views), j))
        score.sort()
        if score and (len(score) == 1 or score[1][0] - score[0][0] > 0.10):
            merged[uid, det] = score[0][1]
    return merged


def footprint(a):
    if len(a) > 10 and a[10]:
        size = a[10]
    elif len(a) > 9 and a[9] == "van":
        size = (5.12, 1.96)
    else:
        from place import SIZE

        size = SIZE[a[1]]
    return corners(*a[2:5], *size[:2])


def apply_survey(rows, obs, groups, evidence, video):
    if evidence["video"] != video:
        raise ValueError("Parking features refer to another recording")
    poses = {r["i"]: r["pose"] for r in obs["rows"] if r["ok"]}
    ego = np.asarray(obs["ego"])
    side = evidence["side"]
    axis = float(np.median(np.unwrap(ego[-25:, 2])))
    detail = {
        int(i): [slopes(poses[int(i)], b)[0 if side == 1 else 1] for b in boxes]
        for i, boxes in evidence["crops"].items()
        if int(i) in poses
    }
    parts = [fit_row(c, poses, ego, axis, side) for c in evidence["rows"]]
    stalls = [s for part in parts for s in part]
    matched = associate(groups, stalls, side == 1, detail)
    # World-fixed spaces are explicitly estimates. Do not draw an extra car in
    # an empty space. Split the geometry at driveways between separate rows.
    rows[0]["parking"] = {
        "axis": round(axis, 5),
        "side": side,
        "source": "survey",
        "rows": [[np.round(s.center, 3).tolist() for s in part] for part in parts],
    }
    starts = [s.marks[0][0] for s in stalls]
    ends = [s.marks[-1][0] for s in stalls]
    for key, j in matched.items():
        starts[j] = min(starts[j], groups[key][0].i)
        ends[j] = max(ends[j], groups[key][-1].i)
    for r, raw in zip(rows, obs["rows"], strict=True):
        i = r["i"]
        seen = {q["u"]: q["det"] for q in raw["t"]}
        protected = r.get("across", {})
        actors = []
        for a in r["a"]:
            key = a[0], seen.get(a[0])
            if key in matched and str(a[0]) not in protected and (len(a) < 10 or a[9] != "van"):
                continue
            actors.append(a)
        for j, s in enumerate(stalls):
            if i < starts[j] or i > ends[j] + 26:
                continue
            alpha = min(1, (i - starts[j] + 2) / 10, (ends[j] + 28 - i) / 20)
            a = [
                -1 - j,
                2,
                *np.round(s.center, 3).tolist(),
                round(s.facing, 4),
                0,
                1,
                round(alpha, 2),
                0,
                s.paint,
                list(s.size),
                s.profile,
            ]
            if any(sat(footprint(a), footprint(b))[0] > 0.08 for b in actors if b[1] in (2, 5, 7)):
                raise ValueError(f"Survey conflicts with {b_ids(actors, a)} at {i}")
            actors.append(a)
        r["a"] = actors
    return matched


def b_ids(actors, a):
    return [b[0] for b in actors if b[1] in (2, 5, 7) and sat(footprint(a), footprint(b))[0] > 0.08]
