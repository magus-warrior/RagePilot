"""Fixed-interval pose estimates for recorded scenes, never a live data source."""

from collections import defaultdict
from math import pi

import numpy as np

from across import slopes
from place import SIZE, wrap


def heading(angles, signed, moving, measured):
    """Resolve the front/rear ambiguity once per continuous trajectory.

    A vehicle's rectangle is unchanged by a half-turn. Fit the axis first.
    Use the strongest available direction votes to choose its orientation.
    """
    axis = np.unwrap(2 * angles) * 0.5
    weight = (0.25 + 0.75 * measured) * (1.0 + 4 * signed + 2 * moving)
    if np.dot(weight, np.cos(axis - angles)) < 0:
        axis += pi
    d = np.diff(np.eye(len(axis)), axis=0)
    return np.linalg.solve(np.diag(weight) + 5 * d.T @ d, axis * weight)


def fit(samples):
    """Fit world trajectories to the observed edges and the camera range.

    The per-frame placement provides a soft position prior. In particular the
    stopped and moving hypotheses can disagree on depth at a transition.
    Solve a single trajectory with a finite acceleration cost over both.
    A constant velocity has zero acceleration cost, including at road speed.
    """
    n = len(samples)
    xy = np.asarray([a[2:4] for _, a, _ in samples], float)
    moving, signed = np.asarray([a[5:7] for _, a, _ in samples], float).T
    measured = np.array([float(q is not None and q["seen"]) for _, _, q in samples])
    angle = heading(np.array([a[4] for _, a, _ in samples]), signed, moving, measured)
    car = samples[0][1][1] in (2, 5, 7)
    fixed = parked(samples, angle) if car else None
    if fixed is not None:
        return fixed
    e = np.asarray([r["e"] for r, _, _ in samples])
    road = np.stack([np.cos(e[:, 2]), np.sin(e[:, 2])], axis=1)
    forward = np.stack([np.cos(angle), np.sin(angle)], axis=1)
    lateral = np.stack([-forward[:, 1], forward[:, 0]], axis=1)
    prior = np.eye(2 * n).reshape(n, 2, 2 * n)
    d = np.diff(np.eye(n), axis=0)
    dd = np.diff(d, axis=0)
    # dt is 100 ms. Penalize curvature of the trajectory, not speed.
    penalty = dd.T @ dd * 260.0
    if not np.any(moving):
        penalty += d.T @ d * 100.0
    if not car:
        penalty += d.T @ d * 3.0
    A, b, sigma = [], [], []
    for j, (r, a, q) in enumerate(samples):
        # Confidence falls with distance and on predicted-only positions.
        depth = max(2.0, road[j] @ (xy[j] - e[j, :2]))
        margin = 0.42 + 0.012 * depth
        for k in (0, 1):
            A.append(prior[j, k])
            b.append(xy[j, k])
            sigma.append(margin * (1 if measured[j] else 2.0))
        if not measured[j] or not r["pose"]:
            continue
        if not car:
            left, right = slopes(r["pose"], q["box"])
            normal = np.array([-road[j, 1], road[j, 0]]) - 0.5 * (left + right) * road[j]
            A.append(normal @ prior[j])
            b.append(normal @ e[j, :2])
            sigma.append(0.07 + 0.002 * depth)
            if q.get("rg") and not (q.get("hid") or q.get("cut")):
                A.append(road[j] @ prior[j])
                b.append(road[j] @ e[j, :2] + q["rg"])
                sigma.append(0.25 + 0.04 * q["rg"])
            continue
        if q["k"] not in (2, 5, 7):
            continue
        length, width, height = SIZE[q["k"]]
        left, right = slopes(r["pose"], q["box"])
        f = road[j]
        origin = e[j, :2]

        def support(v, length=length, width=width, j=j):
            return 0.5 * (length * abs(v @ forward[j]) + width * abs(v @ lateral[j]))

        side = np.array([-f[1], f[0]])
        u, v = side - left * f, side - right * f
        if not q["hid"]:
            if not q["cut"]:
                # Compare both edges jointly. An imprecise size must not
                # by itself push the body sideways.
                normal, shift = (u + v) * 0.5, (support(u) - support(v)) * 0.5
                noise = 0.045 + 0.003 * depth
            else:
                # The only strong measurement is the visible inner edge.
                normal, shift = (v, -support(v)) if left + right < 0 else (u, support(u))
                noise = 0.14 + 0.004 * depth
            A.append(normal @ prior[j])
            b.append(normal @ origin + shift)
            sigma.append(noise)
            ground = q.get("rg")
            h = (q["box"][3] - q["box"][1]) * 1208 / 2648
            if ground and h > 0.025 and 0.7 * height <= ground * h <= 1.35 * height:
                # Bottom contact is on the near face, not the centre.
                A.append(f @ prior[j])
                b.append(f @ origin + ground + 0.86 * support(f))
                sigma.append(0.35 + 0.033 * ground)
    design = np.asarray(A) / np.array(sigma)[:, None]
    target = np.array(b) / np.asarray(sigma)
    reg = np.kron(penalty, np.eye(2))
    weight = np.ones(len(target))
    for _ in range(4):
        left = design.T * weight
        p = np.linalg.solve(left @ design + reg, left @ target)
        weight = np.minimum(1.0, 1.6 / np.maximum(1.0e-6, np.abs(design @ p - target)))
    return p.reshape(-1, 2), wrap(angle)


def refine(rows, obs):
    """Reconstruct only contiguous packets. Keep independent surveyed fits."""
    tracks = defaultdict(list)
    for frame, raw in zip(rows, obs["rows"], strict=True):
        if frame["i"] != raw["i"]:
            raise ValueError("Unmatched camera update")
        detected = {q["u"]: q for q in raw["t"]}
        for a in frame["a"]:
            # Existing multi-view solutions and vulnerable road users are
            # separate measurements. They cannot be fitted as ordinary cars.
            if len(a) > 9 or a[0] < 0:
                continue
            key = a[0], 2 if a[1] in (2, 7) else a[1]
            entries = tracks[key]
            if not entries or entries[-1][-1][0]["i"] + 2 != frame["i"]:
                entries.append([])
            entries[-1].append((dict(raw, e=frame["e"]), a, detected.get(a[0])))
    solved = {}
    for chunks in tracks.values():
        for track in chunks:
            count = sum(1 for _, a, q in track if q and q["seen"])
            trucks = sum(a[1] == 7 for _, a, q in track if q and q["seen"])
            for j, (_, a, _) in enumerate(track):
                if a[1] in (2, 7) and count:
                    a[1] = 7 if trucks >= max(3, 0.14 * count) else 2
                solved[id(a)] = track, j, min(12, count + 1)
            if len(track) < 3:
                continue
            pos, yaw = fit(track)
            for (_, a, _), p, angle in zip(track, pos, yaw, strict=True):
                a[2:5] = [*np.round(p, 3).tolist(), round(float(angle), 4)]
    disjoint(rows, solved)


def parked(samples, angles):
    """Test one fixed footprint against a long enough camera baseline.

    Distant pickups can first be classified as cars, then as trucks, with
    a jump in both the assumed length and the position. Fit all the edges
    together and accept a static pose only on independent, consistent views.
    """
    if any(a[5] for _, a, _ in samples) or len(samples) < 10:
        return
    visible = [
        (r, q) for r, a, q in samples if q and q["seen"] and not (q["cut"] or q["hid"]) and r["pose"] and r["ok"]
    ]
    if len(visible) < 10:
        return
    e = np.array([r["e"] for r, _ in visible])
    if np.linalg.norm(e[-1, :2] - e[0, :2]) < 8.0:
        return
    u, v = np.array([slopes(r["pose"], q["box"]) for r, q in visible]).T
    if np.ptp((u + v) * 0.5) < 0.065:
        return
    lengths = np.array([(q["box"][3] - q["box"][1]) * 1208 / 2648 for _, q in visible])
    f = np.column_stack([np.cos(e[:, 2]), np.sin(e[:, 2])])
    g = np.column_stack([-f[:, 1], f[:, 0]])
    N = np.vstack([g - u[:, None] * f, g - v[:, None] * f])
    intercept = (np.vstack([e[:, :2], e[:, :2]]) * N).sum(1)
    # No range from a single frame can force a parked hypothesis.
    L, W, H = SIZE[samples[0][1][1]]
    a = np.median(np.unwrap(angles))
    axis = a + np.linspace(-0.40, 0.40, 81)
    along = np.column_stack([np.cos(axis), np.sin(axis)])
    side = np.column_stack([-along[:, 1], along[:, 0]])
    w = np.hstack([lengths, -lengths])
    b = intercept + np.sign(w) * 0.5 * (L * abs(along @ N.T) + W * abs(side @ N.T))
    weights = np.ones_like(b)
    for _ in range(3):
        A = N.T[None, :, :] * weights[:, None, :]
        pts = np.linalg.solve(A @ N, (A @ b[:, :, None]))[:, :, 0]
        residual = abs(pts @ N.T - b)
        weights = np.minimum(1, 0.12 / np.maximum(0.001, residual))
    depth = pts @ f.T - np.sum(e[:, :2] * f, 1)
    true_height = (depth - 0.5 * (L * abs(along @ f.T) + W * abs(side @ f.T))) * lengths
    scale_err = abs(true_height / H - 1)
    score = np.median(residual, 1) + 0.06 * abs(axis - a) + 0.6 * np.median(scale_err, 1)
    j = np.argmin(score)
    if (
        np.median(residual[j]) > 0.19
        or np.percentile(residual[j], 85) > 0.42
        or np.percentile(scale_err[j], 75) > 0.23
        or np.min(depth[j]) < 3
    ):
        return
    return np.tile(pts[j], (len(samples), 1)), np.full(len(samples), wrap(axis[j]))


def disjoint(frames, solved):
    """Constrain full trajectories at once, including their neighbours in time.

    Each violated separating plane supplies a half-space. Move the uncertain
    track more, using the minimum squared displacement and acceleration change
    across its whole span. Surveyed bodies and the recorded ego stay fixed.
    """
    from parking import footprint
    from place import sat, world

    kernels = {}

    def support(a):
        if id(a) not in solved:
            return 0.0, None, None
        track, j, strength = solved[id(a)]
        n = len(track)
        if n not in kernels:
            d = np.diff(np.eye(n), axis=0)
            dd = np.diff(d, axis=0)
            kernels[n] = np.linalg.inv(np.eye(n) + 6 * d.T @ d + 250 * dd.T @ dd)
        v = kernels[n][:, j]
        return v[j] / strength, track, v / v[j]

    def displace(track, v, shift):
        for (_, a, _), change in zip(track, v[:, None] * shift, strict=True):
            a[2:4] = np.add(a[2:4], change).tolist()

    for _ in range(8):
        conflicts = 0
        for frame in frames:
            e = np.asarray(frame["e"])
            ego = [None, 2, *world(e, [-0.75, 0]), e[2]]
            recent = []
            for a in [ego, *frame["a"]]:
                if a[1] not in (2, 5, 7):
                    continue
                for b in recent:
                    if abs(a[2] - b[2]) > 12 or abs(a[3] - b[3]) > 12:
                        continue
                    p, q = footprint(a), footprint(b)
                    depth, axis = sat(p, q)
                    if depth < 0.005:
                        continue
                    wa, ta, va = support(a)
                    wb, tb, vb = support(b)
                    if not wa + wb:
                        raise ValueError(f"Contradictory fixed geometry at {frame['i']}")
                    conflicts += 1
                    step = (max(p @ axis) - min(q @ axis) + 0.06) * axis / (wa + wb)
                    if wa:
                        displace(ta, va, -wa * step)
                    if wb:
                        displace(tb, vb, wb * step)
                recent.append(a)
        if not conflicts:
            break
    else:
        raise ValueError("No disjoint fit for these observations")
    for frame in frames:
        for a in frame["a"]:
            if id(a) in solved:
                a[2:4] = [round(v, 3) for v in a[2:4]]


def annotate(rows, obs, appearance):
    """Bind the camera extrinsics and a stable coarse paint hint for the viewer."""
    features = appearance["frames"]
    tracks = defaultdict(list)
    for row, raw in zip(rows, obs["rows"], strict=True):
        if raw["i"] != row["i"]:
            raise ValueError("Unmatched calibration")
        if raw["ok"]:
            row["camera"] = raw["pose"]
        for q in raw["t"]:
            tone = features.get(str(row["i"]), {}).get(str(q["det"]))
            if q["seen"] and tone and not q["hid"] and q["k"] in (2, 5, 7):
                tracks[q["u"]].append((q["box"][3] - q["box"][1], tone[0], tone[2]))
    colors = {}
    for uid, samples in tracks.items():
        if len(samples) < 10:
            continue
        _, body, glass = np.asarray(sorted(samples)[-22:]).T
        if np.percentile(body, 20) > 125:
            colors[uid] = "pearl"
        elif np.percentile(body, 80) < 57 and np.median(glass) < 60:
            colors[uid] = "charcoal"
        elif np.median(body - glass) > 36:
            colors[uid] = "silver"
    for row in rows:
        for a in row["a"]:
            if len(a) == 9 and a[0] in colors:
                a.append(colors[a[0]])
