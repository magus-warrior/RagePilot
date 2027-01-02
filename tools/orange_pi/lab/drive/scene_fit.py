"""Fuse the parking-lot visual fits into the recorded player."""

import math
import numpy as np
from across import slopes
from lot import initial, row_fit, independent_segments
from lights_fit import approaching_fit


def triangulate(obs, pairs):
    poses = {r["i"]: r["pose"] for r in obs["rows"]}
    A = []
    b = []
    for i, u in pairs:
        x, y, yaw = obs["ego"][i]
        k = slopes(poses[i], [u / 964, 0.5, u / 964, 0.5])[0]
        a = yaw + math.atan(k)
        m, n = -math.sin(a), math.cos(a)
        A.append([m, n])
        b.append(m * x + n * y)
    if len(A) < 3 or np.linalg.cond(A) > 60:
        raise ValueError("Insufficient parallax")
    p = np.linalg.lstsq(A, b, rcond=None)[0]
    if np.max(np.abs(A @ p - b)) > 0.48:
        raise ValueError("Inconsistent landmark observations")
    return np.round(p, 3).tolist()


def rebuild(rows, obs, pixels, faces, marks, telemetry, survey=None):
    if pixels["video"] != marks["video"]:
        raise ValueError("Landmarks from another recording")
    groups, flags, fits, axis = initial(obs, pixels["frames"], faces)
    fits.update(row_fit(groups, axis))
    approaching, owner, spans = approaching_fit(groups)
    fits.update(approaching)
    broken = independent_segments(groups, fits)
    fits.update(broken)
    # Keep the original input track provenance. Use the same render identity for
    # an unambiguous handoff. If both supplied a box, use the newer one.
    landmarks = {
        k: triangulate(obs, v) for k, v in marks.items() if isinstance(v, list)
    }
    rows[0]["landmarks"] = landmarks

    def pedal(j):
        q = telemetry.get(str(j)) or {}
        # Display sampled driver inputs, independent of perception evidence.
        if q.get("brake_pressed") is None or q.get("gas_pressed") is None:
            return None
        return "brake" if q["brake_pressed"] else "gas" if q["gas_pressed"] else "off"

    for r, raw in zip(rows, obs["rows"], strict=True):
        i = r["i"]
        if raw["i"] != i:
            raise ValueError("Mismatched frame")
        r["pedal"] = [pedal(i), pedal(i + 1)]
        seen = {q["u"]: q for q in raw["t"]}
        actors = []
        frame = {}
        for a in r["a"]:
            uid = a[0]
            q = seen[uid]
            key = uid, q["det"]
            if key in fits:
                poses, kind, moving, signed = fits[key]
                if key in owner:
                    root = owner[key]
                    if i > max(poses):
                        continue
                    if any(
                        k != key
                        and k in approaching
                        and groups[k][0].i >= groups[key][0].i
                        and groups[k][0].i <= i
                        for k in spans[root][0]
                    ):
                        continue
                    a[0] = root[0]
                if key in broken or key in owner:
                    a[0] = 10000 + (owner.get(key, key)[1])
                j = min(max(i, min(poses)), max(poses))
                p, yaw = poses[j]
                a[2:7] = [
                    round(float(p[0]), 3),
                    round(float(p[1]), 3),
                    round(float(yaw), 4),
                    moving,
                    signed,
                ]
                a.append(kind)
            if uid in flags[i]:
                frame[str(a[0])] = q["box"]
            actors.append(a)
        r["a"] = actors
        if frame:
            r["across"] = frame
    if survey is not None:
        from parking import apply_survey
        apply_survey(rows, obs, groups, survey, marks["video"])
    return rows
