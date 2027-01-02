"""Review-only cue for a broadside vehicle spanning the current heading.

No path extrapolation, lead substitution or collision prediction. The central
bearing comes from calibration. Camera observations only, in increasing order.
"""

from statistics import median
import math


def slopes(pose, box):
    """Horizontal extent in right metres per forward metre at the camera."""
    roll, pitch, yaw, _ = pose
    l, t, r, b = box
    v = ((b + t) / 2 - 0.5) * 1208 / 2648
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))

    def ray(u):
        x = (u - 0.5) * 1928 / 2648
        a = cy + sy * x
        return (cr * (cy * x - sy) + sr * (sp * a + cp * v)) / (cp * a - sp * v)

    return ray(l), ray(r)


def measure(row, q):
    if not (
        row.get("ok")
        and q["seen"]
        and q["k"] in (2, 7)
        and not (q["hid"] or q["cut"])
        and q["age"] == 0
    ):
        return None
    l, t, r, b = q["box"]
    if not (0.01 < l < r < 0.99 and 0.01 < t < b < 0.98 and b - t > 0.04):
        return None
    left, right = slopes(row["pose"], q["box"])
    ratio = (r - l) * 1928 / ((b - t) * 1208)

    # Only the angular overlap with the strip +/-0.9 m about our heading
    # is tested. Require overlap at both short and long body size estimates.
    def shared(length):
        distance = length / (right - left)
        return min(0.90, distance * right) - max(-0.90, distance * left)

    return ratio, r - l, min(shared(4.0), shared(5.5))


def transverse(history):
    """Motion normal to the latest viewing ray, after removing our own motion.
    An ego turn by itself can sweep a stationary car straight across the image.
    Require a consistent signed displacement at both size bounds.
    """
    if len(history) < 3:
        return 0
    i, p, angle, scale = history[-1]
    sn, cs = math.sin(angle), math.cos(angle)
    # A change below the precision of the fitted silhouette cannot
    # establish lateral motion. The angular uncertainty of two pixels
    # at preview scale grows with distance, even for a perfect ego yaw.
    # Use a displacement over the full recent baseline as well as the
    # median. This rejects a single final box expanding toward one side.
    rates = []
    first, orig, initial, m0 = history[0]
    if abs(scale - m0) > 0.15 * m0:
        return 0
    for length in (4.0, 5.5):
        values = []
        for j, o, a, m in history[:-1]:
            d = (
                (p[1] - o[1]) * cs
                - (p[0] - o[0]) * sn
                + length * m * math.sin(angle - a)
            )
            values.append(20 * d / (i - j))
        baseline = (i - first) / 20
        margin = 2 * 1928 / (526 * 2648) * length * m0
        if abs(values[0]) * baseline <= margin + 0.2 * baseline:
            return 0
        if values[0] * median(values) <= 0:
            return 0
        rates.append(median(values))
    if max(abs(v) for v in rates) > 10:
        return 0
    return 1 if min(rates) > 0.40 else -1 if max(rates) < -0.40 else 0


def cues(obs):
    """3 consecutive strong observations to enter. Stop on loss of evidence.
    The weaker geometric threshold is used only on the same observed track.
    Duplicate source frames cannot count twice. Never read later samples.
    """
    history = {}
    result = {}
    prev = -1
    for row in obs["rows"]:
        i = row["i"]
        if i <= prev:
            raise ValueError("Expected distinct increasing camera frames")
        if i - prev != 2:
            history.clear()
        prev = i
        out = result[i] = []
        updated = {}
        if i < 2:
            continue
        a, b = obs["ego"][i - 2], obs["ego"][i]
        speed = math.hypot(b[0] - a[0], b[1] - a[1]) * 10
        if not (
            0.45 < speed < 7 and abs(math.remainder(b[2] - a[2], math.tau)) < 0.027
        ):
            history.clear()
            continue
        for q in row["t"]:
            val = measure(row, q)
            if val is None:
                continue
            ratio, span, overlap = val
            key = (q["u"], q["det"])
            samples, active = history.get(key, ([], False))
            if (
                ratio >= (1.85 if active else 2.10)
                and span >= (0.125 if active else 0.15)
                and overlap >= (0.20 if active else 0.55)
            ):
                l, r = slopes(row["pose"], q["box"])
                bearing = b[2] + math.atan((l + r) * 0.5)
                samples = samples[-6:] + [
                    (i, b, bearing, math.hypot(1, (l + r) * 0.5) / (r - l))
                ]
                active = active or bool(transverse(samples))
                updated[key] = samples, active
                if active:
                    out.append(q["u"])
        history = updated
    return result
