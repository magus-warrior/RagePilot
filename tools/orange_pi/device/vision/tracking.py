"""Timestamp-aware two-stage association. Only detections observed now leave the tracker."""

from dataclasses import dataclass

import numpy as np


def overlap(a, b):
    # IoU compares four scalars per box. Avoid creating arrays for every
    # pair in suppression and association.
    x0, y0, x1, y1 = a
    u0, v0, u1, v1 = b
    width = min(x1, u1) - max(x0, u0)
    if width <= 0:
        return 0.0
    height = min(y1, v1) - max(y0, v0)
    if height <= 0:
        return 0.0
    area = width * height
    return area / max(1e-9, (x1 - x0) * (y1 - y0) + (u1 - u0) * (v1 - v0) - area)


def similarity(predicted, previous, box):
    # A brief reversal can place the measurement behind the prediction.
    # Consider the last observed box too, with a penalty for a shape change.
    wh = previous[2:] - previous[:2]
    other = box[2:] - box[:2]
    shape = (min(wh[0], other[0]) / max(wh[0], other[0])) * (min(wh[1], other[1]) / max(wh[1], other[1]))
    if shape < 0.4:
        return 0.0
    q = max(overlap(predicted, box), 0.85 * overlap(previous, box))
    return q * (0.5 + 0.5 * shape)


def assignment(cost):
    """Minimum-cost row assignment, with at least as many columns as rows."""
    n = len(cost)
    if not n:
        return []
    m = len(cost[0])
    if n > m or any(len(row) != m for row in cost):
        raise ValueError('Invalid matrix')
    u, v = [0.0] * (n + 1), [0.0] * (m + 1)
    owner = [0] * (m + 1)
    for i in range(1, n + 1):
        owner[0] = i
        dist = [float('inf')] * (m + 1)
        back, seen = [0] * (m + 1), [False] * (m + 1)
        j = 0
        while owner[j]:
            seen[j] = True
            row = owner[j]
            delta = float('inf')
            for col in range(1, m + 1):
                if seen[col]:
                    continue
                reduced = cost[row - 1][col - 1] - u[row] - v[col]
                if reduced < dist[col]:
                    dist[col], back[col] = reduced, j
                if dist[col] < delta:
                    delta, next_col = dist[col], col
            for col in range(m + 1):
                if seen[col]:
                    u[owner[col]] += delta
                    v[col] -= delta
                else:
                    dist[col] -= delta
            j = next_col
        while j:
            owner[j] = owner[back[j]]
            j = back[j]
    return [(row - 1, col - 1) for col, row in enumerate(owner) if row and col]


@dataclass(slots=True)
class Track:
    ident: int
    cls: int
    box: np.ndarray
    velocity: np.ndarray
    last_ns: int
    score: float

    def predict(self, stamp):
        return self.box + self.velocity * ((stamp - self.last_ns) / 1e9)

    def observe(self, stamp, score, box):
        dt = (stamp - self.last_ns) / 1e9
        self.velocity = 0.5 * self.velocity + 0.5 * (box - self.box) / dt
        self.last_ns, self.box, self.score = stamp, box, score


class Tracker:
    """High-score global assignment followed by low-score rescue. No weak births."""

    def __init__(self, max_interval_ns=250_000_000):
        self.active = {}
        self.serial = 0
        self.last = None
        self.max_interval_ns = max_interval_ns
        self.weak_matches = 0

    def update(self, stamp, detections):
        if self.last is not None and not 0 < stamp - self.last <= self.max_interval_ns:
            self.active.clear()
        self.last = stamp
        result = {}
        remaining = dict(self.active)
        births = []
        for weak in (False, True):
            band = [(k, s, b) for k, s, b in detections if s >= 0.1 and (s < 0.25) == weak]
            tracks = list(remaining.values())
            cost = []
            for t in tracks:
                estimate = t.predict(stamp)
                quality = [similarity(estimate, t.box, b) if k == t.cls else 0.0 for k, _, b in band]
                # A dedicated dummy column per track allows every row to decline.
                cost.append([1 - q if q >= 0.18 else 2.0 for q in quality] + [0.821] * len(tracks))
            matched = set()
            for i, j in assignment(cost) if band else []:
                if j >= len(band):
                    continue
                t = tracks[i]
                _, score, box = band[j]
                t.observe(stamp, score, box)
                result[t.ident] = remaining.pop(t.ident)
                matched.add(j)
                self.weak_matches += int(weak)
            if not weak:
                births = [det for j, det in enumerate(band) if j not in matched]
        for cls, score, box in births:
            self.serial += 1
            result[self.serial] = Track(self.serial, cls, box, np.zeros(4), stamp, score)
        self.active = result
        return {i: t.cls for i, t in result.items()}
