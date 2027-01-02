"""Offline reconstruction of approaching vehicles in an unmarked aisle."""

import math
import numpy as np
from lot import smooth, wrap


def approaching_fit(groups):
    # Seed on a repeated pair of headlamps and substantial growth. Rejoin
    # only an unambiguous successor or predecessor close in time, ray and
    # apparent scale. A reused tracker ID alone is insufficient.
    fits = {}
    owner = {}
    spans = {}
    for key, V in sorted(groups.items(), key=lambda x: -len(x[1])):
        if key in owner or len(V) < 10 or sum(v.head for v in V) < 4:
            continue
        if max(v.h for v in V) < 0.065 or np.median(
            [v.h for v in V[-4:]]
        ) < 1.35 * np.median([v.h for v in V[:4]]):
            continue
        track = [key]
        for reverse in (False, True):
            while True:
                edge = groups[track[0]][0] if reverse else groups[track[-1]][-1]
                candidates = []
                for k, G in groups.items():
                    if k in owner or k in track or len(G) < 2:
                        continue
                    other = G[-1] if reverse else G[0]
                    a, b = (other, edge) if reverse else (edge, other)
                    if not 0 <= b.i - a.i <= 5:
                        continue
                    if not (
                        0.72 < b.h / a.h < 1.55 and abs(wrap(b.angle - a.angle)) < 0.055
                    ):
                        continue
                    if k[0] != key[0] and (
                        len(G) < 6 or b.h < 0.055 or G[-1].h < 1.3 * G[0].h
                    ):
                        continue
                    candidates.append(k)
                if len(candidates) != 1:
                    break
                if reverse:
                    track.insert(0, candidates[0])
                else:
                    track.append(candidates[0])
        samples = [v for k in track for v in groups[k]]
        frames = np.arange(samples[0].i, samples[-1].i + 1, 2)
        inds = [v.i for v in samples]
        depth = []
        for v in samples:
            h = 1.48 / v.h
            r = v.q.get("rg") or h
            depth.append(0.75 * h + 0.25 * np.clip(r, 0.72 * h, 1.28 * h) + 2.3)
        z = smooth(inds, depth, frames, 19, 1.5)
        # Estimate relative to the image centre. On a partially visible
        # vehicle the inside edge and car width replace the clipped centre.
        positions = []
        for v in samples:
            x = z[(v.i - frames[0]) // 2]
            y = x * v.mid
            if v.q["cut"]:
                if v.mid < 0:
                    y = min(y, v.r * (x - 2.3) - 1.0)
                else:
                    y = max(y, v.l * (x - 2.3) + 1.0)
            positions.append(v.point(x, y / x))
        path = np.stack(
            [smooth(inds, col, frames, 18, 0.40) for col in np.array(positions).T], 1
        )
        # Direction anchored by headlamp evidence. Limit the contribution
        # of a noisy range derivative to the heading.
        drift = np.gradient(path, axis=0)
        ray = (
            smooth(inds, np.unwrap([v.angle for v in samples]), frames, 14, 0.02)
            + math.pi
        )
        yaw = (
            ray
            + np.clip(wrap(np.arctan2(drift[:, 1], drift[:, 0]) - ray), -0.54, 0.54)
            * 0.72
        )
        yaw = smooth(frames, yaw, frames, 15, 0.075)
        poses = {int(i): (p, float(a)) for i, p, a in zip(frames, path, yaw)}
        for k in track:
            fits[k] = (poses, "charcoal", 1, 1)
            owner[k] = key
        spans[key] = (track, frames[0], frames[-1])
    return fits, owner, spans
