"""Recorded cross traffic. Preserve the visual cue when other sensors cannot substantiate it.
No extrapolation, future ego course, fitted vehicle, pedal, lead or control inputs.
"""
from hashlib import sha256
import base64
import json
import math
import zlib
import numpy as np
if __package__:
    from .across import cues, slopes
else:
    from across import cues, slopes

MAX_PATH_NS = 150_000_000
STEP = 2  # input camera is 20 Hz, detection review is 10 Hz
HALF = .9  # lateral half-width for the geometry sensitivity check


def bind(folder, clip, source):
    payload = json.loads((folder / (clip + '.json')).read_bytes())
    if (payload['clip'] != clip or payload['obs'] != sha256(source.read_bytes()).hexdigest()):
        raise ValueError('Different drive or observation file')
    return payload['rows']


def decode_mask(label):
    if not label:
        return None
    raw = zlib.decompress(base64.b64decode(label, validate=True))
    if len(raw) != 384 * 640 // 8:
        raise ValueError('Wrong road label dimensions')
    return np.unpackbits(np.frombuffer(raw, np.uint8)).reshape(384, 640)


def rotate(p, angle):
    c, s = math.cos(angle), math.sin(angle)
    return p @ np.array([[c, s], [-s, c]])


def forecast(row, ego, now, publication):
    """Bring the last measured path to this camera's origin. Stop at the actual endpoint."""
    i, k = row['i'], row['key']
    if (not now or not publication or not 0 <= now - publication <= MAX_PATH_NS
            or not 0 <= k <= i or i-k > 3 or (i == k) != (now == publication)):
        return None
    pts = np.asarray(row.get('path', []), float)
    if pts.ndim != 2 or pts.shape[1] < 2 or len(pts) < 2:
        return None
    old, current = ego[k], ego[i]
    path = rotate(rotate(pts[:, :2], old[2]) + old[:2] - current[:2], -current[2])
    if not np.isfinite(path).all() or not np.all(np.diff(path[:,0]) > 0):
        return None
    return path


def overlap(path, left, right, lo, hi):
    """Test the entire estimate interval at all segment ends, including interior line crossings."""
    if path is None:
        return 'unknown'
    x, y = path.T
    if x[0] > lo or x[-1] < hi:
        return 'short'
    points = np.r_[lo, x[(lo < x) & (x < hi)], hi]
    mid = np.interp(points, x, y)
    # Intersection requires BOTH linear inequalities to hold at each position.
    a = right*points - mid + HALF
    b = mid + HALF - left*points
    if min(a.min(), b.min()) > .1:
        return 'overlap'
    if a.max() < -.1 or b.max() < -.1:
        return 'outside'
    return 'mixed'


def road(row, mask, path, near):
    """Same-image road support up to 2 m before the nearer range, capped at the path end.
    Exclude unobserved locations, image borders, car and pedestrian boxes. Require
    sufficient visible samples across all three strips. Never fill a hidden area.
    """
    unknown = dict(road='unknown', coverage=None, surface=None)
    if mask is None or path is None:
        return unknown
    end = min(near - 2, path[-1,0])
    ahead = np.arange(max(4.5, path[0,0]), end, .25)
    if len(ahead) < 12:
        return unknown
    x = np.repeat(ahead, 3)
    y = np.interp(x, *path.T) + np.tile([-.7, 0., .7], len(ahead))
    r, p, a, h = row['pose']
    sr, sp, sa = map(math.sin, (r, p, a))
    cr, cp, ca = map(math.cos, (r, p, a))
    # Use the same pinhole camera as the road model, on the local ground plane.
    side, down = cr*y-sr*h, sr*y+cr*h
    forward, vertical = cp*x+sp*down, cp*down-sp*x
    optical = ca*forward-sa*side
    u = .5 + (sa*forward+ca*side)/optical*2648/1928
    v = .5 + vertical/optical*2648/1208
    px, py = np.floor(u*640).astype(int), np.floor(v*400-28).astype(int)
    seen = (optical>0) & (px>=2) & (px<638) & (py>14) & (py<370)
    for q in row['t']:
        if q['seen'] and q['age']==0 and q['k'] in (0,1,2,3,5,7):
            l,t,r,b = q['box']
            seen &= ~((l-.006<=u)&(u<=r+.006)&(t-.006<=v)&(v<=b+.006))
    coverage = float(seen.mean())
    visible = seen.reshape(-1,3)
    ratio = float(mask[py[seen],px[seen]].mean()) if seen.any() else None
    state = 'unknown'
    if coverage >= .65 and visible.mean(0).min() >= .5:
        state = 'supported' if ratio >= .8 else 'mixed'
    return dict(road=state, coverage=round(coverage,3),
                surface=round(ratio,3) if ratio is not None else None)


def valid(d):
    return type(d) in (int,float) and math.isfinite(d) and 0 < d <= 60


def assess(row, q, path, mask):
    d, g = q.get('rd'), q.get('rg')
    out = dict(depth=d if valid(d) else None, contact=g if valid(g) else None,
               pathEnd=round(float(path[-1,0]),2) if path is not None else None,
               path='unknown', road='unknown', coverage=None, surface=None, distance='unknown')
    if not valid(d) or not valid(g):
        return out
    left, right = slopes(row['pose'], q['box'])
    # Combined bracket covers both near-face estimates AND the earlier span
    # sensitivity test. No weighted midpoint can hide a disagreement.
    near, far = min(d,g), max(d,g)
    lo, hi = min(near,4/(right-left)), max(far,5.5/(right-left))
    out.update(road(row, mask, path, near))
    out.update(path=overlap(path,left,right,lo,hi), lo=round(lo,2), hi=round(hi,2))
    # Replay thresholds, not calibrated errors. Check both absolute and relative differences.
    delta = round(far-near, 6)
    out['distance'] = ('close' if delta <= min(2., .1*near) else
                       'borderline' if delta <= min(2.5, .125*near) else 'apart')
    return out


def advance(result, previous, publication):
    """3 consecutive current matches, with a separate requirement on fresh path publications."""
    run, corridor, first = previous or (0, 0, None)
    # Use the wider band only after entry, never to start a match or extend
    # path evidence on its own. Missing estimates drop it on this update.
    match = result['distance']=='close' or (run>=3 and result['distance']=='borderline')
    context = match and result['road']=='supported'
    full = result['distance']=='close' and context and result['path']=='overlap'
    run = run + 1 if match else 0
    corridor = corridor + 1 if full else 0
    if corridor <= 1:
        first = publication if full else None
    result['rangeMatch'] = run >= 3
    result['joint'] = bool(corridor >= 3 and first is not None and publication > first)
    result['state'] = ('overlap' if result['joint'] else 'approach' if context and run>=3
                       else 'range' if run>=3 else 'camera')
    return run, corridor, first


def review(obs, records, flags=None):
    """One result per current actor. Fixed-input replay. Identity, visibility or time gaps reset evidence."""
    flags = cues(obs) if flags is None else flags
    prev, last, cache = -1, None, {}
    for r, (i, k, now, publication, label) in zip(obs['rows'], records, strict=True):
        if i != r['i'] or k != r['key'] or i <= prev:
            raise ValueError('Crossing input frame mismatch')
        if now and last and now <= last:
            raise ValueError('Non-increasing camera publication')
        if i-prev != STEP or not last or not now or not 50_000_000 <= now-last <= 150_000_000:
            cache.clear()
        prev, last = i, now
        results, update, path = {}, {}, None
        if flags[i]:
            path = forecast(r, obs['ego'], now, publication)
            mask = decode_mask(label)
            for uid in flags[i]:
                q, = [t for t in r['t'] if t['u']==uid]
                if not r.get('ok') or not q['seen'] or q['age'] or q['hid'] or q['cut']:
                    raise ValueError('Stale or occluded camera candidate')
                key = (uid, q['det'])
                x = assess(r,q,path,mask)
                x['source'] = k if path is not None else None
                update[key] = advance(x,cache.get(key),publication)
                results[str(uid)] = x
        cache = update
        yield i, results, path if results else None


def integrate(frames, obs, records):
    for frame, (i, result, path) in zip(frames,review(obs,records),strict=True):
        if frame['i'] != i or frame['e'] != obs['ego'][i]:
            raise ValueError('Different frame or camera pose')
        if set(result) != set(frame.get('across',{})):
            raise ValueError('Crossing display and raw observation differ')
        if result:
            frame['evidence'] = result
            if path is not None:
                frame['forecast'] = path.round(3).tolist()
