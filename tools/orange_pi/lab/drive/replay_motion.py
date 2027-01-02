"""Extra motion and lamp evidence for the offline 3D display. No input to vehicle controls."""
from collections import defaultdict
from math import atan2, cos, sin, pi
import numpy as np


def edge_rate(history):
    """Measure motion from the range and inside edge of a partially visible vehicle."""
    if len(history) < 5 or history[-1][0] - history[0][0] < .38:
        return None
    # A fixed object ordinarily slides out of view as we pass. Require the visible
    # edge to move inwards and the measured contact to advance in world coordinates.
    rates, spread = [], []
    for j, (t, x, u) in enumerate(history):
        for later, contact, edge in history[j+3:]:
            rates.append((contact - x) / (later - t))
            spread.append((edge - u) / (later - t))
    speed = float(np.median(rates))
    if 2 < speed < 45 and np.percentile(rates, 25) > 1.2 and np.median(spread) > .007:
        return speed
    return None


def recover_motion(obs):
    """Supply missing motion votes in a straight lane. Consume current and earlier rows only."""
    ego = np.array(obs['ego'])
    history = defaultdict(list)
    active = {}
    trace = []
    for row in obs['rows']:
        i = row['i']
        t = i / 20
        yaw = ego[i, 2]
        for q in row['t']:
            if q['k'] not in (2, 5, 7):
                continue
            uid = q['u']
            x0, y0, x1, y1 = q['box']
            side = -1 if x0 < .01 else 1 if x1 > .99 else 0
            if not (q['seen'] and q.get('rg') and q.get('rd') and q.get('r') and 3 < q['rg'] < 22
                    and .01 < y0 < y1 < .97 and not q['hid'] and max(row['p']) > .20
                    and abs(q['rg'] - q['rd']) < max(1.5, .25 * q['rg'])):
                history.pop(uid, None)
                active.pop(uid, None)
                continue
            h = history[uid]
            h[:] = [a for a in h if t - a[0] < .71]
            if h and (t - h[-1][0] > .16 or h[-1][4] != q['det'] or (side and h[-1][3] != side)):
                h.clear()
                active.pop(uid, None)
            # Let a partial observation pair with a newly complete box only if
            # this same track had an observed edge in the current measurement span.
            if not side and not any(a[5] for a in h):
                active.pop(uid, None)
                continue
            direction = side or h[-1][3]
            inner = x1 if direction == -1 else 1 - x0
            h.append((t, i, inner, direction, q['det'], bool(side), q['r']))
            if abs(ego[i, 2] - ego[h[0][1], 2]) >= .05:
                active.pop(uid, None)
                continue
            forward = np.array([cos(yaw), sin(yaw)])
            speed = edge_rate([(time, float(ego[j, :2] @ forward) + r, u)
                               for time, j, u, _, _, _, r in h])
            if speed is not None:
                active[uid] = (t, speed)
            if q['mv'] or uid not in active:
                continue
            last, speed = active[uid]
            if t - last > .35:
                continue
            q.update(mv=1, v=(speed * forward).tolist())
            trace.append((i, uid, speed))
    return trace


def reject_glare(obs, cues, lamps):
    """Two strong red lamps on a close car make a white reflection ambiguous."""
    changed = []
    for row in obs['rows']:
        i = row['i']
        frame = cues.get(str(i), {})
        for q in row['t']:
            key = str(q['det'])
            pair = lamps[i].get(key)
            if (not q['seen'] or q['hid'] or q['cut'] or q['k'] not in (2, 5, 7)
                    or not pair or frame.get(key) != 'head' or q['box'][2] - q['box'][0] < .18):
                continue
            (left, right, aligned), (wl, wr, _) = pair
            if aligned and min(left, right) >= 7 and left + right > .25 * (wl + wr):
                # Abstain here. A mixed vote alone does not prove which end is visible.
                del frame[key]
                changed.append((i, q['u']))
    return changed


def facing_for_replay(rows, obs, motion):
    """Use a later departure to orient an unsigned clipped track in recorded playback only."""
    moving = {(i, uid) for i, uid, speed in motion}
    future = {}
    flips = []
    for row, inputs in reversed(list(zip(rows, obs['rows'], strict=True))):
        i = row['i']
        tracks = {q['u']:q for q in inputs['t']}
        for a in row['a']:
            uid = a[0]
            q = tracks[uid]
            if a[1] not in (2, 5, 7) or not q['cut'] or not q['seen']:
                future.pop(uid, None)
                continue
            nxt = future.get(uid)
            if nxt and (nxt[0] != i+2 or nxt[1] != q['det']):
                nxt = None
            if (i, uid) in moving and a[5]:
                count = 1 + (nxt[2] if nxt and cos(nxt[3]-a[4]) > .95 else 0)
                future[uid] = (i, q['det'], count, a[4], i)
            elif (nxt and nxt[2] >= 3 and not a[5] and not a[6] and i >= nxt[4]-100
                  and abs(cos(nxt[3]-a[4])) > .95):
                if cos(nxt[3]-a[4]) < 0:
                    a[4] = round(atan2(sin(a[4]+pi), cos(a[4]+pi)), 3)
                    flips.append((i, uid))
                future[uid] = (i, *nxt[1:])
            else:
                future.pop(uid, None)
    return flips
