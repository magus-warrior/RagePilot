"""Camera-first lead and pedestrian review. No commands or collision decisions."""
import json
from pathlib import Path

from direction import lamp_vote
from map_scene import inside_vehicle, position
from smooth import paired_riders, stabilize


def at(points, x):
  for (a, u, *_), (b, v, *_) in zip(points, points[1:]):
    if a <= x <= b and b > a:
      return u+(v-u)*(x-a)/(b-a)
  return None


def corridor(scene, x):
  """A model path can stop at the next car. Never extend its last heading."""
  if not scene:
    return None
  road = scene['road']
  y = at(road['path'], x)
  if y is not None:
    return 'path', y, 1.
  if min(scene.get('left') or 0, scene.get('right') or 0) >= .6 and len(road['lines']) == 2:
    left, right = [at(line, x) for line in road['lines']]
    if left is not None and right is not None and 2.5 <= right-left <= 4.5:
      return 'lane', (left+right)/2, (right-left)/2
  return None


def camera_car(scene, objects, lamps, front=()):
  """No access to recorded lead data. Centered at short range is a weaker cue."""
  candidates = []
  for o in objects:
    ident, kind, score, l, t, r, b, _, consecutive, p = o
    if not (p and consecutive and kind in (2, 5, 7) and score >= .55):
      continue
    x, y = p[:2]
    ratio = (r-l)*1928/((b-t)*1208)
    if not .55 <= ratio <= 1.9 or not 1.1 <= (r-l)*1928*x/2648 <= 3.3:
      continue
    ref = corridor(scene, x)
    if not ref and x <= 12:
      ref = 'center', 0., 0.
    # A strong white pair without paired red is evidence against a rear view.
    color = lamps.get(str(ident))
    if color and not color[0][2]:
      red, white = color
      dominant = max(white[:2]) >= 30 and sum(white[:2]) > 2*(sum(red[:2])+1)
      if lamp_vote(color) == 'front' or (str(ident) in front and dominant):
        continue
    if ref and abs(y-ref[1]) <= .95:
      candidates.append((x, ident, ref[0], o))
  candidates.sort()
  if not candidates or len(candidates) > 1 and candidates[1][0]-candidates[0][0] < 2.5:
    return None
  _, _, cue, obj = candidates[0]
  return obj, cue


def agreement(car, record):
  """Approximate consistency only. Compare at the mesh reference used in radard.py."""
  if not record:
    return 'unknown'
  if record['source'] == 'none':
    return 'camera' if car else 'empty'
  if not car:
    return 'record'
  x, y = car[0][9][:2]
  if abs(x-(record['gap']+1.52)) <= max(1.7, .20*x) and abs(y-record['right']) <= 1:
    return 'both'
  return 'different'


def same(a, b):
  if a[1] != b[1]:
    return False
  x, y, w, h = a[3:7]
  l, t, r, d = b[3:7]
  return (min(h, d)-max(y, t) >= .5*min(h-y, d-t)
          and abs(x+w-l-r)/2 < .5*max(w-x, r-l))


def distinct(preferred, extras):
  selected = list(preferred)
  accepted = []
  for obj in sorted(extras, key=lambda o: -o[2]):
    if not any(same(obj, seen) for seen in selected):
      accepted.append(obj)
      selected.append(obj)
  return accepted


def lower_corner(obj, objects):
  """A box attached to the wheel area lacks a separate ground contact.

  Keep the image observation. A partly hidden person is possible here.
  """
  if obj[1] != 0:
    return False
  l, t, r, b = obj[3:7]
  for _, kind, score, left, top, right, bottom, *_ in objects:
    if kind not in (2, 5, 7) or score < .55:
      continue
    w, h = right-left, bottom-top
    u = (l+r)*.5
    overlap = min(right, r)-max(left, l)
    corner = min(abs(u-left), abs(u-right)) <= .18*w
    low = t >= top+.20*h and b-t <= .82*h and bottom-.20*h <= b <= bottom+.12*h
    # A narrow box wholly embedded along one edge of a front or rear
    # vehicle profile can span its full height, including the tire below.
    embedded = (left <= l < r <= right and top <= t < b <= bottom
                and min(u-left, right-u) < w/3 and r-l <= .35*w
                and w*1928 < 1.9*h*1208 and left > .003 and right < .997)
    if (overlap >= .35*(r-l) and corner and low) or embedded:
      return True
  return False


def contact(pose, obj, objects):
  if not pose or inside_vehicle(obj, objects) or lower_corner(obj, objects):
    return None
  return position(pose, obj)


def observe(raw, pose, objects, history):
  """New IDs are negative and distinct across the overlapping views."""
  current, accepted = {}, []
  for tile, items in enumerate(raw):
    for ident, kind, score, *box in items:
      if kind not in (0, 1) or score < .35:
        continue
      key = -(2*ident+tile)
      prior = history.get(key, [])
      current[key] = prior[-3:]+[score]
      if len(prior) < 1 or max(current[key]) < .5:
        continue
      obj = [key, kind, score, *box]
      pos = contact(pose, obj, objects)
      # Two crop hits are useful in camera review. Require a third before
      # accepting a standalone projection without full-image corroboration.
      if len(prior) == 1 and not any(same(obj, o) for o in objects):
        pos = None
      accepted.append([*obj, '', True, pos])
  history.clear()
  history.update(current)
  return distinct([], accepted)


def describe(person, car, scene):
  """Preserve lateral and longitudinal evidence separately, even with a lead."""
  p = person[9]
  result = {'id': person[0], 'side': 'unknown', 'order': 'unknown'}
  if not p:
    return result
  x, y, near, far = p
  result['x'] = x
  result['y'] = y
  # Require the same lateral relationship over the contact range. The half
  # box width plus a margin covers the person's extent at estimated depth.
  radius = .20+(person[5]-person[3])*1928*x/(2*2648)
  checks = []
  for forward in (near, x, far):
    ref = corridor(scene, forward)
    if not ref:
      break
    cue, middle, half = ref
    delta = y*forward/x-middle
    checks.append((cue, 'right' if delta > half+radius else 'left' if delta < -half-radius else 'overlap'))
  if len(checks) == 3 and len(set(checks)) == 1:
    result['cue'], result['side'] = checks[0]
  if car:
    obj, _ = car
    _, _, lo, hi = obj[9]
    # Include a vehicle-length allowance for a rear contact. A footpoint
    # inside the candidate box has no reliable order relative to that car.
    u = (person[3]+person[5])/2
    if obj[3] <= u <= obj[5] and obj[4] <= person[6] <= obj[6]:
      result.update(order='hidden', side='unknown')
    elif far+1 < lo:
      result['order'] = 'closer'
    elif obj[1] == 2 and near > hi+6:
      result['order'] = 'beyond'
  return result


class EdgeHistory:
  """Remember an actual loss near the same car. Never extrapolate a hidden person."""
  def __init__(self):
    self.last = None
    self.tracks = {}
    self.index = None

  def update(self, index, car, boxes, people):
    vehicle = car[0] if car else None
    if index != self.index:
      self.tracks = {}
      self.last = None
    self.index = index+1
    if not vehicle or self.last and self.last[0] != vehicle[0]:
      self.last = None
    active = {}
    if vehicle:
      for o, p in zip(boxes, people, strict=True):
        if p['order'] != 'beyond':
          continue
        u = (o[3]+o[5])*.5
        offset = u-vehicle[5] if u > vehicle[5] else vehicle[3]-u
        key = (vehicle[0], o[0], u > vehicle[5])
        previous = self.tracks.get(key, [])
        active[key] = previous[-9:]+[offset]
        # Image movement relative to this silhouette, not world velocity.
        approaching = (len(previous) >= 5 and previous[0]-offset > .009
                       and sum(a > offset for a in previous) >= len(previous)*.7)
        if approaching:
          p['toward'] = True
        if self.last and (key[2] != self.last[2] or offset > .065):
          self.last = None
        if approaching and 0 < offset < .055:
          self.last = vehicle[0], index, key[2]
    self.tracks = active
    if self.last and not any(p['order'] in ('beyond', 'closer') for p in people):
      return index-self.last[1]
    return None


def overlay(frame, tiles):
  """Add only current extra observations. The original display remains selectable."""
  current = [o for o in tiles['smooth'] if not o[11]]
  base = [o for o in frame['smooth'] if o[1] in (0, 1)]
  # A raw-only full-image box must not suppress a fitted crop contact.
  add = distinct([o for o in base if o[9]], [o for o in current if o[9]])
  base = [o for o in base if o[9] or not any(same(o, b) for b in add)]
  omit = [o[0] for o in frame['smooth'] if o[1] in (0, 1) and o not in base]
  add += distinct(base+add, [o for o in current if not o[9]])
  # Use the existing rider association on both sources. Only copies may change.
  combined = dict(smooth=[o.copy() for o in base+add], objects=frame['objects']+tiles['objects'])
  paired_riders(combined)
  pairs = {k: v for k, v in combined.get('riders', {}).items() if k < 0 or v < 0}
  return dict(omit=omit, extra=[o for o in combined['smooth'] if o[0] < 0],
              raw=distinct(frame['objects'], tiles['objects']), riders=pairs)


def attach(frames, scenes, lamps, leads, zoom, sampled=False):
  if len(zoom) != len(frames) or len(lamps) != len(frames):
    raise ValueError('Missing view or frame')
  tiles, history = [], {}
  last_key = None
  edge = [EdgeHistory(), EdgeHistory()]
  for i, (f, row, colors) in enumerate(zip(frames, zoom, lamps, strict=True)):
    views = row['views']
    full = [[o[0], o[1], round(o[2], 3), *(round(v, 5) for v in o[3:7])] for o in views[0]]
    if row['frame'] != i or len(views) != 3 or full != [o[:7] for o in f['objects']]:
      raise ValueError(f'Mismatched original image at frame {i}')
    if i in scenes:
      last_key = i
    key = last_key if last_key is not None and i-last_key <= 3 else None
    scene = scenes.get(key)
    pose = scene['road'].get('pose') if scene else None
    # Never take future scene samples or use offline fitted boxes for evidence.
    objects = []
    for o in f['objects']:
      pos = contact(pose, o, f['objects'])
      objects.append([*o[:9], pos])
    additional = observe(views[1:], pose, objects, history)
    tiles.append({'objects': additional})
    # When a headlight drops out on a turn, use recent paired white
    # observations only while this same ID still has white-dominant light.
    front = {k for k in colors if sum(lamp_vote(m.get(k)) == 'front' for m in lamps[max(0, i-10):i]) >= 2}
    car = camera_car(scene, objects, colors, front)
    lead_key = key if sampled else i
    record = leads.get(str(lead_key))
    uncertain = [o[0] for o in objects+additional if lower_corner(o, objects)]
    result = dict(lead=record, agreement=agreement(car, record), reference=key, uncertain=uncertain,
                  sample=lead_key if record else None)
    if car:
      result.update(car=car[0][0], distance=car[0][9][0], cue=car[1])
    base = [o for o in objects if o[1] == 0 and o[2] >= .4 and o[8]]
    merged = base+distinct(base, [o for o in additional if o[1] == 0])
    for label, boxes, tracker in zip(('full', 'detail'), (base, merged), edge, strict=True):
      people = [describe(o, car, scene) for o in boxes]
      lost = tracker.update(i, car, boxes, people)
      result[label] = dict(people=people, lost=lost)
    f['study'] = result
  stabilize(tiles)
  for f, tile in zip(frames, tiles, strict=True):
    f['study'].update(overlay(f, tile))


def analyze(frames, scenes, lamps):
  if not Path('zoom.json').is_file():
    return
  leads = json.loads(Path('leads.json').read_bytes())
  results = json.loads(Path('zoom.json').read_bytes())
  attach(frames, scenes, lamps, leads, results['frames'], sampled=Path('plan.json').is_file())
