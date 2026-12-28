"""Directions for the paired cockpit. No navigation or planner messages are published."""
import hashlib
from bisect import bisect_left, bisect_right
from concurrent.futures import ThreadPoolExecutor
import json
import math

from openpilot.selfdrive.frogpilot.navigation.junctions import angle, fresh, project, segment
from openpilot.selfdrive.frogpilot.navigation.streets import speed

CONTROLS = {'stopSign':'stop', 'trafficSignal':'signal'}


def route_id(raw):
  return hashlib.sha256(raw).hexdigest()


def cues(limit, control, distance, modifier, turn):
  scene = {}
  if speed(limit):
    scene['limit'] = speed(limit)
  if control in CONTROLS and 0 <= distance <= 110:
    scene['control'] = [round(distance, 1), CONTROLS[control]]
  if modifier in ('left', 'right', 'slight left', 'slight right', 'sharp left', 'sharp right', 'uturn') and 0 <= turn <= 110:
    scene['turn'] = [round(turn, 1), modifier]
  return scene


def native(sm, now):
  if not fresh(sm, 'navInstruction', now, 1.5):
    return {}, {}
  nav = sm['navInstruction']
  fp = sm['frogpilotNavigation']
  kind = str(fp.intersectionConditionType) if fresh(sm, 'frogpilotNavigation', now, 1.5) and fp.intersectionConditionValid else ''
  if not all(math.isfinite(v) for v in (nav.maneuverDistance, nav.distanceRemaining, nav.timeRemaining)):
    return {}, {}
  detail = dict(instruction=nav.maneuverPrimaryText[:140], distance=round(nav.maneuverDistance),
                remaining=round(nav.distanceRemaining), seconds=round(nav.timeRemaining))
  return cues(nav.speedLimit, kind, fp.intersectionConditionDistance, nav.maneuverModifier, nav.maneuverDistance), detail


class Route:
  """Index the leg once. Use the same leg-global intersection indexes as navd."""
  def __init__(self, leg):
    from openpilot.selfdrive.navd.navd import extract_route_intersection_conditions, INTERSECTION_CONDITION_CAPNP_TYPES
    from openpilot.selfdrive.navd.helpers import maxspeed_to_ms
    steps = leg['steps']
    self.points, self.turns, self.meters, self.headings = [], [], [0.], []
    self.limits = []
    for entry in leg.get('annotation', {}).get('maxspeed') or ():
      self.limits.append(speed(maxspeed_to_ms(entry)) if isinstance(entry, dict) and entry.get('unit') in ('mph', 'km/h')
                         and type(entry.get('speed')) in (int, float) else None)
    seconds = 0.
    if not steps or steps[-1].get('maneuver', {}).get('type') != 'arrive':
      raise ValueError
    for i, step in enumerate(steps):
      if i:
        maneuver = step['maneuver']
        self.turns.append((self.meters[-1], seconds, maneuver.get('modifier', ''), maneuver.get('instruction', '')[:140]))
      seconds += max(0., float(step['duration']))
      for j, (lon, lat) in enumerate(step['geometry']['coordinates']):
        if not (-90 < lat < 90 and -180 <= lon <= 180):
          raise ValueError
        p = lat, lon
        if self.points:
          if not j and p == self.points[-1]:
            continue
          length, heading = segment(self.points[-1], p)
          self.meters.append(self.meters[-1]+length)
          self.headings.append(heading)
        self.points.append(p)
    if not self.turns or not self.headings or not math.isfinite(seconds):
      raise ValueError
    self.duration = seconds
    self.conditions = [(self.meters[c.geometry_index], INTERSECTION_CONDITION_CAPNP_TYPES[c.condition_type])
                       for c in extract_route_intersection_conditions(steps)]
    self.progress = 0.

  def locate(self, pos, bearing, moving):
    start = max(0, bisect_left(self.meters, self.progress-25)-1)
    end = min(len(self.headings), bisect_right(self.meters, self.progress+350))
    best = None
    for i in range(start, end):
      heading = self.headings[i]
      length = self.meters[i+1]-self.meters[i]
      if length < .01 or (moving and abs(angle(heading, bearing)) > 65):
        continue
      x, y = project(self.points[i], pos)
      r = math.radians(heading)
      along = min(length, max(0., x*math.sin(r)+y*math.cos(r)))
      miss = math.hypot(x-along*math.sin(r), y-along*math.cos(r))
      if best is None or miss < best[0]:
        best = miss, self.meters[i]+along, i
    if not best or best[0] > 16.:
      return None
    _, at, idx = best
    self.progress = at
    remaining = self.meters[-1]-at
    if remaining < 12:
      return {}, dict(instruction='Arrived', remaining=0, distance=0, seconds=0, arrived=True)
    sign, kind = next(((m-at, k) for m,k in self.conditions if m >= at), (0, ''))
    last, elapsed = 0., 0.
    for m, t, modifier, text in self.turns:
      if m > at+1:
        break
      last, elapsed = m, t
    elapsed += (t-elapsed)*min(1., (at-last)/max(.01, m-last))
    turn = max(0., m-at)
    detail = dict(instruction=text or 'Continue', distance=round(turn), remaining=round(remaining),
                  seconds=round(self.duration-elapsed))
    return cues(self.limits[idx] if idx < len(self.limits) else None, kind, sign, modifier, turn), detail


def fetch_route(pos, bearing, destination, token):
  import requests
  lat, lon = pos
  url = f'https://api.mapbox.com/directions/v5/mapbox/driving-traffic/{lon},{lat};{destination[1]},{destination[0]}'
  options = dict(access_token=token, annotations='maxspeed', geometries='geojson', overview='full', steps='true',
                 alternatives='false', language='en')
  if bearing is not None:
    options['bearings'] = f'{round(bearing)%360},90;'
  response = requests.get(url, params=options, timeout=(3, 8), allow_redirects=False)
  response.raise_for_status()
  return Route(response.json()['routes'][0]['legs'][0])


class Guide:
  """Only the screenless stack lacks navd. Keep HTTP and route parsing off the recorder loop."""
  def __init__(self, params):
    self.params = params
    self.worker = ThreadPoolExecutor(max_workers=1)
    self.pending = None
    self.reset(None)

  def reset(self, dest):
    self.dest = dest
    self.route = self.error = self.missed = None
    self.retry = 0.
    self.arrived = False

  def update(self, fix, velocity, now):
    from openpilot.selfdrive.navd.helpers import mapbox_token
    raw = self.params.get('NavDestination')
    if raw != self.dest:
      self.reset(raw)
    if not raw:
      return {}, {}
    if not fix:
      return {}, dict(status='Waiting for GPS')
    pos, bearing = fix
    moving = velocity > 3.
    if self.pending and self.pending.done():
      try:
        if self.requested == raw:
          self.route = self.pending.result()
          self.error = None
      except Exception:
        # Provider exceptions may contain the URL and credentials.
        self.error = 'Directions unavailable · retrying'
        self.retry = now + 30.
      self.pending = None
    if self.arrived:
      return {}, dict(instruction='Arrived', arrived=True, remaining=0, distance=0, seconds=0)
    if self.route:
      matched = self.route.locate(pos, bearing, moving)
      if matched:
        self.missed = None
        self.retry = 0.
        self.arrived = matched[1].get('arrived', False)
        return matched
      if self.missed is None:
        self.missed = now
      if now-self.missed < 3.:
        return {}, dict(status='Checking route')
      self.route = self.missed = None
    if not self.pending and now >= self.retry:
      token = mapbox_token(self.params)
      if not token:
        return {}, dict(status='Add a Mapbox key')
      dest = json.loads(raw)
      coords = float(dest['latitude']), float(dest['longitude'])
      if not (-90 < coords[0] < 90 and -180 <= coords[1] <= 180):
        return {}, dict(status='Invalid destination')
      self.requested = raw
      self.pending = self.worker.submit(fetch_route, pos, bearing if moving else None, coords, token)
      self.retry = now + 12.
      self.error = None
    return {}, dict(status=self.error or 'Calculating route')
