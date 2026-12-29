"""Advisory junction information for the driving display. No control outputs.

A route is a statement of intent. Offline road topology only indicates a
possible choice. Neither identifies the lane occupied by the vehicle.
"""
from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path

from openpilot.selfdrive.toad_modeld.path_recovery import lane_geometry

ROOT = Path('/data/media/0/osm/offline')
SCALE = 111195.


def project(origin, point):
  return ((point[1]-origin[1])*SCALE*math.cos(math.radians(origin[0])), (point[0]-origin[0])*SCALE)


def angle(a, b):
  return (a-b+180.) % 360. - 180.


def segment(a, b):
  dx, dy = project(a, b)
  return math.hypot(dx, dy), math.degrees(math.atan2(dx, dy))


class RoadGraph:
  """Local one-way segments only. Shared OSM nodes, never a geometric crossing."""
  def __init__(self, origin, ways):
    self.origin = origin
    self.links = {}
    self.segments = []
    for points in ways:
      for a, b in zip(points, points[1:]):
        if a == b or segment(origin, a)[0] > 1250.:
          continue
        length, heading = segment(a, b)
        if not 0 < length <= 500.:
          continue
        exits = self.links.setdefault(a, {})
        if b not in exits:
          exits[b] = (length, heading)
          self.segments.append((a, b, length, heading))

  def fork(self, pos, bearing, horizon):
    candidates = []
    for a, b, length, heading in self.segments:
      if abs(angle(heading, bearing)) > 20.:
        continue
      x, y = project(a, pos)
      radians = math.radians(heading)
      along = x*math.sin(radians) + y*math.cos(radians)
      off = abs(x*math.cos(radians) - y*math.sin(radians))
      if 0 <= along < length and off < 9.:
        candidates.append((off, b, length-along, heading))
    candidates.sort()
    if not candidates or (len(candidates) > 1 and candidates[1][0]-candidates[0][0] < 4.):
      return None
    _, node, distance, heading = candidates[0]
    for _ in range(80):
      if distance > horizon:
        break
      ahead = [(b, d, h) for b, (d, h) in self.links.get(node, {}).items() if abs(angle(h, heading)) < 45.]
      if len(ahead) == 2:
        spread = abs(angle(ahead[0][2], ahead[1][2]))
        return distance if 6. <= spread <= 55. else None
      if len(ahead) != 1:
        break
      node, length, heading = ahead[0]
      distance += length
    return None


def load_graph(origin, root=ROOT):
  import capnp
  lat, lon = origin
  a, b = math.floor(lat*4)/4, math.floor(lon*4)/4
  path = root/str(int(a//2)*2)/str(int(b//2)*2)/f'{a:f}_{b:f}_{a+.25:f}_{b+.25:f}'
  if not path.is_file() or path.stat().st_size > 12*1024**2:
    return RoadGraph(origin, ())
  schema = capnp.load(str(Path(__file__).with_name('road_tile.capnp').resolve()))
  tile = schema.Tile.from_bytes_packed(path.read_bytes(), traversal_limit_in_words=8*1024**2)
  if not (tile.south <= lat < tile.north and tile.west <= lon < tile.east):
    return RoadGraph(origin, ())
  # Share the existing tile decode. Keep the original one-way fork graph
  # independent of all display-only links and posted limits.
  local = [r for r in tile.roads if r.south <= lat+.012 and r.north >= lat-.012 and r.west <= lon+.025 and r.east >= lon-.025]
  graph = RoadGraph(origin, ([(p.lat, p.lon) for p in r.points] for r in local if r.oneWay))
  try:
    from openpilot.selfdrive.frogpilot.navigation.streets import Streets
    graph.streets = Streets(origin, (([(p.lat, p.lon) for p in r.points], r.oneWay, r.lanes,
                                      r.forward or r.limit, r.backward or r.limit) for r in local))
  except Exception:
    graph.streets = None
  return graph


def fresh(sm, key, now, max_age):
  return sm.alive[key] and sm.valid[key] and 0 <= now-sm.logMonoTime[key]*1e-9 <= max_age


def position(sm, now):
  if not fresh(sm, 'liveLocationKalman', now, .5):
    return None
  loc = sm['liveLocationKalman']
  orientation = loc.calibratedOrientationNED
  point = loc.positionGeodetic
  if not (str(loc.status) == 'valid' and loc.gpsOK and point.valid and orientation.valid and
          len(point.value) >= 2 and len(orientation.value) >= 3):
    return None
  lat, lon = point.value[0], point.value[1]
  bearing = math.degrees(orientation.value[2])
  if -90 < lat < 90 and -180 <= lon <= 180 and math.isfinite(bearing):
    return (lat, lon), bearing
  return None


def route_hint(nav, speed):
  kind = {'off ramp':'exit', 'exit':'exit', 'fork':'fork', 'merge':'merge'}.get(str(nav.maneuverType).lower().replace('_', ' '))
  distance = nav.maneuverDistance
  if not kind or not 0 < distance <= min(300., speed*10.):
    return None
  modifier = str(nav.maneuverModifier).lower().replace('_', ' ')
  side = next((d for d in ('left','right') if modifier in (d, 'slight '+d, 'sharp '+d)), None)
  return dict(source='route', kind=kind, side=side, distance_m=round(distance))


class Junctions:
  # Apex treats offline matches as advisory. Only a sustained,
  # approaching map fork warrants an advisory on the driving display.
  ENTER_REPORTS = 3
  ENTER_SECONDS = 6.
  HOLD_SECONDS = 8.

  def __init__(self):
    self.worker = ThreadPoolExecutor(max_workers=1)
    self.pending = self.graph = None
    self.retry = 0.
    self.reset_fork()

  def reset_fork(self):
    self.last_distance = self.last_time = None
    self.matches = 0
    self.show_fork = False
    self.distance_error = None

  def status(self):
    return dict(reports=self.matches, visible=self.show_fork, distance_m=self.last_distance,
                error_m=self.distance_error)

  def nearby(self, pos, now):
    if self.pending is not None and self.pending.done():
      try:
        self.graph = self.pending.result()
      except Exception:
        # Damaged or incompatible tiles must not terminate the recorder.
        self.graph = None
        self.retry = now + 60.
      self.pending = None
    moved = segment(self.graph.origin, pos)[0] if self.graph else math.inf
    if moved > 450. and self.pending is None and now >= self.retry:
      self.pending = self.worker.submit(load_graph, pos)
    if moved > 650.:
      return None
    return self.graph

  def offline(self, pos, bearing, speed, now):
    graph = self.nearby(pos, now)
    return graph.fork(pos, bearing, min(250., speed*10.)) if graph else None

  def streets(self, pos, bearing, now):
    streets = getattr(self.nearby(pos, now), 'streets', None)
    return streets.ahead(pos, bearing) if streets else {}

  def update(self, sm, cs, now):
    cue = self.hint(sm, cs, now)
    if cue is not None:
      # Keep camera evidence separate. Lane geometry cannot identify a route branch.
      cue['camera'] = lane_geometry(sm['modelV2'], cs.vEgo).condition if fresh(sm, 'modelV2', now, .2) else 'stale'
    return cue

  def hint(self, sm, cs, now):
    fix = position(sm, now)
    if not fix or not cs.canValid or not 5 <= cs.vEgo <= 45 or cs.standstill:
      self.reset_fork()
      return None
    nav = sm['navInstruction']
    if fresh(sm, 'navInstruction', now, 1.5) and nav.maneuverType:
      self.reset_fork()
      return route_hint(nav, cs.vEgo)
    distance = self.offline(*fix, cs.vEgo, now)
    prior, previous_time = self.last_distance, self.last_time
    self.last_distance, self.last_time = distance, now
    if distance is None or not math.isfinite(distance) or distance < 0.:
      self.reset_fork()
      return None
    if prior is None or not 0 < now-previous_time <= 1.5:
      self.matches, self.show_fork, self.distance_error = 1, False, None
      return None
    error = abs(prior-distance-cs.vEgo*(now-previous_time))
    self.distance_error = round(error, 2)
    if error > 8.:
      self.matches, self.show_fork = 1, False
      return None
    # A weaker match may maintain a visible advisory. It cannot start
    # one. Never keep a stale fork across a missed fix or a route change.
    strong = distance < prior and error <= 5.
    self.matches = min(self.ENTER_REPORTS, self.matches+1) if strong else 1
    if self.show_fork:
      self.show_fork = distance <= min(200., cs.vEgo*self.HOLD_SECONDS)
    else:
      self.show_fork = self.matches >= self.ENTER_REPORTS and distance <= min(150., cs.vEgo*self.ENTER_SECONDS)
    # Only 'fork' is displayed. Controls distinguish both from route maneuvers.
    kind = 'fork' if self.show_fork else 'fork_candidate'
    return dict(source='offline', kind=kind, side=None, distance_m=round(distance))
