"""Small, display-only road graph built from the local offline tile.

All coordinates stay here. Only relative distances and branch angles go to
the cockpit. Never infer a stop control from the shape of an intersection.
"""
from collections import defaultdict
import math

from openpilot.selfdrive.frogpilot.navigation.junctions import angle, project, segment


def speed(value):
  return round(value, 3) if type(value) in (int, float) and 1 < value <= 55 else None


class Streets:
  def __init__(self, origin, ways):
    self.origin = origin
    self.neighbors = defaultdict(dict)
    self.cells = defaultdict(list)
    for points, one_way, lanes, forward, backward in ways:
      for a, b in zip(points, points[1:]):
        length, heading = segment(a, b)
        if not 0.1 < length <= 500 or segment(origin, a)[0] > 1250:
          continue
        self.neighbors[a][b] = (length, heading, lanes, speed(forward))
        self.neighbors[b][a] = (length, angle(heading, 180), lanes, speed(backward))
        x, y = project(origin, a)
        u, v = project(origin, b)
        for i in range(math.floor((min(x, u)-12)/50), math.floor((max(x, u)+12)/50)+1):
          for j in range(math.floor((min(y, v)-12)/50), math.floor((max(y, v)+12)/50)+1):
            cell = self.cells[i, j]
            cell.append((a, b))
            if not one_way:
              cell.append((b, a))
            else:
              # An incoming branch is visible, but can't continue the matched road.
              self.neighbors[b][a] = (length, angle(heading, 180), lanes, False)

  def ahead(self, pos, bearing):
    x, y = project(self.origin, pos)
    matches = []
    for a, b in self.cells.get((math.floor(x/50), math.floor(y/50)), ()):
      length, heading, lanes, limit = self.neighbors[a][b]
      if abs(angle(heading, bearing)) > 28 or limit is False:
        continue
      east, north = project(a, pos)
      r = math.radians(heading)
      along = east*math.sin(r)+north*math.cos(r)
      off = abs(east*math.cos(r)-north*math.sin(r))
      if 0 <= along < length and off < min(12, max(6, lanes*2)):
        matches.append((off, a, b, length-along, heading, lanes, limit))
    matches.sort()
    if not matches or (len(matches) > 1 and matches[1][0]-matches[0][0] < 3):
      return {}
    _, prev, node, dist, heading, lanes, limit = matches[0]
    result = {}
    if limit:
      result['limit'] = limit
    if 1 <= lanes <= 10:
      result['lanes'] = lanes
    crossings = []
    for _ in range(64):
      if dist > 110 or len(crossings) >= 4:
        break
      arms = sorted((abs(angle(h, heading)), angle(h, heading), other, d, h, count, sign)
                    for other, (d, h, count, sign) in self.neighbors[node].items() if other != prev)
      through = [arm for arm in arms if arm[0] < 38 and arm[-1] is not False]
      onward = through[0] if through and (len(through) == 1 or through[1][0]-through[0][0] > 16) else None
      sides = [[round(arm[1]), min(6, arm[5])] for arm in arms if arm != onward and 12 <= arm[0] <= 150]
      if sides and len(arms) > 1:
        crossings.append([round(dist, 1), sides[:4]])
      if not onward:
        break
      _, _, other, length, heading, _, following = onward
      if limit and following and abs(limit-following) > .5 and 'next' not in result:
        result['next'] = [round(dist, 1), following]
      limit = following
      prev, node = node, other
      dist += length
    if crossings:
      result['crossings'] = crossings
    return result


# Toyota RSA2 TSGN3 values from the Camry's existing camera-bus DBC.
SIGNS = {97:'stop', 113:'stop', 105:'yield', 114:'yield', 129:'entry', 138:'entry', 145:'entry', 81:'rightTurnBan'}


def features(packet, now, offline, route):
  result = dict(offline)
  limit = speed(packet.dashboardSpeedLimit)
  if limit:
    result.update(limit=limit, source='car')
  elif route.get('limit'):
    result.update(limit=route['limit'], source='route')
  elif result.get('limit'):
    result['source'] = 'map'
  if 'next' in result and (abs(result.get('limit', 0)-result['next'][1]) < .5 or
                           route.get('turn', [math.inf])[0] <= result['next'][0]):
    result.pop('next')
  shape = SIGNS.get(packet.roadSignType)
  if shape and packet.roadSignMonoTime and 0 <= now-packet.roadSignMonoTime*1e-9 <= 1.5:
    result['rsa'] = shape
  for key in ('control', 'turn'):
    if key in route:
      result[key] = route[key]
  return result


class SignalMotion:
  """Estimate our motion at a mapped signal when no preceding car is observed."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.last = self.distance = self.waiting = self.braking = self.departure = None

  def update(self, sm, cs, streets, now):
    from openpilot.selfdrive.frogpilot.navigation.junctions import fresh
    distance, kind = streets.get('control', (0, None))
    if (kind != 'signal' or not 0 <= distance <= 55 or str(cs.gearShifter) != 'drive'
        or not math.isfinite(cs.vEgo) or not math.isfinite(cs.aEgo)
        or not all(fresh(sm, key, now, .25) for key in ('radarState', 'modelV2', 'liveTracks'))):
      self.reset()
      return None
    radar = sm['radarState']
    # Include stationary tracks. The rendered traffic layer only shows moving cars.
    ahead = max(13., distance+4.)
    if (any(lead.status and 0 < lead.dRel <= ahead for lead in (radar.leadOne, radar.leadTwo)) or
        any(0 < track.dRel <= ahead and abs(track.yRel) < 1.7 for track in sm['liveTracks']) or
        any(lead.prob >= .45 and len(lead.x) and 0 < lead.x[0] <= ahead for lead in sm['modelV2'].leadsV3)):
      self.reset()
      return None
    if self.last is None or not 0 < now-self.last <= .5 or abs(self.distance-distance-cs.vEgo*(now-self.last)) > 4:
      self.reset()
    self.last, self.distance = now, distance
    if cs.standstill and abs(cs.vEgo) < .25 and distance <= 30:
      self.braking = self.departure = None
      if self.waiting is None:
        self.waiting = now
      if now-self.waiting >= 1:
        return 'stopped'
    elif self.waiting is not None:
      # Require an actual standstill before changing to a moving indication.
      if self.departure is None:
        self.departure = now
      if self.departure-self.waiting < 1 or now-self.departure > 4:
        self.waiting = self.departure = None
      elif cs.vEgo > 1. and not cs.brakePressed:
        return 'moving'
    elif cs.aEgo < -.5 and cs.vEgo > .5:
      if self.braking is None:
        self.braking = now
      if now-self.braking >= .4:
        return 'slowing'
    else:
      self.braking = None
    return None
