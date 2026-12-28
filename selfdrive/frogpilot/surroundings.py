"""Transient radar contacts for the cockpit. Never fed back into vehicle control."""
import math


class Surroundings:
  def __init__(self):
    self.reset()

  def reset(self):
    self.stamp = 0
    self.previous = {}
    self.contacts = []

  def update(self, sm, now, cockpit):
    # The radar-only publisher uses a different coordinate convention. Require
    # the paired fused radarState before interpreting positive yRel as left.
    def fresh(key):
      stamp = sm.logMonoTime.get(key, 0)
      return stamp > 0 and sm.alive.get(key) and sm.valid.get(key) and 0 <= round(now * 1e9) - stamp <= 250_000_000

    speed = cockpit.get('speed') if cockpit else None
    if (speed is None or not math.isfinite(speed) or not cockpit.get('road') or
        not fresh('radarState') or not fresh('liveTracks') or
        abs(sm.logMonoTime['liveTracks'] - sm.logMonoTime['radarState']) > 100_000_000):
      self.reset()
      return []

    stamp = sm.logMonoTime['liveTracks']
    dt = (stamp - self.stamp) * 1e-9
    if dt != 0:
      current, confirmed = {}, []
      for item in sm['liveTracks']:
        key, x, y, v = item.trackId, item.dRel, -item.yRel, item.vRel
        if not (0 < x <= 80 and abs(y) <= 10 and 1.0 < speed + v <= 65):
          continue
        current[key] = (x, y, v)
        if key in self.previous and 0 < dt <= .45:
          px, py, pv = self.previous[key]
          if abs(px + pv * dt - x) < 2 and abs(py - y) < 1.5 and abs(v - pv) < 6:
            confirmed.append((x, y, key))
      self.previous, self.stamp, self.contacts = current, stamp, sorted(confirmed)

    # Multiple returns can describe the same vehicle. Prefer the fused lead.
    gap, right = cockpit.get('gap'), cockpit.get('lead_right')
    occupied = []
    primary = gap is not None and gap > 0 and right is not None
    if primary:
      occupied.append((gap, right))
    traffic = []
    for x, y, key in self.contacts:
      if (primary and key == cockpit.get('lead_track')) or any(abs(px-x) < 4.5 and abs(py-y) < 1.8 for px, py in occupied):
        continue
      occupied.append((x, y))
      traffic.append(dict(id=key, gap=round(x, 2), right=round(y, 2)))
      if len(traffic) == 6:
        break
    return traffic
