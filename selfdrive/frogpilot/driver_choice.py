"""Interpret possible driver preferences for diagnostics only. No routing or control outputs."""
import math


def nav_cue(nav, speed):
  kind = {'off ramp': 'exit', 'exit': 'exit', 'fork': 'fork'}.get(str(nav.maneuverType).lower().replace('_', ' '))
  modifier = str(nav.maneuverModifier).lower()
  if kind and 3. < nav.maneuverDistance / max(speed, 1.) <= 12.:
    for side in ('left', 'right'):
      if modifier in (side, 'slight '+side, 'sharp '+side):
        return kind, side
  return None


def wide_lane(model):
  # Only report a widening corridor with two visible boundaries. Never infer a route.
  try:
    if not all(.9 <= model.laneLineProbs[i] <= 1 and 0 <= model.laneLineStds[i] <= .25 for i in (1, 2)):
      return False
    from openpilot.selfdrive.frogpilot.centering_shadow import sample
    left, right = (sample(model.laneLines[i], (0., 5., 10., 15.)) for i in (1, 2))
    w = [r-l for l, r in zip(left, right)]
    return (2.8 <= min(w) and max(w) <= 4.8 and w[-1] >= 3.8 and w[-1]-w[0] >= .35
            and all(-.05 <= b-a <= .45 for a, b in zip(w, w[1:])))
  except (AttributeError, IndexError, TypeError, ValueError):
    return False


class DriverChoice:
  def __init__(self):
    self.reset()

  def reset(self):
    self.cue = self.start = self.last = self.press = self.side = self.answer = None

  def update(self, now, cue, pressed, torque):
    if not cue or not math.isfinite(now) or not math.isfinite(torque):
      self.reset()
      return None
    if self.cue != cue or self.last is None or not 0 < now-self.last <= .15:
      self.reset()
      self.cue, self.start = cue, now
      if pressed:
        self.answer = 'cancelled'
    self.last = now
    kind, side = cue
    elapsed = now-self.start
    if elapsed < .3:
      if pressed:
        self.answer = 'cancelled'
      return None
    remaining = max(0., 3.3-elapsed)
    if not self.answer:
      if remaining <= 0:
        self.answer = 'cancelled' if pressed or self.press is not None else ('center' if kind == 'width' else 'stay')
      elif pressed:
        direction = 'left' if torque > 0 else 'right'
        if self.press is None:
          self.press, self.side = now, direction
        if not torque or direction != self.side or now-self.press > .45:
          self.answer = 'cancelled'
      elif self.press is not None:
        if .09 <= now-self.press <= .45:
          if kind == 'width':
            self.answer = self.side
          else:
            self.answer = 'take' if self.side == side else 'stay'
        else:
          self.answer = 'cancelled'
    return dict(kind=kind, side=side, preference=self.answer or 'pending',
                seconds_left=0. if self.answer else round(remaining, 2))

  def observe(self, sm, cs, now):
    model = sm['modelV2']
    if (not cs.canValid or cs.brakePressed or cs.leftBlinker or cs.rightBlinker or not 5 <= cs.vEgo <= 35
        or not sm['carControl'].latActive or str(model.meta.laneChangeState) != 'off'
        or not all(sm.valid[k] and sm.alive[k] and 0 <= now-sm.logMonoTime[k]*1e-9 <= .2
                   for k in ('modelV2', 'frogpilotCarState', 'carControl'))):
      self.reset()
      return None
    nav_ok = sm.valid['navInstruction'] and sm.alive['navInstruction'] and 0 <= now-sm.logMonoTime['navInstruction']*1e-9 <= 1.5
    cue = nav_cue(sm['navInstruction'], cs.vEgo) if nav_ok else None
    # A nearby ambiguous navigation event must not become a width request.
    nav = sm['navInstruction']
    if cue is None and nav_ok and nav.maneuverType and 0 <= nav.maneuverDistance <= 12*cs.vEgo:
      self.reset()
      return None
    if cue is None and wide_lane(model):
      cue = ('width', 'center')
    return self.update(now, cue, cs.steeringPressed, cs.steeringTorque)
