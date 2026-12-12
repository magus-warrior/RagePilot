"""Read-only lane preference experiment. Distances in the model frame, positive right.
No controller imports, actuator outputs or messaging publishers.
"""
from bisect import bisect_right
import math


def sample(line, distances):
  xs, ys = list(line.x), list(line.y)
  if (len(xs) != len(ys) or len(xs) < 2 or xs[0] > distances[0] or xs[-1] < distances[-1]
      or not all(map(math.isfinite, xs + ys)) or any(a >= b for a, b in zip(xs, xs[1:]))):
    raise ValueError("invalid coverage")
  result = []
  for d in distances:
    i = min(len(xs)-2, bisect_right(xs, d)-1)
    result.append(ys[i] + (ys[i+1]-ys[i]) * (d-xs[i]) / (xs[i+1]-xs[i]))
  return result


class CenteringShadow:
  def __init__(self):
    self.reset()

  def reset(self, state='inactive'):
    self.last = self.width = self.boundaries = self.width_time = None
    self.frame = self.since = self.direction = self.single = None
    self.shift = self.distance = 0.
    return dict(state=state, shift_right_m=0.)

  def update(self, model, *, now, model_time, speed, curvature, model_valid, active, override, blinker, limited):
    try:
      if not (model_valid and all(map(math.isfinite, (now, model_time, speed, curvature)))
              and 0 < model_time <= now <= model_time + .2):
        return self.reset('stale')
      if not active or override or blinker or limited or not 5 <= speed <= 35:
        return self.reset()
      if (str(model.meta.laneChangeState) != 'off' or str(model.meta.turnDirection) != 'none'
          or abs(curvature) > .0015):
        return self.reset('maneuver')
      if self.last is not None and (model.frameId <= self.frame or not 0 < model_time-self.last <= .15):
        return self.reset('gap')
      dt = 0. if self.last is None else model_time-self.last
      self.last, self.frame = model_time, model.frameId
      self.distance += speed * dt
      look = max(12., min(30., speed * .8))
      ds = (0., 5., 10., look)
      path = sample(model.position, ds[1:])
      probs = [model.laneLineProbs[i] for i in (1, 2)]
      stds = [model.laneLineStds[i] for i in (1, 2)]
      if not all(0 <= p <= 1 for p in probs) or not all(math.isfinite(v) and v >= 0 for v in stds):
        return self.reset('invalid')
      lines = [sample(model.laneLines[i], ds) for i in (1, 2)]
      good = [i for i in (0, 1) if probs[i] >= .75 and stds[i] <= .35]
      if len(good) == 2:
        widths = [r-l for l, r in zip(*lines)]
        if min(widths) < 2.7 or max(widths) > 4.2 or max(widths)-min(widths) > .3:
          return self.reset('width')
        if self.width is not None and abs(widths[0]-self.width) > .25:
          return self.reset('width_jump')
        if min(probs) >= .9 and max(stds) <= .25:
          self.width = widths[0] if self.width is None else .8*self.width + .2*widths[0]
          self.width_time, self.distance = model_time, 0.
          self.boundaries = [line[0] for line in lines]
          self.single = None
        weight = min(probs) * (1. - max(stds))
        source = 'both'
      elif len(good) == 1:
        i = good[0]
        if (self.width is None or model_time-self.width_time > 1. or self.distance > 15.
            or probs[i] < .9 or stds[i] > .25 or self.single not in (None, i)
            or abs(lines[i][0] - self.boundaries[i]) > .2):
          return self.reset('unconfirmed_line')
        self.single = i
        lines[1-i] = [y + (1-2*i)*self.width for y in lines[i]]
        weight = .35 * max(0., 1. - max(model_time-self.width_time, self.distance/15.))
        source = ('left', 'right')[i]
      else:
        return self.reset('weak_lines')

      for i, (edge, std) in enumerate(zip(getattr(model, 'roadEdges', ()), getattr(model, 'roadEdgeStds', ()))):
        if i < 2 and 0 <= std <= .35:
          if any((1-2*i)*(y-bound) > .25 for y, bound in zip(sample(edge, ds), lines[i])):
            return self.reset('edge_conflict')
      centers = [(l+r)/2 for l, r in zip(*lines)]
      errors = [c-y for c, y in zip(centers[1:], path)]
      # Positive midpoint means the model reference is left of the midpoint.
      near = centers[0]
      side = 1 if near > 0 else -1
      if max(map(abs, errors + [near])) > .5 or abs(centers[2]-2*centers[1]+near) > .08:
        return self.reset('disagreement')
      if abs(near) < .1 or min(side*e for e in errors) < .06:
        self.direction = None
        self.shift = 0.
        state = 'model'
      else:
        if self.direction != side:
          self.since, self.direction, self.shift = model_time, side, 0.
        state = 'confirming'
        if model_time-self.since >= .4 and (source == 'both' or self.shift != 0.):
          target = side * weight * min(.25, abs(near)-.05, abs(errors[-1])-.04)
          self.shift += max(-.15*dt, min(.15*dt, target-self.shift))
          if source != 'both':
            self.shift = side * min(abs(self.shift), abs(target))
          state = 'preview'
      return dict(state=state, source=source, near_left_m=round(near, 3), path_left_m=round(errors[-1], 3),
                  lookahead_m=round(look, 2), shift_right_m=round(self.shift, 4))
    except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
      return self.reset('invalid')


def observe(shadow, sm, cs, now):
  services = ('modelV2', 'carControl', 'carOutput', 'frogpilotCarState')
  valid = cs.canValid and all(sm.valid[k] and sm.alive[k] and 0 <= now-sm.logMonoTime[k]*1e-9 <= .2 for k in services)
  model, control = sm['modelV2'], sm['carControl']
  out = sm['carOutput'].actuatorsOutput.steer
  return shadow.update(model, now=now, model_time=sm.logMonoTime['modelV2']*1e-9, speed=cs.vEgo,
                       curvature=model.action.desiredCurvature, model_valid=valid,
                       active=control.latActive and not cs.brakePressed, override=cs.steeringPressed,
                       blinker=cs.leftBlinker or cs.rightBlinker,
                       limited=not (abs(out) < .8 and abs(control.actuators.steer-out) <= .01))


class ShadowWindow:
  """Collect model-rate decisions between recorder ticks. No actuator subscription writes."""
  def __init__(self, reader):
    from openpilot.selfdrive.frogpilot.driver_choice import DriverChoice
    self.choice = DriverChoice()
    self.reader = reader
    self.shadow = CenteringShadow()

  def collect(self, deadline):
    import time
    sm = self.reader
    last = None
    choice = None
    counts = {}
    peak = 0.
    torque = 0.
    nav = None
    while (remaining := deadline-time.monotonic()) >= .001:
      sm.update(min(200, int(remaining*1000)))
      if not sm.updated['modelV2']:
        continue
      packet = sm['frogpilotCarState']
      if not packet._has('vehicleState'):
        self.choice.reset()
        choice = None
        last = self.shadow.reset('stale')
      else:
        now = time.monotonic()
        last = observe(self.shadow, sm, packet.vehicleState, now)
        choice = self.choice.observe(sm, packet.vehicleState, now)
        value = packet.vehicleState.steeringTorque
        if sm.valid['frogpilotCarState'] and sm.alive['frogpilotCarState'] and 0 <= now-sm.logMonoTime['frogpilotCarState']*1e-9 <= .2 and math.isfinite(value) and abs(value) > abs(torque):
          torque = value
        if sm.valid['navInstruction'] and sm.alive['navInstruction'] and 0 <= now-sm.logMonoTime['navInstruction']*1e-9 <= 1.5:
          instruction = sm['navInstruction']
          if math.isfinite(instruction.maneuverDistance):
            nav = [str(instruction.maneuverType), str(instruction.maneuverModifier), round(instruction.maneuverDistance, 1)]
      state = last['state']
      counts[state] = counts.get(state, 0) + 1
      peak = max(peak, abs(last['shift_right_m']))
    if last is None:
      self.choice.reset()
      last = self.shadow.reset('gap')
    return dict(last=last, choice=choice, nav=nav, peak_driver_torque=torque, counts=counts, peak_m=peak, end_mono=round(time.monotonic(), 3))
