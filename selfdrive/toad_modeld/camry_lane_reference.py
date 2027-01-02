"""Absolute Camry steering reference from the two current lane boundaries.

Positive offset is left of the midpoint. Positive curvature is a right turn.
The measured road arc remains the reference through zero offset. Neither the
predicted path nor the model's turn is used to calculate this target.
"""
from bisect import bisect_right
from collections import deque
from math import copysign, isfinite
from statistics import median

from openpilot.selfdrive.car import apply_meas_steer_torque_limits
from openpilot.selfdrive.car.toyota.values import TOYOTA_STEER_COMMAND_SCALE as SCALE
from openpilot.selfdrive.toad_modeld.line_return import LineReturn
from openpilot.selfdrive.toad_modeld.path_recovery import lane_geometry


def _bound(value, magnitude):
  return min(max(value, -magnitude), magnitude)


def _sample(line, distance):
  # lane_geometry has already checked both axes for length, order and finiteness.
  xs, ys = line.x, line.y
  if not xs[0] <= distance <= xs[-1]:
    return float('nan')
  j = min(len(xs)-1, bisect_right(xs, distance))
  return ys[j-1] + (distance-xs[j-1]) * (ys[j]-ys[j-1]) / (xs[j]-xs[j-1])


def _preview(model, speed, geometry):
  """Estimate each boundary's bend at the middle of the preview."""
  distance = min(32., max(15., 1.25 * speed))
  left, right = model.laneLines[1], model.laneLines[2]
  middle = _sample(left, distance/2), _sample(right, distance/2)
  far = _sample(left, distance), _sample(right, distance)
  if any(not abs(pair[1]-pair[0]-geometry.lane_width) <= .18 for pair in (middle, far)):
    return None
  # Check for a conflict beyond the near geometry's shorter lookahead, too.
  edges, stds = getattr(model, 'roadEdges', ()), getattr(model, 'roadEdgeStds', ())
  for index, (edge, std) in enumerate(zip(edges, stds)):
    if index >= 2 or not 0. <= std <= .35:
      continue
    sign = -1 if index == 0 else 1
    if not sign * (_sample(edge, distance)-far[index]) >= -.25:
      return None
  arcs = [4.*(a-2.*b+c)/distance**2 for a, b, c in zip(geometry.near_lines, middle, far)]
  if not (max(map(abs, arcs)) <= .004 and abs(arcs[0]-arcs[1]) <= .0015):
    return None
  return .5 * sum(arcs)


class CamryLaneReference:
  """Keep camera history separate from the per-tick permission to steer."""
  BALANCED_LINES = False
  MOTOR_MEMORY = .05
  MIN_SPEED = 10.
  MAX_BOUNDARY_CURVATURE = .003
  MAX_SPEED = 25.
  CEILING = .85  # maximum selected lateral acceleration, m/s²
  firm = False   # two precise lines support a bend past .85 m/s²

  road_fit = False
  following_boundary = False
  DIP = 1.

  def __init__(self, *, bend_entry=False):
    self.bend_entry = bend_entry
    self.entry_weight = self.heading_speed = 0.
    self.entry_ticks = self.entry_runs = 0
    self.last_entry = None
    self.line_return = LineReturn()
    self.frames = deque(maxlen=8)
    self.frame = self.stamp = self.floor = None
    self.good = self.ticks = self.runs = self.duration = 0
    self.reason = 'initial'
    self.goal = self.arc = self.offset = self.rate = 0.
    self.active = self.ready = False
    self.precise_pair = False
    self.paired_since = None
    self.handoff_until = 0.
    self.motor = deque()
    self.last_end = None
    self.trusted_at = self.trusted_width = self.hysteresis = None
    self.measured_pair = False
    self.hysteresis_ticks = 0
    self.projected = self.recovery_gain = 0.

  def _reset(self):
    self.trusted_at = self.trusted_width = None
    self.paired_since = None
    self.frames.clear()
    self.stamp = self.frame = None
    self.good = 0

  def _continuing(self, now):
    # Repeated controller ticks cannot extend the camera's grace period.
    # Measured agreement extends the limit without renewing trust.
    limit = self.DIP if self.measured_pair else .20
    return self.active and self.trusted_at is not None and 0. <= now-self.trusted_at <= limit

  def _continuous_pair(self, model, speed, width_span):
    # A marking's probability can dip while its position stays correct.
    # Keep an established pair on measured agreement: both lines continue
    # from the last frame, at the last trusted width, here and ahead.
    h = self.frames
    g = h[-1][1]
    probs, stds = model.laneLineProbs, model.laneLineStds
    if not (self.road_fit and self.active and speed >= 10. and self.good >= len(h) and self.trusted_width is not None
            and g.confidence >= .60 and max(probs[1], probs[2]) >= .70 and min(stds[1], stds[2]) <= .15
            and (max(stds[1], stds[2]) <= .25 or max(probs[1], probs[2]) >= .90)
            and width_span <= .18 and g.max_width_m-g.min_width_m <= .10
            and abs(g.lane_width-self.trusted_width) <= .12):
      return False
    prev = h[-2][1]
    if max(abs(a-b) for a, b in zip(prev.near_lines, g.near_lines)) > .08:
      return False
    far = min(32., 1.25*speed)
    for d in (5., 10., far):
      left, right = (_sample(model.laneLines[i], d) for i in (1, 2))
      # Widening ahead can be the start of a split.
      if not -.10 <= right-left-g.lane_width <= .05:
        return False
    return True

  def _observe(self, model, speed, stamp, floor):
    if self.floor != floor:
      self._reset()
      self.floor = floor
    if self.frame == model.frameId:
      if stamp != self.stamp:
        self._reset()
        return 'repeated_frame'
      return None if self.good else 'uncertain'
    if self.frame is not None and (model.frameId != self.frame+1 or not .01 <= stamp-self.stamp <= .10):
      self._reset()

    g = lane_geometry(model, speed, confidence_floor=floor, lane_only=True, continuing=self._continuing(stamp), road_fit=self.road_fit)
    if not (g.valid and not (g.wide and g.wide.opening) and 2.7 <= g.min_width_m <= g.max_width_m <= 3.85
            and g.max_width_m-g.min_width_m <= .15 and abs(g.lane_slope) <= .025 and abs(g.lane_offset) < .50
            and min(map(abs, g.near_lines)) >= 1. and abs(g.lane_curvature)*speed**2 <= .85
            and max(map(abs, g.boundary_curvatures)) <= self.MAX_BOUNDARY_CURVATURE):
      self._reset()
      return 'geometry'
    h = self.frames
    if h and (abs(g.lane_offset-h[-1][1].lane_offset) > .08 or abs(g.lane_width-h[-1][1].lane_width) > .15):
      self._reset()
    self.frame, self.stamp = model.frameId, stamp
    if not g.clear_midpoint:
      # Retain only prior good observations through a brief loss of precision.
      # No steering or new samples until three clear frames arrive.
      self.good = 0
      if not (h and stamp-h[-1][0] <= .25 and g.confidence >= .85 and
              min(model.laneLineStds[1], model.laneLineStds[2]) <= .16 and g.max_width_m-g.min_width_m <= .05):
        self._reset()
      return 'uncertain'
    curvature = _preview(model, speed, g)
    if curvature is None:
      self._reset()
      return 'preview'
    h.append((stamp, g, curvature))
    self.good += 1
    return None

  def _target(self, model, speed, stamp, now, recovery, paired, blocked, measured):
    # Measure steering continuity alongside camera confirmation. A single
    # matched tick after a missed return should not start a new pair run.
    f = recovery.feedback
    if not (paired and not blocked and f.fresh_return and f.can_keep_observation and f.previous_exact
            and f.latest and f.returned_can is not None and f.checked_at == now):
      self.paired_since = None
    elif self.paired_since is None:
      self.paired_since = now

    self.measured_pair = False
    issue = self._observe(model, speed, stamp, recovery.recovery.confidence_floor)
    if issue:
      return issue
    h = self.frames
    if self.good < 3 or len(h) < 8 or not .30 <= stamp-h[0][0] <= .65:
      return 'confirming'
    widths = [g.lane_width for _, g, _ in h]
    width_change = median(widths[-3:]) - median(widths[:3])
    g = h[-1][1]
    # Use both current boundaries even during a brief dip.
    probs, stds = model.laneLineProbs, model.laneLineStds
    uncertainty = max(stds[1], stds[2])
    spread = g.max_width_m-g.min_width_m
    width_span = max(widths)-min(widths)
    if abs(width_change) > .15:
      return 'width'
    if width_span > .18:
      # Apex can see opposite width excursions around a stable midpoint.
      # Require a reversal, strong parallel lines and an existing track.
      offsets = [frame.lane_offset for _, frame, _ in h]
      jitter = (self.BALANCED_LINES and self.active and width_span <= .22 and abs(width_change) <= .12
                and max(offsets)-min(offsets) <= .03
                and min(widths)+.04 <= median(widths) <= max(widths)-.04
                and any(b-a >= .04 for a, b in zip(widths, widths[1:]))
                and any(a-b >= .04 for a, b in zip(widths, widths[1:]))
                and all(frame.confidence >= .90 and frame.max_line_std <= .12
                        and frame.max_width_m-frame.min_width_m <= .05 for _, frame, _ in h))
      if not jitter:
        return 'width'
    if abs(width_change) > .12:
      if spread > .05 or g.confidence < .80 or uncertainty > .20:
        return 'width'
      self.hysteresis = 'width'
    median_confidence = median(frame.confidence for _, frame, _ in h)
    if g.confidence < .85 or median_confidence < .85:
      strong_line = (any(probs[i] >= .90 and stds[i] <= .18 for i in (1, 2))
                     and uncertainty <= .25 and spread <= .10 and width_span <= .15)
      # Two equally precise markings can both miss the strong-line threshold.
      # Require eight consecutive clear fits. An uncertain frame can leave
      # old fits in the deque, but resets the consecutive count.
      # Keep an established Apex track through small changes in fit
      # uncertainty. Entry still needs eight frames at 8 cm or better.
      precision_limit = .09 if self.active and speed >= 10. else .08
      # A narrow first fit can inflate the span even after the pair
      # returns to that width. Use the seven subsequent fits only for
      # this continuation check. All opening tests keep the full history.
      returned = (self.road_fit and self.active and speed >= 10. and .12 < width_span <= .15
                  and median_confidence >= .85 and g.confidence >= .80 and abs(width_change) <= .05
                  and widths[1]-widths[0] >= .04 and abs(widths[-1]-widths[0]) <= .03
                  and max(widths)-widths[-1] >= .08 and max(widths)-min(widths[1:]) <= .12
                  and all(frame.max_line_std <= .08 and frame.confidence >= .80 for _, frame, _ in h))
      self.precise_pair = (self.BALANCED_LINES and not strong_line and self.good >= len(h)
                           and median_confidence >= .75 and (width_span <= .12 or returned)
                           and all(frame.confidence >= .70 and frame.max_line_std <= precision_limit
                                   and frame.max_width_m <= 3.6 and frame.max_width_m-frame.min_width_m <= .08
                                   for _, frame, _ in h))
      if self.precise_pair:
        # A lower current probability can only use the existing 200 ms
        # continuation window. It cannot acquire or renew trusted_at.
        if g.confidence < .75 or returned:
          self.hysteresis = 'confidence'
      elif not strong_line:
        balanced = (self.BALANCED_LINES and g.confidence >= .80 and uncertainty <= .12 and width_span <= .15)
        supported = (g.confidence >= .70 and uncertainty <= .27 and
                     any(probs[i] >= .90 and stds[i] <= .20 for i in (1, 2)))
        if (spread > .05 or not (balanced or supported)) and not self._continuous_pair(model, speed, width_span):
          return 'confidence'
        self.hysteresis = 'confidence'
    if g.max_width_m > 3.6 and uncertainty > .20:
      self.hysteresis = 'precision'
    # A width change keeps the short limit even while confidence dips.
    self.measured_pair = (self.hysteresis == 'confidence' and abs(width_change) <= .12
                          and self._continuous_pair(model, speed, width_span))
    if self.hysteresis and not self._continuing(now):
      return self.hysteresis

    if self.paired_since is None:
      return f.blocked_by or 'feedback'
    if self.precise_pair and not self.active and now-self.paired_since < .10-1e-6:
      return 'confirming'

    return self._track_measurements(speed, measured, stamp, width_change)

  def _track_measurements(self, speed, measured, stamp, width_change):
    h = self.frames
    samples = list(h)
    tail = samples[-3:]
    self.offset = median(t[1].lane_offset for t in tail)
    heading_speed = median(t[1].lane_slope for t in tail) * speed
    self.arc = median(t[2] for t in tail) * speed**2
    if abs(self.arc) > .85 and not self.firm:
      self._reset()
      return 'bend'
    # Discount apparent movement from a single boundary changing the width.
    delta = self.offset - median(t[1].lane_offset for t in samples[:3])
    lateral = copysign(max(0., abs(delta)-.5*abs(width_change)), delta) / (h[-2][0]-h[1][0])
    self.heading_speed = heading_speed
    self.rate = self._tracking_rate(heading_speed, lateral)
    if self.hysteresis is None:
      self.trusted_at = stamp
      self.trusted_width = median(t[1].lane_width for t in tail)
    else:
      self.hysteresis_ticks += 1
    self.goal = self._goal(measured * speed**2)
    return 'lane'

  def _tracking_rate(self, heading_speed, lateral):
    """Use the lane tangent when the position difference is noisy or late."""
    rate = heading_speed + _bound(.4 * (lateral-heading_speed), .065)
    if self.hysteresis is not None or self.duration <= 100:
      return rate
    # The position difference spans a quarter second. Once tracking is
    # established, give the current heading priority when both estimates
    # show closing motion and the heading predicts a faster crossing.
    if rate*self.offset < 0. and heading_speed*rate > rate**2:
      weight = min(1., (self.duration-100)/25., max(0., (abs(heading_speed)-.06)/.06), abs(rate)/.06)
      rate += weight*(heading_speed-rate)
    # Near center, small fluctuations of either marking can reverse the
    # position derivative. Fade it back in as projected travel grows.
    reach = max(abs(self.offset), abs(self.offset+.85*rate), abs(.85*rate))
    if self.duration > 150 and reach < .08:
      rate += min(1., (self.duration-150)/50., (.08-reach)/.035)*(heading_speed-rate)
    # Inside a bend the heading can turn back toward center before the
    # older position samples catch up. Phase out their contribution from
    # 5 to 10 cm of inside error, once both lines are established.
    if self.arc*self.offset < 0.:
      weight = min(1., (self.duration-100)/25., abs(self.arc)/.15, max(0., (abs(self.offset)-.05)/.05))
      rate += weight*(heading_speed-rate)
    return rate

  def _goal(self, wheel):
    # Project displacement and heading through the measured Camry steering
    # delay. A fast approach requires unwinding before crossing the middle.
    lag = .42
    relative = _bound(wheel-self.arc, .20)
    forward = self.offset + lag*self.rate - .5*relative*lag**2
    arriving = self.rate - lag*relative
    # Smoothly return the extra effort to normal lane tracking between
    # 20 cm and 5 cm of projected error. Track heading and road arc through center.
    self.projected = forward
    x = min(1., max(0., (abs(forward)-.05)/.15)) if self.offset*forward > 0. else 0.
    self.recovery_gain = x*x*(3.-2.*x)
    target_rate = -_bound(forward*.85, .15)
    rate = .5*(self.rate+arriving)
    if self.rate*self.offset >= 0. and self.rate*rate < 0.:
      rate = 0.
    # Positive support means the road bends against lateral travel.
    # When it bends with travel, the projected position already credits
    # a wheel slowing the approach. Fade that credit out of the rate
    # term as motion builds. Keep the settled response near zero.
    support = self.arc * copysign(1., self.rate)
    if self.offset*self.rate < 0. and self.rate*relative > 0. and support < 0.:
      weight = min(1., abs(self.rate)/.06, abs(self.offset)/.04, -support/.05)
      rate += weight*(self.rate-rate)
    # Restore the ordinary correction through a fast crossing on a
    # straight or supporting bend. On the inside of a turn, anticipate
    # departure only when travel continues past center through the
    # steering delay. Fade in over the first 4 cm past that crossing.
    crossing = min((abs(self.rate)-.15)/.10, 1.+support/.10)
    if self.hysteresis is None and self.duration > 100 and support < 0. and self.rate*forward > 0.:
      departure = abs(self.offset + .70*self.rate)
      motion = min(1., (self.duration-100)/25., abs(forward)/.04, (-support-.04)/.10,
                   (abs(self.rate)-.055)/.06, (departure-.06)/.05)
      crossing = max(crossing, motion)
    distance = min(1., max(0., (abs(self.offset)-.04)/.09, crossing))
    limit = .18 + .09 * distance**2 * (3.-2.*distance)
    correction = _bound((rate-target_rate)/.44, limit)

    # Ease small corrections only while settled. Check the present offset,
    # the steering-delay projection and the next 0.85 s of lateral travel.
    # Keep full response to a fast crossing even if it ends near center.
    travel = .85*self.rate
    reach = max(abs(self.offset), abs(forward), abs(travel), abs(self.offset + travel))
    # Keep a gentle pull inside 2 cm and restore full tracking by 5.5 cm.
    fraction = min(1., max(0., (reach-.02)/.035))
    correction *= .30 + .70*fraction**2*(3.-2.*fraction)
    return _bound(self.arc+correction, self.CEILING)

  def _hold_arc(self):
    """Lateral acceleration of the road under the car, for the torque allowance."""
    return self.arc

  def _entry_reduction(self, prior, wheel, feedback):
    """Reduce only the extra inward turn on acquisition of a shallow bend.

    The wheel and previous target can already be turning farther into the
    bend than the road requires. Avoid adding the full position correction
    while the returned and pending torque are still unwinding that turn.
    This runs only after _target has verified both lines and the exact pair.
    """
    if self.hysteresis is not None or self.duration >= 85:
      self.entry_weight = 0.
      return 0.
    if self.duration and not self.entry_weight:
      return 0.
    side = copysign(1., self.offset)
    x = abs(self.offset)
    closing = -side*self.rate
    approaching = min(closing, -side*self.heading_speed)
    inward = side*(wheel-self.arc)
    if not (.12 < x < .35 and abs(self.arc) < .18 and approaching > -.07 and inward > -.08):
      self.entry_weight = 0.
      return 0.

    if not self.duration:
      # One 20 Hz camera frame spans five 0.008 m/s² curvature steps.
      # Keep the normal response when wheel and target disagree that much.
      pending = round(feedback.latest[1]*SCALE)
      turn = min(side*prior, side*wheel) - side*self.arc
      weight = min(1., side*self.arc/.04, (turn-.025)/.04, (.04-abs(prior-wheel))/.016,
                   (side*(self.goal-prior)-.04)/.08, (x-.15)/.05, (.35-x)/.05,
                   min(side*pending, side*feedback.returned_can)/80.)
      self.entry_weight = side*max(0., weight)
    if side*self.entry_weight <= 0.:
      self.entry_weight = 0.
      return 0.

    # Retain only the signed acquisition weight. Recompute the allowance
    # from current motion each tick and fade over the final quarter second.
    fade = max(0., min(1., (85-self.duration)/25., (.18-abs(self.arc))/.10,
                       (x-.12)/.06, (.35-x)/.05, (approaching+.07)/.04, (inward+.08)/.10))
    allowance = max(0., .30*x - 1.5*max(0., closing))
    extra = side*(self.goal-self.arc)
    return self.entry_weight*fade*max(0., extra-allowance)

  def _step(self, prior, wheel):
    # Reacquiring a bend can put the prior turn above the lane ceiling.
    # If drifting out and the wheel and lane still support that turn,
    # unwind more gradually down to the normal target. Never hold or add
    # effort above the ceiling. Resume normal release on the first tick
    # of recovery, weak evidence, or a change of direction.
    step = .008
    if (self.hysteresis is None and abs(self.offset) >= .10 and self.offset*self.rate > 0.
        and self.offset*self.arc > 0. and abs(self.goal) == self.CEILING and self.goal*prior > self.CEILING**2
        and self.goal*wheel > self.CEILING**2):
      step = .004
    # Below the ceiling, unwind more gradually only while the lane
    # arc, goal and wheel all oppose a fast crossing. A change of
    # direction or lost support restores the normal step immediately.
    elif (self.hysteresis is None and abs(self.rate) > .25 and abs(prior) <= self.CEILING
          and self.arc*self.rate > 0. and wheel*self.rate > 0. and self.goal*self.rate > 0.
          and self.goal*prior > self.goal**2):
      step *= 1. - .5 * min(1., (abs(self.rate)-.25)/.05)
    # Pace only small corrections on settled, shallow lanes. Restore the
    # normal step as soon as the projected travel or turn grows.
    if self.duration > 200 and self.hysteresis is None:
      reach = max(abs(self.offset), abs(self.offset + .85*self.rate), abs(.85*self.rate))
      blend = min(1., (self.duration-200)/50., (.08-reach)/.035,
                  (.20-abs(self.arc))/.10, (.18-abs(self.goal-prior))/.08)
      if blend > 0.:
        step *= 1. - .75*blend
    return prior + _bound(self.goal-prior, step)

  def choose(self, model, speed, stamp, now, recovery, *, ready, paired, blocked, previous, measured, fallback, clearance=False):
    self.hysteresis = None
    self.precise_pair = False
    wide = recovery.wide
    choosing = wide.opened is not None and not self.following_boundary
    self.ready = (ready and self.MIN_SPEED <= speed < self.MAX_SPEED and 0. <= now-stamp <= .10 and isfinite(previous) and isfinite(measured)
                  and not (wide.side or wide.direction or recovery.wide_target or choosing or wide.selected))
    if self.ready:
      self.reason = self._target(model, speed, stamp, now, recovery, paired, blocked, measured)
    else:
      self._reset()
      self.reason = 'excluded'
    old = self.active
    self.active = self.reason == 'lane'
    f, status = recovery.feedback, recovery.status
    reduction = 0.
    if old and not self.active:
      self.last_end = dict(at=round(now, 3), reason=self.reason, ticks=self.duration, offset_m=round(self.offset, 4),
                           target_can=f.target_can, returned_can=f.returned_can, exact=f.previous_exact,
                           blocked_by=f.blocked_by, pending_can=round(f.latest[1]*SCALE) if f.latest else None)
    if self.active:
      # The previous demand determines the reachable step only. Apply the
      # lane target every tick, without a midpoint dead band.
      prior = previous * speed**2
      self.runs += int(not old)
      wheel = measured * speed**2
      if self.bend_entry:
        reduction = self._entry_reduction(prior, wheel, f)
        if reduction:
          if self.last_entry is None or self.last_entry['run'] != self.runs:
            self.entry_runs += 1
            self.last_entry = dict(run=self.runs, at=round(now, 3), offset_m=self.offset, arc_mps2=self.arc,
                                   wheel_mps2=wheel, prior_mps2=prior, original_mps2=self.goal,
                                   reduction_mps2=reduction, ticks=0)
          self.entry_ticks += 1
          self.last_entry['ticks'] += 1
          self.goal -= reduction
      target = self._step(prior, wheel) / speed**2
      f.midpoint_active = True
      self.ticks += 1
      self.duration += 1
      difference = target - model.action.desiredCurvature
      status.update(centering_condition='consistent', centering_reference='midpoint', centering_run_ticks=self.duration,
                    centering_evidence_frames=len(self.frames), path_recovery_gate=None,
                    path_recovery_active=True, path_recovery_confirmed=True,
                    path_recovery_state='recovering' if difference else 'centered_or_recovering',
                    path_recovery_curvature_delta=difference, path_recovery_lane_offset_m=self.offset)
    else:
      self.duration = 0
      self.entry_weight = 0.
      target = fallback
    if not self.ready:
      self.handoff_until = 0.
    # Record the actual selected path separately from the background
    # recovery state. The lightweight recorder copies this snapshot.
    if self.active:
      status['centering_midpoint_check'] = dict(check='lane_reference', frames=len(self.frames),
                                                aim_mps2=self.goal, model_mps2=model.action.desiredCurvature*speed**2,
                                                final_mps2=target*speed**2, lane_mps2=self.arc, rate_mps=self.rate,
                                                left_m=self.offset, returned_can=f.returned_can,
                                                projected_m=self.projected, recovery_gain=self.recovery_gain)
    if self.bend_entry:
      status.update(lane_reference_entry_runs=self.entry_runs, lane_reference_entry_ticks=self.entry_ticks,
                    lane_reference_entry_reduction_mps2=reduction, lane_reference_last_entry=self.last_entry)
    status.update(lane_reference_active=self.active, lane_reference_last_end=self.last_end, lane_reference_reason=self.reason, lane_reference_ticks=self.ticks,
                  lane_reference_runs=self.runs, lane_reference_run_ticks=self.duration, lane_reference_frames=len(self.frames),
                  lane_reference_precise_pair=self.active and self.precise_pair,
                  lane_reference_goal_mps2=self.goal if self.active else None, lane_reference_arc_mps2=self.arc if self.active else None,
                  lane_reference_rate_mps=self.rate if self.active else None, lane_reference_checks=f.lane_checks,
                  lane_reference_misses=f.lane_misses, lane_reference_motor_limits=f.motor_checks,
                  lane_reference_hysteresis=self.hysteresis if self.active else None,
                  lane_reference_hysteresis_ticks=self.hysteresis_ticks)
    # A separate last-choice path. Never write the midpoint history, its
    # feedback state, torque allowance, or the wide-lane selection.
    available = (clearance and ready and not self.active and self.handoff_until < now
                 and recovery.geometry.condition == 'weak_lines' and not recovery.tracking_midpoint
                 and status.get('centering_reference') in ('model', 'line') and not status.get('path_recovery_active')
                 and not (wide.side or wide.direction or wide.opened is not None or recovery.wide_target)
                 and target == model.action.desiredCurvature and f.checked_at == now and f.can_keep_observation
                 and f.fresh_return and f.blocked_by not in ('release_miss', 'lane_step_miss'))
    exact = bool(paired and not blocked and f.previous_exact and f.latest and f.returned_can is not None
                 and abs(round(f.latest[1]*SCALE)-f.returned_can) <= 15)
    follow = self.line_return
    delta = follow.update(model, speed, stamp, now, measured, recovery, available, exact)
    status['line_return'] = dict(ticks=follow.ticks, active=bool(delta), anchor_m=follow.anchor,
                                 goal_m=follow.goal, side=follow.side, spent=follow.spent)
    if delta:
      status.update(centering_reference='line_return', centering_condition='consistent',
                    path_recovery_gate=None, path_recovery_active=True, path_recovery_confirmed=True,
                    path_recovery_state='recovering', path_recovery_curvature_delta=delta)
      return target+delta
    return target

  def finish(self, steer, eps, limits, recovery, pid, before_i, hold=0.):
    """Recompute one achievable packet. Never store a remainder or hold a release.

    hold is the steering request that the road arc under the car needs by
    itself, in the same units and sign as steer.
    """
    f = recovery.feedback
    now = f.checked_at
    if self.line_return.trim:
      # Do not accumulate a one-line correction in the common integrator.
      # The vehicle and driver limits downstream still apply.
      pid.i = before_i
      return steer
    if not (self.ready and isfinite(steer) and isfinite(eps) and f.latest and f.fresh_return
            and f.returned_can is not None and now is not None and limits.STEER_DELTA_UP == 15 and limits.STEER_DELTA_DOWN == 25):
      self.handoff_until = 0.
      return steer
    if self.active:
      # Pace fresh fallback requests for one camera confirmation window.
      self.handoff_until = now + .40
    if self.handoff_until <= 0. or now > self.handoff_until:
      return steer
    pending = round(f.latest[1]*SCALE)
    # card limits the pending request with this same motor torque, so its
    # next return is known. Pace the following command from that value.
    # Only the return confirms it.
    achievable = apply_meas_steer_torque_limits(pending, f.returned_can, eps, limits)
    raw = request = round(steer*SCALE)
    if self.active:
      # Motor torque can drop out for 10 to 40 ms and come straight back.
      # Size the allowance from its recent support, not one low reading.
      while self.motor and not 0. <= now-self.motor[0][0] <= self.MOTOR_MEMORY:
        self.motor.popleft()
      self.motor.append((now, eps))
      support = max(0., max(copysign(1., request)*m for _, m in self.motor))
      returning = request*self.rate > 0. and request*self.offset <= 0. and abs(self.rate) > abs(self.offset)*.85
      reserve = limits.STEER_DELTA_DOWN if returning else 2*limits.STEER_DELTA_DOWN
      # Only a request toward center can use extra steering. Allow a
      # buildup to Toyota's zero-motor envelope without waiting for EPS
      # to follow each step. The normal measured limit still applies.
      # Holding the bend is not a correction. On the inside of a bend the
      # arc's own torque points away from the midpoint, and a fixed floor
      # there left the car turning less than the road. Allow the arc's
      # torque plus the same reserve, within Toyota's zero-motor envelope.
      arc = max(0., copysign(1., request)*hold*SCALE) if isfinite(hold) else 0.
      tracking = max(2*reserve, round(support)+reserve, min(limits.STEER_ERROR_MAX, round(arc)+reserve))
      extra = max(0, limits.STEER_ERROR_MAX-tracking) if request*self.offset < 0. else 0
      # Level off below the largest request that feedback can confirm.
      allowance = tracking + round(self.recovery_gain*extra)
      if f.max_steer > f.MAX_STEER:
        allowance = min(1400, allowance)
      request = _bound(request, allowance)
    # The motor torque that will limit this request is not measured yet.
    # Take the rate step only. card applies the motor limit to the actual
    # command, and the return check recomputes it from the same inputs.
    step = apply_meas_steer_torque_limits(request, achievable, request if self.active else eps, limits)
    # The fallback can itself be stepping toward the midpoint after a
    # feedback gap. Require fresh lane evidence, a reachable pending command
    # and two exact returns before resuming. Never carry the earlier demand.
    resuming = (self.reason in ('sustained_limit', 'pending_step') and len(self.frames) == self.frames.maxlen and
                (step == 0 or step*self.frames[-1][1].lane_offset < 0.))
    if f.previous_exact and achievable == pending and (self.active or resuming):
      f.expected_step = (f.latest, step)
    if self.active and f.previous_exact:
      # Positive Toyota effort turns left, opposite the PID sign.
      if (step-raw)*(pid.i-before_i) > 0.:
        pid.i = before_i
    if self.active:
      recovery.status['centering_midpoint_check'].update(raw_can=raw, pending_can=pending, step_can=step,
                                                        achievable_pending_can=achievable, allowance_can=allowance,
                                                        limited_can=raw-request)
    return step/SCALE if step != raw else steer
