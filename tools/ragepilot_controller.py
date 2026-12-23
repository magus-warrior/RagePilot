"""Offline RAGE Pilot steering experiment for the TSS2 Camry.

The StarPilot recovery path and the two-line lane reference select one
curvature. Account for wheel travel once, in FrogPilot's shared feedback
error. Longitudinal profiles and the lead planner stay on their own path.

Use one instance per replay. Check recovery.feedback, update recovery,
call lane.choose and clip the selected curvature before steer(). Record
the resulting request with recovery.feedback.record after each tick.
Set predictive=True to try earlier release during a slowdown, or
buildup=True to try a gentler rise as the car starts to turn.
Set coordinated=True to include buildup and compare the two lane-motion
estimates. Pass observed=True to lane.choose only on an observed tick.
Set midpoint=True to combine the neighboring camera estimates or
combine=True to merge nearby effort changes on a slowdown. Either
includes coordinated=True. Use both to evaluate their interaction.
Set entry=True independently to ease a new inward turn on a shallow
bend. This also requires observed=True on measured lane.choose ticks.
For a matched comparison against v57 feedback, set wheel_response=False
on both runs and vary entry alone. The default includes the experimental
wheel feedback even when all the other switches are off.
This module has no messaging, CAN output or runtime selection hook.
"""
from collections import deque
from math import copysign, isfinite, radians
from statistics import median

import numpy as np

from openpilot.selfdrive.car import apply_meas_steer_torque_limits
from openpilot.selfdrive.car.toyota.values import TOYOTA_STEER_COMMAND_SCALE as SCALE
from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import FrogPilotCamryTorque, SteeringErrorFilter
from openpilot.selfdrive.frogpilot.toadpilot import TOADPILOT_FINGERPRINT
from openpilot.selfdrive.toad_modeld.camry_lane_reference import CamryLaneReference
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery


class WheelResponse:
  """Measure the preceding 50 ms of travel or forecast the following 50 ms.

  Coefficients are optional for an offline comparison with the fitted model.
  The default path needs no fitted parameters.
  """

  def __init__(self, weights=None):
    if weights is not None and (len(weights) != 60 or not all(map(isfinite, weights))):
      raise ValueError('expected 60 finite coefficients')
    self.weights = tuple(weights) if weights is not None else None
    self.history = deque(maxlen=21)

  def observe(self, stamp, output_time, speed, angle, offset, rate, eps, driver, roll, returned):
    history = self.history
    if not (all(map(isfinite, (stamp, output_time, speed, angle, offset, rate, eps, driver, roll, returned))) and
            abs(stamp-output_time) < .004 and 10. <= speed < 25. and abs(angle-offset) < 18. and abs(returned) < 1200):
      history.clear()
      return None
    if history and not (.005 <= stamp-history[-1][0] <= .015 and .005 <= output_time-history[-1][1] <= .015):
      history.clear()
    history.append((stamp, output_time, angle, eps, driver, returned, speed))
    if len(history) < 21 or abs(stamp-history[0][0]-.20) >= .005 or abs(stamp-history[-6][0]-.05) >= .005:
      return None

    if self.weights is None:
      return angle-history[-6][2]

    # Order matches the offline fit. Angle, rate, motor torque, driver
    # torque and roll, then sensor differences and the returned command.
    past = [history[-1-j] for j in (2, 4, 6, 10, 15, 20)]
    z = (speed-17.5)/7.5
    groups = ((angle-offset, rate, eps, driver, roll),
              [angle-x[2] for x in past]+[eps-x[3] for x in past]+[driver-x[4] for x in past],
              (returned,), [returned-x[5] for x in past])
    values = (scale*value for group in groups for scale in (1., z) for value in group)
    return sum(weight*value for weight, value in zip(self.weights, values))


class ResponseFilter(SteeringErrorFilter):
  """Revise one feedback error before proportional and friction compensation."""

  def __init__(self):
    super().__init__()
    self.travel = self.applied = self.ease = self.target = 0.

  def update(self, error, eligible, window=5):
    residual = super().update(error, eligible, window)
    # Consume this observation once. Never queue a steering request.
    travel, ease = self.travel, self.ease
    self.travel = self.ease = 0.
    self.applied = 0.
    if residual*travel > 0.:
      self.applied = copysign(min(abs(travel), .75*abs(residual), .12), residual)
    if ease:
      opposing = max(0., min(1., -self.target*copysign(1., residual)/.04))
      # Strong experimental attenuation near the midpoint. The lane
      # feedforward stays intact even when feedback opposes the goal.
      portion = ease * (.90 + .05*opposing)
      self.applied += portion*(residual-self.applied)
    return residual-self.applied


def ease_approach(request, pending, returned, eps, limits, *, motion, angular_rate, gain, factor, error, reference):
  """Begin releasing torque when the projected wheel travel exceeds the remaining error.

  Positive Toyota torque turns left. PID error and acceleration are positive
  right. The pending request is still provisional. Keep stronger releases
  intact and never initiate a change of direction.
  """
  if not (all(map(isfinite, (request, pending, returned, eps, motion, angular_rate, gain, factor, error, reference))) and
          0. < motion <= 1. and gain > 0. and factor > 0. and limits.STEER_DELTA_UP == 15 and limits.STEER_DELTA_DOWN == 25 and
          request*pending > 0. and pending*returned > 0. and pending*angular_rate > 0. and
          pending*error < 0. and
          apply_meas_steer_torque_limits(pending, returned, eps, limits) == pending):
    return request
  direction = copysign(1., request)
  rise = max(0., (pending-reference)*direction)

  # Approximate the release time of the effort above the last 50–150 ms
  # of confirmed commands. Both estimates are bounded offline hypotheses.
  horizon = min(.14, .05 + .01*rise/limits.STEER_DELTA_DOWN)
  rolling = .04*abs(angular_rate)*gain
  in_flight = rise*factor/SCALE*min(.75, horizon/.18)
  remaining = -error*direction
  # All three terms are in m/s². Keep a nonzero request in the same
  # direction. The normal Camry output limits still apply downstream.
  excess = rolling+in_flight-remaining
  if rolling+in_flight < .04 or excess <= 0.:
    return request
  reduction = motion*min(1., excess/.04)
  release = min(abs(pending)-1, round(limits.STEER_DELTA_DOWN*reduction))
  if release <= 0:
    return request
  cap = abs(pending)-release
  return copysign(min(abs(request), cap/SCALE), request)


def ease_buildup(request, pending, returned, eps, limits, *, share, offset, travel, desired, measured, departure=None):
  """Soften a same-direction increase near center once the turn has begun.

  Use confirmed and reachable pending torque to establish direction. The
  accelerations are the PID setpoint and wheel-based estimate in m/s².
  Positive Toyota torque and wheel angle turn left, positive acceleration
  turns right. Keep the existing release and sign change paths intact.
  """
  if not (all(map(isfinite, (request, pending, returned, eps, share, offset, travel, desired, measured))) and
          0. < share <= 1. and limits.STEER_DELTA_UP == 15 and limits.STEER_DELTA_DOWN == 25 and
          request*pending > 0. and pending*returned > 0. and abs(request*SCALE) > abs(pending) and
          apply_meas_steer_torque_limits(pending, returned, eps, limits) == pending):
    return request

  direction = copysign(1., request)
  progress = travel*direction
  # Only pace the start of the rise, with full effect at 100–200 units.
  # Restore full response by 300 units, outside 3 cm,
  # when turning away, or once the wheel travels 0.60° within 50 ms.
  scale = min(1., (abs(pending)-80)/20, (300-abs(pending))/100, -measured*direction/.02, -desired*direction/.08,
              (progress+.20)/.15, (.60-progress)/.30, (.03-abs(offset))/.015)
  step = limits.STEER_DELTA_UP-round(13*share*max(0., scale))
  # When heading has already strengthened the lane demand and the wheel
  # is moving into that correction, avoid an additional increase in torque.
  if departure is not None and pending*departure.goal < 0. and pending*measured < 0.:
    pace = min(share, (.04-abs(offset))/.015, (.20-abs(departure.arc))/.10,
               (abs(pending)-60)/30., (300-abs(pending))/80., (progress-.10)/.25, abs(departure.rate_change)/.010)
    step = min(step, limits.STEER_DELTA_UP-round(limits.STEER_DELTA_UP*max(0., pace)))
  if step == limits.STEER_DELTA_UP:
    return request
  return copysign(min(abs(request), (abs(pending)+step)/SCALE), request)


class MidpointSmoother:
  """Blend each end of the existing position difference at its original time."""

  def __init__(self):
    self.clear()

  def clear(self, stamp=None):
    self.near = False
    # Rejected evidence cannot start a blend later on the same frame.
    self.stamp = stamp
    self.adjustment = self.rate_adjustment = 0.

  @staticmethod
  def _center(triple, speed):
    # The median normally describes the middle frame. Align the neighboring
    # positions to that time before combining them. On a constant heading
    # all three estimates then agree, even with uneven frame spacing.
    at = triple[1][0]
    points = [g.lane_offset + (at-t)*speed*g.lane_slope for t, g, _ in triple]
    return (points[0] + 2.*points[1] + points[2])*.25

  def update(self, lane, speed, heading, lateral):
    h = list(lane.frames)
    if (not lane.share or lane.hysteresis or lane.observed_at is None or len(h) != 8 or
        not all(map(isfinite, (speed, lane.offset, lane.arc, heading, lateral, lane.share))) or
        not (10. <= speed < 25. and 0. < lane.share <= 1. and abs(lane.offset) < .060 and abs(lane.arc) < .20 and abs(heading) < .15) or
        any(not all(map(isfinite, (g.lane_offset, g.lane_slope, g.lane_width))) for _, g, _ in h) or
        any(not .030 <= right[0]-left[0] <= .070 for left, right in zip(h, h[1:]))):
      self.clear(h[-1][0] if h else None)
      return lateral
    # The torque loop runs faster than the camera. One frame contributes
    # one estimate. Keep the unmodified heading and wheel response live.
    stamp = h[-1][0]
    if self.stamp == stamp:
      return lateral+self.rate_adjustment
    if self.stamp is not None and not .030 <= stamp-self.stamp <= .070:
      self.clear()
    self.stamp = stamp
    self.adjustment = self.rate_adjustment = 0.
    # Hysteresis selects the blend. The gain itself varies continuously
    # with distance. There is no band in which centering is disabled.
    self.near = abs(lane.offset) < (.060 if self.near else .045)
    if not self.near:
      return lateral
    old, new = h[:3], h[-3:]
    offset = self._center(new, speed)
    delta = offset - self._center(old, speed)
    width = median(g.lane_width for _, g, _ in new) - median(g.lane_width for _, g, _ in old)
    if not all(map(isfinite, (offset, delta, width))):
      self.clear(h[-1][0] if h else None)
      return lateral
    # Preserve the normal discount for an apparent shift in just one line.
    rate = copysign(max(0., abs(delta)-.5*abs(width)), delta)/(new[1][0]-old[1][0])
    weight = lane.share*min(1.-abs(lane.offset)/.060, (.20-abs(lane.arc))/.10, (.15-abs(heading))/.05)
    self.adjustment = weight*(offset-lane.offset)
    self.rate_adjustment = weight*(rate-lateral)
    return lateral+self.rate_adjustment


class NearbyCorrections:
  """Recalculate one rise using the last eight achievable changes in effort."""

  def __init__(self):
    self.changes = deque(maxlen=8)
    self.clear()

  def clear(self):
    self.changes.clear()
    self.last = None
    self.side = 0.
    self.moving = self.near = False
    self.adjustment = 0

  def revise(self, lane, f, now, travel, request, paced, eps, limits):
    # The base lane reference has already checked the allowable torque,
    # the reachable pending request and the pair of prior publications.
    if not (lane.active and lane.ready and lane.observed_at == now and not lane.hysteresis and
            f.checked_at == now and f.fresh_return and f.previous_exact and not f.blocked_by and
            f.latest and f.returned_can is not None and f.output_time is not None and 0. <= now-f.output_time <= .015 and
            travel is not None and all(map(isfinite, (travel, request, paced, eps, f.latest[1], f.returned_can,
                                                      lane.share, lane.offset, lane.projected, lane.rate, lane.arc))) and
            0. < lane.share <= 1. and abs(lane.offset) < .06 and abs(lane.projected) < .09 and
            abs(lane.rate) < .14 and abs(lane.arc) < .20 and limits.STEER_DELTA_UP == 15 and limits.STEER_DELTA_DOWN == 25):
      self.clear()
      return paced
    pending = round(f.latest[1]*SCALE)
    step = round(paced*SCALE)
    if not (f.expected_step == (f.latest, step) and pending*request > 0. and
            pending*f.returned_can > 0 and step*pending > 0 and
            apply_meas_steer_torque_limits(pending, f.returned_can, eps, limits) == pending):
      self.clear()
      return paced
    if self.side*pending <= 0. or self.last is None or not .005 <= now-self.last <= .015:
      self.clear()
    self.last = now
    self.side = copysign(1., pending)
    self.near = abs(lane.offset) < (.060 if self.near else .045)
    self.moving = abs(travel) >= (.10 if self.moving else .25)
    self.adjustment = 0
    change = abs(step)-abs(pending)
    self.changes.append(change)
    # Every release contributes to the next estimate and passes immediately.
    # A real reversal starts over. A sustained ramp recovers the full step.
    if change <= 0 or not (self.near and self.moving) or len(self.changes) < 2:
      return paced
    share = min(lane.share, (.20-abs(lane.arc))/.10, (.09-abs(lane.projected))/.03, (.14-abs(lane.rate))/.04)
    blend = share*(1.-abs(lane.offset)/.060)
    mean = max(0., sum(self.changes)/len(self.changes))
    rise = max(1, min(change, round(change+blend*(mean-change))))
    adjusted = int(self.side)*(abs(pending)+rise)
    if adjusted == step or apply_meas_steer_torque_limits(adjusted, pending, eps, limits) != adjusted:
      return paced
    self.adjustment = adjusted-step
    return adjusted/SCALE


class DriftLaneReference(CamryLaneReference):
  """Compare the lane tangent with measured motion on a short, clear approach.

  Only the last tick's slowdown estimate can carry over to choose(). The
  underlying reference still checks eligibility, continuity and feedback.
  """

  def __init__(self):
    super().__init__()
    self.midpoint = None
    self.clear_motion()

  def clear_motion(self):
    self.slowdown = None
    self.speed = 0.
    self.observed_at = None
    self.share = self.heading_speed = self.rate_change = 0.

  def choose(self, model, speed, stamp, now, recovery, *, observed=False, **kwargs):
    prior = self.slowdown
    self.clear_motion()
    self.speed = speed
    if observed and isfinite(now):
      self.observed_at = now
      if prior and self.active and .005 <= now-prior[0] <= .015:
        self.share = prior[1]
    choice = super().choose(model, speed, stamp, now, recovery, **kwargs)
    if self.midpoint and not self.active:
      self.midpoint.clear(self.stamp)
    return choice

  def _goal(self, wheel):
    if not self.midpoint or not self.midpoint.adjustment:
      return super()._goal(wheel)
    # Use the blended midpoint only to compute this goal. All camera
    # eligibility checks and torque allowances keep the observed offset.
    observed = self.offset
    self.offset += self.midpoint.adjustment
    try:
      return super()._goal(wheel)
    finally:
      self.offset = observed

  def _tracking_rate(self, heading_speed, lateral):
    if self.midpoint:
      lateral = self.midpoint.update(self, self.speed, heading_speed, lateral)
    rate = super()._tracking_rate(heading_speed, lateral)
    self.heading_speed = heading_speed
    self.rate_change = 0.
    # Give the tangent extra weight only when both estimates show
    # departure and the heading indicates faster outward travel.
    if (self.duration < 20 or self.hysteresis or not 0. < self.share <= 1. or
        heading_speed*rate <= rate**2 or self.offset*rate <= 0.):
      return rate
    # Require at least 1 cm of projected travel over the same 0.85 s
    # used by the centering band. Fade back to normal tracking by 4 cm.
    weight = max(0., min(self.share, (.20-abs(self.arc))/.10, (.13-abs(heading_speed))/.04,
                         abs(self.offset)/.012, abs(heading_speed)/.03))
    weight *= max(0., min(1., (abs(heading_speed)-abs(rate))/.02))
    weight *= max(0., min(1., (.04-abs(self.offset))/.015, (.85*abs(rate)-.01)/.015))
    self.rate_change = weight*(heading_speed-rate)
    return rate+self.rate_change

  def approach_share(self, history, desired, measured):
    """Ease only feedback opposing an emerging correction on reacquisition."""
    heading = self.heading_speed
    if (len(history) < 5 or not 5 <= self.duration < 30 or self.hysteresis or
        not all(map(isfinite, (heading, self.offset, self.rate, self.arc, self.goal, desired, measured))) or
        self.goal*desired <= 0. or measured*desired <= desired**2 or self.offset*heading >= 0. or
        heading*self.goal <= 0. or self.rate*heading <= 0. or abs(self.rate) >= abs(heading) or
        abs(desired) > .20 or abs(measured) > .20):
      return 0.
    elapsed = history[-1][0]-history[0][0]
    if not .03 <= elapsed <= .21:
      return 0.
    decel = (history[0][-1]-history[-1][-1])/elapsed
    weight = max(0., min(1., (30-self.duration)/10., (decel-.5)/.4, (.07-abs(self.offset))/.02,
                         (.15-abs(self.arc))/.10, (.13-abs(heading))/.04, abs(heading)/.05))
    return weight*(1.-abs(self.rate/heading))


class EntryLaneReference(DriftLaneReference):
  """Ease one new inward turn while taking over a shallow bend.

  Remember only how closely the wheel and prior target agreed on entry.
  Recompute the correction from the current lane, never a stored command.
  A right turn and a left-of-center position both have positive sign.
  """

  def __init__(self):
    super().__init__()
    self.feedback = None
    self.clear_entry()

  def clear_entry(self):
    self.entry_weight = 0.
    self.entry_last = None
    self.entry_adjustment = 0.

  def choose(self, model, speed, stamp, now, recovery, *, previous, **kwargs):
    self.entry_adjustment = 0.
    self.prior_turn = previous * speed**2
    self.feedback = recovery.feedback
    try:
      choice = super().choose(model, speed, stamp, now, recovery, previous=previous, **kwargs)
    finally:
      self.feedback = None
      self.prior_turn = None
    if not self.active:
      self.clear_entry()
    return choice

  def _weight(self, side, wheel, target):
    # At takeover the new lane goal must add to an established inward
    # turn. Both the confirmed and pending effort still oppose that turn.
    f = self.feedback
    if not (f and f.latest and f.returned_can is not None and self.observed_at is not None and
            f.previous_exact and f.fresh_return and not f.blocked_by and f.checked_at == self.observed_at and
            f.output_time is not None and 0. <= self.observed_at-f.output_time <= .015 and
            all(map(isfinite, (self.prior_turn, f.latest[1], f.returned_can)))):
      return 0.
    pending = round(f.latest[1]*SCALE)
    turn = min(side*self.prior_turn, side*wheel) - side*self.arc
    # One 20 Hz frame at the existing 0.008 m/s² step covers 0.04 m/s².
    # Preserve the usual response if the wheel and target disagree by
    # that much, if steering into the bend is weak, or if leaving quickly.
    return max(0., min(1., side*self.arc/.04, (turn-.025)/.04,
                       (.04-abs(self.prior_turn-wheel))/.016, (side*(target-self.prior_turn)-.04)/.08,
                       (abs(self.offset)-.15)/.05, (.35-abs(self.offset))/.05,
                       min(side*pending, side*f.returned_can)/80.))

  def _goal(self, wheel):
    self.entry_adjustment = 0.
    target = super()._goal(wheel)
    side = copysign(1., self.offset)
    x = abs(self.offset)
    closing = -side * self.rate
    approaching = min(closing, -side*self.heading_speed)
    inward = side * (wheel-self.arc)
    if (self.hysteresis is not None or self.duration >= 85 or
        not all(map(isfinite, (wheel, target, self.offset, self.arc, self.rate, self.heading_speed))) or
        not (.12 < x < .35 and abs(self.arc) < .18 and approaching > -.07 and inward > -.08)):
      self.clear_entry()
      return target

    if self.duration == 0:
      self.entry_weight = side * self._weight(side, wheel, target)
    if side*self.entry_weight <= 0.:
      self.clear_entry()
      return target
    # Filled-in replay ticks cannot start or apply a correction. They
    # still consume time. The base lane gates check every control tick.
    if self.observed_at is None:
      return target
    # Keep only the entry weight through at most two missing recorder
    # samples. A real gap in the command / feedback stream fails the
    # base lane gates, even inside this interval.
    if self.entry_last is not None and not .005 <= self.observed_at-self.entry_last <= .035:
      self.clear_entry()
      return target
    self.entry_last = self.observed_at
    # Fade over the last 0.25 s of the 0.85 s approach. Retain the
    # measured arc and any correction already countering a crossing.
    weight = max(0., min(1., (85-self.duration)/25., (.18-abs(self.arc))/.10,
                         (x-.12)/.06, (.35-x)/.05, (approaching+.07)/.04, (inward+.08)/.10))
    cap = max(0., .30*x - 1.5*max(0., closing))
    extra = side * (target-self.arc)
    self.entry_adjustment = self.entry_weight * weight * max(0., extra-cap)
    return target-self.entry_adjustment


class RagePilotController(FrogPilotCamryTorque):
  """Replay-only controller using the existing Toyota output and handoff checks."""

  def __init__(self, CP, CI, weights=None, *, predictive=False, buildup=False, coordinated=False, entry=False,
               midpoint=False, combine=False, wheel_response=True):
    coordinated = coordinated or midpoint or combine
    if not wheel_response and (predictive or buildup or coordinated or weights is not None):
      raise ValueError('slowdown and fitted-response experiments require wheel_response')
    self.wheel_response = wheel_response
    self.nearby = NearbyCorrections() if combine else None
    self.entry = entry
    self.coordinated = coordinated
    buildup = buildup or coordinated
    if buildup and (predictive or weights is not None):
      raise ValueError('buildup requires measured angle history without predictive release')
    self.buildup = buildup
    if predictive and weights is not None:
      raise ValueError('predictive damping requires measured angle history')
    self.predictive = predictive
    if CP.carFingerprint != TOADPILOT_FINGERPRINT or CP.carName != 'toyota' or CP.lateralTuning.which() != 'torque':
      raise ValueError('Camry TSS2 torque controller required')
    self.response = WheelResponse(weights)
    self.recovery = ModelPathRecovery()
    if entry:
      self.lane = EntryLaneReference()
    else:
      self.lane = DriftLaneReference() if coordinated else CamryLaneReference()
    if midpoint:
      self.lane.midpoint = MidpointSmoother()
    super().__init__(CP, CI)

  def _reset_history(self):
    super()._reset_history()
    self.error_filter = ResponseFilter()
    self.preview_delta_can = 0
    self.response.history.clear()
    if self.coordinated or self.entry:
      self.lane.clear_motion()
      if self.lane.midpoint:
        self.lane.midpoint.clear()
    if self.nearby:
      self.nearby.clear()
    if self.entry:
      self.lane.clear_entry()
    self.build_share = 0.
    self.travel_deg = None
    self.motion = 0.

  def prepare(self, cs, stamp, now, vm, params, valid):
    if not self.wheel_response:
      # Comparisons against base steering must include the unmodified
      # torque feedback even on a deceleration within a bend.
      return
    lane, f = self.lane, self.recovery.feedback
    self.error_filter.travel = self.error_filter.applied = 0.
    self.build_share = 0.
    self.travel_deg = None
    self.error_filter.ease = 0.
    wide = self.recovery.wide
    if not (valid and lane.ready and lane.active and not lane.hysteresis and f.previous_exact and
            not (wide.side or wide.direction or wide.opened is not None or wide.selected or self.recovery.wide_target) and
            f.fresh_return and not f.blocked_by and f.checked_at == now and
            f.returned_can is not None and f.output_time is not None and
            stamp is not None and 0. <= now-stamp <= .03 and 0. <= now-f.output_time <= .015 and
            all(map(isfinite, (lane.offset, lane.projected, lane.rate, lane.arc, lane.goal))) and
            cs.canValid and cs.gearShifter == 'drive' and not (cs.standstill or cs.steerFaultTemporary or cs.steerFaultPermanent or
            cs.steeringPressed or cs.leftBlinker or cs.rightBlinker or cs.brakePressed or cs.gasPressed or
            self.driver_hold_frames or self.return_limit is not None)):
      self.response.history.clear()
      self.motion = 0.
      return
    v = cs.vEgo
    change = self.response.observe(stamp, f.output_time, v, cs.steeringAngleDeg, params.angleOffsetDeg, cs.steeringRateDeg,
                                   cs.steeringTorqueEps, cs.steeringTorque, params.roll, f.returned_can)
    self.travel_deg = change
    if change is None or not isfinite(change):
      self.motion = 0.
      return
    # The lane reference handles position, heading and road arc. Protect
    # fast crossings and taper this adjustment back out as travel grows.
    reach = max(abs(lane.offset), abs(lane.projected), abs(lane.rate)*.60)
    decel = (self.response.history[0][-1]-v)/.2
    share = max(0., min(1., (.10-reach)/.045, (.25-abs(lane.arc))/.1, (.13-abs(lane.rate))/.05,
                          (decel-.6)/.65, (v-10.-.50*decel)))
    # Decay only the amount of easing over at most half a second at
    # 100 Hz. Sign and demand are recomputed every tick. Fade out before
    # the existing lane reference hands back at 10 m/s.
    self.motion = max(0., self.motion-.02, min(1., (abs(change)-.25)/.25)) if share else 0.
    self.error_filter.ease = share*self.motion
    # Start easing the rise only once slowdown reaches the full wheel-travel threshold.
    self.build_share = max(0., min(share, (decel-1.25)/.65))
    self.error_filter.target = lane.goal
    if self.error_filter.ease:
      # Positive wheel angle turns left. Positive lateral PID error turns right.
      factor = vm.curvature_factor(v)
      if not (isfinite(factor) and factor > 0. and isfinite(vm.sR) and vm.sR > 0.):
        self.build_share = self.error_filter.ease = self.motion = 0.
        self.response.history.clear()
        return
      self.error_filter.travel = -self.error_filter.ease*radians(change)*factor*v**2/vm.sR

  def steer(self, active, cs, stamp, now, vm, params, limited, curvature, target, clipped, delay, llk, model, toggles, fresh, limits, observed=True):
    """Return paced request, angle, PID log and the original unpaced request."""
    lane, recovery = self.lane, self.recovery
    direct = lane.active and curvature == target and not clipped
    observed = observed and (not self.coordinated or lane.observed_at == now)
    self.prepare(cs, stamp, now, vm, params, active and direct and fresh and observed)
    if self.nearby and self.travel_deg is None:
      self.nearby.clear()
    if self.coordinated:
      if lane.midpoint and self.travel_deg is None:
        lane.midpoint.clear(lane.stamp)
      lane.slowdown = (now, self.build_share) if self.build_share else None
      if self.response.history:
        measured = -vm.calc_curvature(radians(cs.steeringAngleDeg-params.angleOffsetDeg), cs.vEgo, params.roll)
        share = lane.approach_share(self.response.history, curvature*cs.vEgo**2, measured*cs.vEgo**2)
        if share:
          self.error_filter.target = lane.goal
          self.error_filter.ease = max(share, self.error_filter.ease)
    self.preview_delta_can = 0
    motion = self.error_filter.ease
    before_i = self.pid.i
    raw, angle, log = self.update(active, cs, vm, params, limited, curvature, clipped, delay, llk, model, toggles,
                                  fresh_inputs=fresh, ordinary_lane=direct,
                                  centering=direct or (recovery.tracking_midpoint and curvature == target),
                                  lane_reference=direct or (recovery.recovery.lane_demand is not None and curvature == target))
    # As in controlsd, steer is serialized to float32 before pacing.
    request = float(np.float32(raw))
    if (active and not clipped and not self.driver_hold_frames and self.return_limit is None and cs.canValid and
        not (cs.steeringPressed or cs.gasPressed or cs.brakePressed or cs.leftBlinker or cs.rightBlinker)):
      if not direct and curvature == target:
        request = recovery.pace_city_request(request, cs.steeringTorqueEps, limits, roll=params.roll if fresh else 0.)
      f = recovery.feedback
      if self.predictive and direct and motion > 0. and f.latest and isfinite(f.latest[1]):
        h = self.response.history
        # Detect a change of direction using the newer angle pair.
        fast = (h[-1][2]-h[-3][2])/(h[-1][0]-h[-3][0])
        if fast*self.travel_deg > 0. and abs(self.travel_deg) >= .25:
          adjusted = ease_approach(request, round(f.latest[1]*SCALE), f.returned_can, cs.steeringTorqueEps, limits,
                                   motion=motion, angular_rate=fast, gain=radians(1.)*vm.curvature_factor(cs.vEgo)*cs.vEgo**2/vm.sR,
                                   factor=self.torque_params.latAccelFactor, error=log.desiredLateralAccel-log.actualLateralAccel,
                                   reference=sum(h[-i][5] for i in range(6, 17))/11.)
          self.preview_delta_can = round(adjusted*SCALE)-round(request*SCALE)
          # Keep the PID from integrating against the earlier release.
          if (adjusted-request)*(self.pid.i-before_i) > 0.:
            self.pid.i = before_i
          request = adjusted
      if self.buildup and direct and self.build_share and f.latest and isfinite(f.latest[1]):
        adjusted = ease_buildup(request, round(f.latest[1]*SCALE), f.returned_can, cs.steeringTorqueEps, limits,
                                share=self.build_share, offset=lane.offset, travel=self.travel_deg,
                                desired=log.desiredLateralAccel, measured=log.actualLateralAccel,
                                departure=lane if self.coordinated else None)
        self.preview_delta_can = round(adjusted*SCALE)-round(request*SCALE)
        if (adjusted-request)*(self.pid.i-before_i) > 0.:
          self.pid.i = before_i
        request = adjusted
      prior = request
      request = lane.finish(request, cs.steeringTorqueEps, limits, recovery, self.pid, before_i)
      if self.nearby and direct and self.travel_deg is not None:
        revised = self.nearby.revise(lane, f, now, self.travel_deg, prior, request, cs.steeringTorqueEps, limits)
        if revised != request:
          if (revised-request)*(self.pid.i-before_i) > 0.:
            self.pid.i = before_i
          # The next check must verify the final publication, never the
          # intermediate step. Do not touch the actual return or limits.
          step = round(revised*SCALE)
          f.expected_step = (f.latest, step)
          recovery.status['centering_midpoint_check']['step_can'] = step
          request = revised
      log.output, log.i = request, float(self.pid.i)
    return float(np.float32(request)), angle, log, raw
