"""RAGE Pilot centering for the Camry TSS2 torque controller.

Retain the normal lane target, FrogPilot tune and Toyota command checks.
During a straight slowdown, account for wheel movement that has already
happened before building more torque close to the measured midpoint.
"""
import os
from collections import deque
from itertools import pairwise
from math import copysign, isfinite, radians, sqrt
from pathlib import Path
from statistics import median

import numpy as np

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car import apply_meas_steer_torque_limits
from openpilot.selfdrive.car.toyota.values import TOYOTA_STEER_COMMAND_SCALE as SCALE
from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import FrogPilotCamryTorque, SteeringErrorFilter
from openpilot.selfdrive.frogpilot.ragepilot import RAGEPILOT_FINGERPRINT
from openpilot.selfdrive.toad_modeld.apex_clearance import ClearanceLine
from openpilot.selfdrive.toad_modeld.apex_lines import ApexLines, parallel_jitter, parallel_spread, preview_growth
from openpilot.selfdrive.toad_modeld.apex_observer import ApexObserver
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory, ramp
from openpilot.selfdrive.toad_modeld.single_line_clearance import samples
from openpilot.selfdrive.toad_modeld.camry_lane_reference import CamryLaneReference, _bound, _preview
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery, lane_geometry


STEERING_MODE_KEY = 'RagePilotSteeringMode'


def unified_apex_enabled():
  """Read once at acquisition of the controller. A missing option selects v67."""
  configured = os.getenv('RAGEPILOT_APEX_OBSERVER')
  if configured is not None:
    return configured in ('smooth', 'uni')
  try:
    return Path('/data/toadpilot/apex-observer').read_bytes().strip() == b'uni'
  except OSError:
    return False


def steering_mode(params, *, startup=True):
  """Only explicit valid preferences can request a change during a drive."""
  value = params.get(STEERING_MODE_KEY)
  default = ('apex' if not value else 'solo') if startup else None
  return {b'apex': 'apex', b'pulse': 'carrot', b'carrot': 'carrot', b'solo': 'solo'}.get(value, default)


class WheelResponse:
  """Measure wheel travel over 50 ms and deceleration over 200 ms."""

  def __init__(self):
    self.history = deque(maxlen=21)

  def observe(self, stamp, output_time, speed, angle, offset, rate, eps, driver, roll, returned):
    history = self.history
    if not (all(map(isfinite, (stamp, output_time, speed, angle, offset, rate, eps, driver, roll, returned))) and
            abs(stamp-output_time) < .004 and 10. <= speed < 25. and abs(angle-offset) < 18. and abs(returned) < 1200):
      history.clear()
      return None
    if history and not (.005 <= stamp-history[-1][0] <= .015 and .005 <= output_time-history[-1][1] <= .015):
      history.clear()
    history.append((stamp, output_time, angle, speed))
    if len(history) < 21 or abs(stamp-history[0][0]-.20) >= .005 or abs(stamp-history[-6][0]-.05) >= .005:
      return None

    return angle-history[-6][2]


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
      # Attenuate feedback near the midpoint. The lane
      # feedforward stays intact even when feedback opposes the goal.
      portion = ease * (.90 + .05*opposing)
      self.applied += portion*(residual-self.applied)
    return residual-self.applied


def ease_buildup(request, pending, returned, eps, limits, *, share, offset, travel, desired, measured, departure):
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
  if pending*departure.goal < 0. and pending*measured < 0.:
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
    super().__init__(bend_entry=True)
    self.midpoint = MidpointSmoother()
    self.clear_motion()

  def clear_motion(self):
    self.slowdown = None
    self.speed = 0.
    self.observed_at = None
    self.share = self.rate_change = 0.

  def choose(self, model, speed, stamp, now, recovery, *, observed=True, **kwargs):
    prior = self.slowdown
    self.clear_motion()
    self.speed = speed
    if observed and isfinite(now):
      self.observed_at = now
      if prior and self.active and .005 <= now-prior[0] <= .015:
        self.share = prior[1]
    choice = super().choose(model, speed, stamp, now, recovery, **kwargs)
    if not self.active:
      self.midpoint.clear(self.stamp)
    return choice

  def _goal(self, wheel):
    if not self.midpoint.adjustment:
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
    lateral = self.midpoint.update(self, self.speed, heading_speed, lateral)
    rate = super()._tracking_rate(heading_speed, lateral)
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


class LaneMotion:
  """Position and drift across the lane from measured displacement and direction.

  Each camera frame's midpoint and lane direction carry a centimetre or two
  of jitter. Here they are smoothed over several frames. The wheel's
  measured turn fills in between frames, relative to a neutral turn that is
  itself learned from the measured lane direction. Changes in the near-field
  road arc move the neutral turn. The longer preview anticipates upcoming
  curvature in the steering target without advancing the motion estimate
  by the same amount. Pulse and Apex share this estimate.
  """
  LAG = .42         # steering delay used by the projection, seconds
  PREVIEW_SHARE = .65  # interpolate between near and forward road arc
  FRAME = .05       # camera frame period, seconds
  POSITION = .09    # share of a frame's position error applied to position
  DRIFT = .054      # the same error applied to drift, per second
  PUSH = .0108      # and to the steady sideways push, per second squared
  PUSH_LIMIT = .15  # learned push, m/s²
  REMEMBER = 10.    # how long the learned push outlasts an interruption, seconds
  # Rate at which measured lane direction corrects drift and the neutral
  # turn, rad/s. Slow while the two agree, so jitter stays out of the wheel.
  # Fast once their smoothed disagreement passes LEAN, as on a misread bend.
  SLOW, FAST = .4, 1.5
  LEAN = (.015, .04)  # smoothed lane-direction disagreement, m/s
  LEAN_SHARE = .1   # share of a frame's disagreement entering that average
  FOLLOW = .06      # share per frame by which the push follows neutral minus arc
  LIMIT = .27       # correction on top of the road arc, m/s²
  HOLD = .30        # longest gap the estimate runs through, seconds
  # Largest total lateral request, m/s². The road arc alone is accepted up to
  # 0.85, so a ceiling at that value left no room to correct in a firm bend.
  CEILING = 1.0

  observer = None

  def _start_motion(self):
    self.estimate = self.drift = self.push = self.wheel = self.neutral = self.lean = self.arc_seen = 0.
    self.near_arc = self.feedforward = 0.
    self.tick = self.seen = self.tick_now = None
    self.rate_error = self.projected_rate = self.applied_push = 0.

  def _read_wheel(self, measured, speed, now):
    self.wheel = measured * speed**2 if isfinite(measured) and isfinite(speed) else float('nan')
    self.tick_now = now

  def _tracking_rate(self, heading_speed, lateral):
    self.near_arc = median(g.lane_curvature for _, g, _ in list(self.frames)[-3:]) * self.speed**2
    self.feedforward = self.near_arc + self.PREVIEW_SHARE * (self.arc-self.near_arc)
    if self.observer is not None:
      return self._observe_road(heading_speed, lateral)
    return self._short_fit_rate(heading_speed, lateral)

  def _short_fit_rate(self, heading_speed, lateral):
    now, wheel = self.tick_now, self.wheel
    # On a shallow approach where the wheel is already turning toward the
    # midpoint, a late lane-heading measurement can hide closing motion.
    # Give the wheel prediction more weight until the offset has fallen.
    relative = wheel-self.near_arc
    support = 0.
    if self.offset*relative > 0. and self.offset*wheel > 0. and self.offset*lateral < 0. and self.offset*heading_speed < 0.:
      support = max(0., min(1., (abs(relative)-.08)/.055, (abs(self.offset)-.10)/.05,
                             (.04-max(abs(self.arc), abs(self.near_arc)))/.025,
                             (abs(wheel)-.08)/.055, (.035-abs(self.push))/.02))
    heading_share = 1.-support
    elapsed = now-self.tick if self.tick is not None else None
    state = self.estimate+self.drift+self.push+self.neutral+self.lean+self.rate_error
    if elapsed is None or self.seen is None or not (.005 <= elapsed <= self.HOLD and isfinite(wheel) and isfinite(state)):
      # Start from the observed medians. Road crown outlasts a short
      # interruption, so keep the learned push for a few seconds only.
      if elapsed is None or not (0. < elapsed <= self.REMEMBER and isfinite(self.push)):
        self.push = 0.
      self.estimate, self.drift, self.seen = self.offset, heading_speed, self.stamp
      self.rate_error = 0.
      self.neutral, self.lean = self.near_arc+self.push, 0.
    else:
      # The wheel follows the road under the car. An upcoming bend should
      # change the steering target before it changes the motion estimate.
      self.neutral = _bound(self.neutral+self.near_arc-self.arc_seen, 1.)
      # Positive lateral acceleration turns right and slows leftward drift.
      neutral = self.near_arc+self.push
      self.neutral = neutral+heading_share*(self.neutral-neutral)
      turn = _bound(wheel-self.neutral, .5)
      self.estimate += elapsed*self.drift - .5*turn*elapsed**2
      self.drift -= elapsed*turn
      if self.seen != self.stamp:
        # One correction per camera frame. Repeated ticks only predict.
        self.seen = self.stamp
        frame = self.frames[-1][1]
        error = _bound(frame.lane_offset-self.estimate, .10)
        turning = _bound(frame.lane_slope*self.speed-self.drift, .30)
        # A biased tangent can indicate a return even as both lines move
        # away. Compare the width-discounted lane motion with the wheel
        # prediction. The position update also measures the missing motion
        # in m/s. Average the two once per frame, never per steering tick.
        common = _bound(lateral-self.drift, .20)
        observed = .5*(common + self.POSITION*error/self.FRAME) if self.hysteresis is None else 0.
        self.rate_error += self.LEAN_SHARE*(observed-self.rate_error)
        self.lean += self.LEAN_SHARE*(turning-self.lean)
        # Lane direction is an angle, so its jitter in m/s grows with speed.
        scale = max(1., self.speed/20.)
        x = min(1., max(0., (abs(self.lean)/scale-self.LEAN[0])/(self.LEAN[1]-self.LEAN[0])))
        rate = self.SLOW/scale + (self.FAST-self.SLOW/scale)*x*x*(3.-2.*x)
        rate = .3 + heading_share*(rate-.3)
        self.estimate += self.POSITION*error
        self.drift += self.DRIFT*error + 2.*rate*self.FRAME*turning
        # Drifting left faster than the wheel explains means the turn that
        # holds this lane is further right than assumed.
        self.neutral = _bound(self.neutral + heading_share*rate**2*self.FRAME*turning, 1.)
        self.push = _bound(self.push + self.PUSH*error + heading_share*self.FOLLOW*(self.neutral-self.near_arc-self.push), self.PUSH_LIMIT)
    neutral = self.near_arc+self.push
    self.neutral = neutral+heading_share*(self.neutral-neutral)
    self.tick, self.arc_seen = now, self.near_arc
    self.rate_change = 0.
    return self.drift

  def _motion_correction(self, share):
    return share*self.rate_error, 0.

  def _response(self):
    return self.RESPONSE

  def _goal(self, wheel):
    lag = self.LAG
    relative = _bound(wheel-self.neutral, .20)
    # Apply the rate correction to the projection only. The observer
    # still follows the measured wheel and the current two-line fit.
    share = min(1., max(0., (abs(self.estimate)-.05)/.08))
    rate, arc_correction = self._motion_correction(share)
    self.projected_rate = self.drift + rate
    forward = self.estimate + lag*self.projected_rate - .5*relative*lag**2
    arriving = self.projected_rate - lag*relative
    self.projected = forward
    # The parent torque allowance reads this. Full by 20 cm of projected error.
    x = min(1., max(0., (abs(forward)-.05)/.15)) if self.offset*forward > 0. else 0.
    self.recovery_gain = x*x*(3.-2.*x)
    # A large push learned on the previous arc can reverse the correction
    # or hold the turn through an exit. Keep the estimate for the wheel
    # prediction, but attenuate its direct contribution away from center.
    self.applied_push = self.push / (1. + share*(self.push/.05)**2)
    # Increase position feedback only when the predicted recovery is too
    # optimistic. Full weight at 20 cm with a 5 cm/s outward error.
    outward = share*min(1., max(0., self.estimate*self.rate_error/.01)) if self.estimate*forward > 0. else 0.
    response = self._response()
    self.feedback = self.applied_push + (response**2 + .45*outward)*forward + 2.*response*arriving + arc_correction
    return _bound(self.feedforward+_bound(self.feedback, self.LIMIT), self.CEILING)

  def _hold_arc(self):
    # The wheel has to hold the road under the car. The preview falls away
    # before the exit of a bend and rises before its entry.
    return self.near_arc


class SteadyLaneReference(LaneMotion, DriftLaneReference):
  """Pulse. Steer from the smoothed estimate of position and drift across the lane.

  The previewed road arc is the feed-forward target. Eligibility, the
  torque allowance and the feedback checks keep the observed offset from
  the parent classes.
  """
  MAX_SPEED = 35.   # the gains work in lateral acceleration, so they hold at highway speed
  RESPONSE = .8     # closed-loop rate, rad/s, critically damped

  def __init__(self):
    super().__init__()
    self._start_motion()
    self.kept = None
    self.holding = False

  def choose(self, model, speed, stamp, now, recovery, **kwargs):
    measured, previous = kwargs.get('measured', 0.), kwargs.get('previous', 0.)
    self._read_wheel(measured, speed, now)
    choice = super().choose(model, speed, stamp, now, recovery, **kwargs)
    if self.active:
      self.kept = now
    # Only bridge a feedback mismatch on a fresh, coherent return. A missed
    # pending step can mask an invalid packet in blocked_by, so check the
    # packet itself and the existing observation limit on every held tick.
    f = recovery.feedback
    self.holding = bool(self.kept is not None and not self.active and self.ready and self.reason == (f.blocked_by or 'feedback')
                        and f.checked_at == now and f.fresh_return and f.can_keep_observation
                        and 0. < now-self.kept <= self.HOLD and isfinite(previous))
    recovery.status.update(lane_reference_holding=self.holding,
                           lane_reference_estimate_m=self.estimate if self.active else None,
                           lane_reference_drift_mps=self.drift if self.active else None,
                           lane_reference_projected_rate_mps=self.projected_rate if self.active else None,
                           lane_reference_applied_push_mps2=self.applied_push if self.active else None,
                           lane_reference_push_mps2=self.push if self.active else None,
                           lane_reference_neutral_mps2=self.neutral if self.active else None,
                           lane_reference_near_mps2=self.near_arc if self.active else None,
                           lane_reference_feedforward_mps2=self.feedforward if self.active else None)
    if self.holding:
      return previous
    if not self.active:
      self.kept = None
    return choice


class LaneMidpointController(LaneMotion, DriftLaneReference):
  """Apex. Track an absolute road arc with damped midpoint and heading feedback.

  Position, drift and the steady push come from the shared lane motion
  estimate. The learned push takes the place of a separate integral.

  The shared Camry reference checks both boundaries, camera continuity and
  the paired return before computing a goal. Only acquisition mixes in the
  model. Disagreement can veto tracking, even after full acquisition.
  """
  BALANCED_LINES = True
  MAX_SPEED = 35.
  RESPONSE = .70  # rad/s, critically damped
  MEMORY = True   # weigh both markings into one remembered lane
  CENTER = (.03, .12)  # gentle inside, full effort outside, meters off center
  CENTER_SHARE = .25   # share of the position effort kept at the center
  CENTER_GAIN = (1.45, 2.25)  # full position and drift effort, 1/s² and 1/s
  DIP_S = .80  # maximum time between matching groups around a width dip
  BREATH_M = .30  # largest width change that camera bounce explains
  BREATH_SHARE = .35  # midpoint shift per metre of width, one-sided is .5
  AWAY_YIELD = (.35, .15)  # model pull away from lone paint, no weight and full weight, m/s²
  COAST_FADE = .85  # authority given back per second in a paint gap
  RELEASE = .15   # maximum withdrawal on fresh but unmatched feedback
  FIRM_STEP = .025  # m/s² per tick, fastest change while following a firm bend
  OUTSIDE = .30    # m/s², extra room for the correction while both lines show the car outside a firm bend
  OUTWARD = .45    # m/s², most a firm bend may add past the ordinary correction
  EASE_RATE = 1.   # m/s³, how fast a finished track gives way to the model
  EASE_S = .50     # longest time for that, however far apart they are

  def __init__(self, *, observer=None):
    super().__init__()
    # Read the option at construction. Switching modes clears the history.
    self.road_fit = unified_apex_enabled() if observer is None else observer
    self.observer = ApexObserver() if self.road_fit else None
    self.lines = ApexLines() if self.road_fit else None
    self.clear_line = ClearanceLine() if self.road_fit else None
    self.memory = LaneMemory() if self.road_fit and self.MEMORY else None
    self.tracking = False
    self.clearing = False
    self.clear_pairs = deque(maxlen=8)
    self.observer_share = 0.
    self.bend_entry = False
    self.widths = deque()
    self.previews = deque(maxlen=41)
    self.travel_history = deque(maxlen=41)
    self.before_widths = deque(maxlen=5)
    self.earlier_widths = deque(maxlen=20)  # up to 0.8 s at 20 Hz plus a five-frame median
    self.last_opening = None
    self.width_clear = None
    self.was_opening = False
    self.opening_side = self.split_origin = None
    self.disagreement = self.lane_goal = None
    self.opening = False
    self.holding = False
    self.feedback = self.arc_trim = 0.
    self.easing = self.ease_step = 0.
    self.model_accel = self.outward = 0.
    self._start_motion()
    self._clear_tracking()

  def _response(self):
    # Track the measured half-width with a critically damped 1 rad/s
    # response on the short fit. Leave widening and paired fits unchanged.
    return 1. if self.lines is not None and self.lines.source == 'single' else self.RESPONSE

  def _reference_shift(self):
    """Translate between a stripe and a measured pair once, on a fresh image."""
    memory = self.memory
    if memory is None or self.stamp == self.observer.stamp:
      return 0.
    prior = self.single_reference
    self.single_reference = None
    g = self.frames[-1][1]
    if (self.hysteresis is not None or memory.position_support != 1. or self.observer_share != 1.
        or memory.ambiguous or not memory.width_known):
      return 0.
    if memory.left_out is not None:
      # The last paired midpoint moved with the departing line. On the
      # first through-stripe view remove its half of the measured growth
      # only when the new position corroborates that translation.
      if (len(self.frames) < 2 or g.condition != 'split' or g.max_line_std > .15 or g.confidence < .90
          or memory.side != 2-memory.left_out):
        return 0.
      t, pair, _ = self.frames[-2]
      half_growth = .5*(pair.lane_width-memory.width)
      if (t != memory.split_since or not .01 <= self.stamp-t <= .075 or pair.condition != 'consistent'
          or pair.confidence < .90 or pair.max_line_std > .15 or not .04 <= half_growth <= .12):
        return 0.
      delta = -half_growth if memory.left_out else half_growth
      if delta*g.lane_offset > 0. and abs(g.lane_offset-pair.lane_offset-delta) <= .04:
        return delta
      return 0.
    if memory.side:
      if g.condition == 'single' and g.max_line_std <= .20:
        self.single_reference = (self.stamp, memory.side, g.lane_width, g.lane_offset)
      return 0.
    if (prior is None or self.pair_offset == 0. or g.condition != 'consistent' or g.max_line_std > .16
        or g.confidence < .85 or g.max_width_m-g.min_width_m > .10):
      return 0.
    stamp, side, width, offset = prior
    recent = [row for row in self.frames if row[0] > stamp]
    if (not recent or any(not .01 <= b-a <= .075 for a, b in pairwise([stamp]+[t for t, _, _ in recent]))
        or any(f.condition != 'consistent' or f.max_line_std > .16 or f.confidence < .85 for _, f, _ in recent)):
      return 0.
    if len(recent) < 3:
      self.single_reference = prior
      return 0.
    widths = [frame.lane_width for _, frame, _ in recent]
    if len(widths) != 3 or max(widths)-min(widths) > .08 or max(widths) >= width:
      return 0.
    # Only the reduction in half-width can be explained by the new
    # reference. Leave all movement of the continuing stripe to the
    # motion estimator. Never advance beyond the common measured error.
    shift = (.5 if side == 2 else -.5)*(width-median(widths))
    if abs(shift) <= .10 or self.prior*shift >= 0.:
      return 0.
    positions = [frame.lane_offset for _, frame, _ in recent]
    if any(abs(y-offset-shift) > .15 or y*shift <= 0. or abs(y) < self.CENTER[1] for y in positions):
      return 0.
    return copysign(min(abs(shift), min(map(abs, positions))), shift)

  def _observe_road(self, heading_speed, lateral):
    # The 10 m near fit is already accurate at low speed. Start using
    # the longer fit at 15 m, with full weight at twice the near span.
    if self.memory is not None:
      # The short fit follows a biased heading and settles off center.
      # Use the full motion estimate from 10 m/s.
      fraction = min(1., max(0., (self.speed-6.)/4.))
    else:
      fraction = min(1., max(0., (.8*self.speed-15.)/5.))
    self.observer_share = fraction*fraction*(3.-2.*fraction)
    if self.observer_share == 0.:
      if self.observer.stamp is not None:
        self.observer.clear_history()
      return self._short_fit_rate(heading_speed, lateral)

    state = self.observer.update(
      self.tick_now, self.stamp, self.speed, self.wheel, self.offset, heading_speed, self.frames,
      trusted=self.hysteresis is None and (self.memory is None or self.memory.position_support == 1.),
      restart=self.seen is None, remember=self.REMEMBER, push_limit=self.PUSH_LIMIT,
      reference_shift=self._reference_shift())
    if self.observer_share < 1.:
      rate = self._short_fit_rate(heading_speed, lateral)
      return rate + self.observer_share*(state[1]-rate)
    self.estimate, self.drift, self.neutral, self.rate_error = state
    self.seen, self.tick, self.arc_seen = self.stamp, self.tick_now, self.near_arc
    self.push = self.applied_push = self.neutral-self.observer.under
    return self.drift

  def _goal(self, wheel):
    share = self.observer_share
    if share == 0.:
      return super()._goal(wheel)
    prior = super()._goal(wheel) if share < 1. else 0.
    centering = 0.
    if (self.active and share == 1. and self.weight == 1. and self.pair_offset*self.estimate > 0. and
        self.pair_offset*self.offset > 0.):
      # Leave the ordinary near-center damping alone. Phase in the wheel
      # response only beyond the full-effort band on both measurements.
      distance = min(abs(self.pair_offset), abs(self.estimate))
      centering = copysign(ramp(distance, self.CENTER[1], 2.*self.CENTER[1]), self.pair_offset)
    forward, arriving, arc = self.observer.predict(self.tick_now, self.speed, self.prior, wheel, centering)
    if self.memory is not None:
      # Lane measurements jitter by a centimetre or two. Answer that
      # gently and build to full effort as the car leaves the center.
      # Damping follows the square root so the response does not ring.
      error = max(abs(forward), abs(self.offset))
      x = min(1., max(0., (error-self.CENTER[0])/(self.CENTER[1]-self.CENTER[0])))
      effort = self.CENTER_SHARE + (1.-self.CENTER_SHARE)*x*x*(3.-2.*x)
      position, damping, limit = self.CENTER_GAIN[0]*effort, self.CENTER_GAIN[1]*sqrt(effort), .30
      # A confirmed widening can move the reference well beyond the
      # gentle center band. Require motion of the measured pair itself.
      if (self.speed >= 10. and self.hysteresis is None and self.memory.pair is not None and self.memory.left_out is None
          and self.memory.prior_lane is not None and len(self.widths) >= 10):
        moved, prior, _ = self.memory.prior_lane
        widths = [w for _, w, _ in self.widths]
        if moved is not None and max(widths)-min(widths) <= self.memory.OPEN_M:
          travel = self.offset - median(row[2] for row in list(self.widths)[:5])
          shift = (.5 if moved else -.5)*(self.memory.width-prior)
          if travel*self.drift > 0.:
            # While approaching, do not credit all the braking still in
            # flight as realized motion.
            if shift*self.drift < 0. and self.drift*arriving > 0. and abs(self.drift) > abs(arriving):
              motion = ramp(min(abs(shift), abs(travel)+abs(self.drift)*self.observer.DELAY), self.CENTER[1], 2.*self.CENTER[1])
              damping += motion*(self.CENTER_GAIN[1]-damping)
              arriving += motion*(self.drift-arriving)
            # If both the measured and projected positions are moving
            # away from center, restore the ordinary gains in proportion
            # to the departure corroborated by the two stripes.
            if self.offset*self.drift > 0. and forward*self.drift > 0.:
              departure = ramp(min(abs(travel), abs(self.offset)), 0., self.CENTER[0])
              departure *= ramp(abs(shift), self.CENTER[1], 2.*self.CENTER[1])
              damping += departure*(self.CENTER_GAIN[1]-damping)
              position += departure*(self.CENTER_GAIN[0]-position)
    else:
      # A biased heading can predict a return before the measured midpoint
      # moves. Retain the rate damping but give position more weight.
      position, damping, limit = 1.2, 2., self.LIMIT
    feedback = position*forward + damping*arriving
    self.outward = self._outward(arc, feedback, limit)
    held_out = self._held_outside(arc, forward, limit)
    if abs(held_out) > abs(self.outward):
      self.outward = held_out
    limit += abs(self.outward)
    goal = _bound(arc + _bound(feedback, limit), max(self._ceiling(arc), abs(arc)+limit if self.outward else 0.))
    self.projected += share*(forward-self.projected)
    self.projected_rate += share*(arriving-self.projected_rate)
    self.feedforward += share*(arc-self.feedforward)
    self.feedback += share*(feedback-self.feedback)
    self.arc_trim *= 1.-share
    x = min(1., max(0., (abs(self.projected)-.05)/.15)) if self.offset*self.projected > 0. else 0.
    self.recovery_gain = x*x*(3.-2.*x)
    return prior + share*(goal-prior)

  def _motion_correction(self, share):
    self.arc_trim = 0.
    # A biased tangent can keep the estimate near zero as the car crosses
    # the midpoint. Use the filtered, width-discounted rate error earlier
    # when the measured position also disagrees in the same direction.
    side = copysign(1., self.rate_error)
    gap = side*(self.offset-self.estimate)
    # A given angle error appears as a larger drift at higher speeds.
    mismatch = abs(self.rate_error)/max(1., self.speed/20.)
    # At a crossing the filtered position can still be near zero while
    # both boundaries and the drift estimate already show departure.
    # Restore part of the existing rate feedback without trimming the arc.
    if (self.active and self.weight == 1. and self.hysteresis is None and self.speed >= 10.
        and gap > .02 and side*self.offset > .03 and side*self.drift > .04
        and len(self.frames) == 8 and all(g.confidence >= .90 and g.max_line_std <= .12
                                         for _, g, _ in list(self.frames)[-3:])):
      support = min(1., (gap-.02)/.04, (side*self.offset-.03)/.05, (side*self.drift-.04)/.04)
      share = max(share, .65*support)
    if self.hysteresis is not None or gap <= .02 or mismatch <= .05 or self.weight < 1.:
      return super()._motion_correction(share)
    # Require the fitted bend to oppose the observed motion. Do not
    # countersteer a bend just because the position estimate lags.
    opposing = max(0., -side*self.feedforward)
    support = min(1., (gap-.02)/.03, (mismatch-.05)/.03, opposing/.05)
    rate = max(share, support)*self.rate_error

    # On the inside of a bend the fitted arc can overpower the return.
    # Withdraw only opposing feedforward, within the existing
    # feedback and acceleration limits.
    away = min(1., max(0., (side*self.offset-.05)/.08))
    trim = min(opposing, .12, 2.*self.RESPONSE*abs(self.rate_error))
    self.arc_trim = side*support*away*trim
    return rate, self.arc_trim

  def _clear_tracking(self):
    self.single_reference = None
    # Clearing seen restarts the estimate from the observed medians. The
    # learned push outlasts a short interruption.
    if self.observer is not None:
      self.observer.clear_history()
      self.lines.reset()
      self.observer_share = 0.
      self.clearing = False
      self.clear_pairs.clear()
    self.seen = self.ramped = self.last_direct = self.disputed_at = None
    self.weight = self.frame_weight = 0.
    self.pair_offset = 0.
    self.tracking = False

  def _reset(self):
    if self.memory is not None:
      self.memory.interrupt(self.widths)
    super()._reset()
    self.widths.clear()
    self.previews.clear()
    self.travel_history.clear()
    self.before_widths.clear()
    self.earlier_widths.clear()
    self.last_opening = self.width_clear = None
    self.was_opening = False
    self.opening_side = self.split_origin = None
    self.opening = False
    self._clear_tracking()

  def _width_unsettled(self, stamp, eligible):
    if self.opening:
      if self.last_opening is not None and not self.was_opening and 0. < stamp-self.last_opening <= 1.5:
        self.width_clear = 0
      self.last_opening = stamp
      self.was_opening = True
      if self.width_clear is not None:
        self.width_clear = 0
      return True
    self.was_opening = False
    if self.width_clear is None:
      return False
    if not eligible:
      self.width_clear = 0
      return False
    # Count consecutive camera frames, never repeated control ticks.
    if self.width_clear and self.clear_stamp == stamp:
      return True
    if self.width_clear and not 0. < stamp-self.clear_stamp <= .075:
      self.width_clear = 0
    self.clear_stamp = stamp
    self.width_clear += 1
    if self.width_clear < 8:
      return True
    self.width_clear = None
    return False

  @property
  def following_boundary(self):
    return self.lines is not None and bool(self.lines.side)

  def _boundary_target(self, model, speed, stamp, now, recovery, paired, blocked, measured):
    f = recovery.feedback
    current = (self.active and speed >= 10. and self.clearance_allowed and paired and not blocked and
               f.fresh_return and f.can_keep_observation and f.previous_exact and f.latest and
               f.returned_can is not None and f.checked_at == now and self.floor == recovery.recovery.confidence_floor
               and recovery.frame == model.frameId and recovery.previous_stamp == stamp
               and self.frame is not None and (model.frameId == self.frame and stamp == self.stamp or
                    model.frameId == self.frame+1 and .01 <= stamp-self.stamp <= .10))
    previous_side = self.lines.side
    fit = self.lines.update(self, model, speed, stamp, recovery.geometry, self.floor) if current else None
    if fit is None:
      if previous_side and (self.lines.side or not current or self.good != 7):
        self._reset()
        return 'line_lost'
      if not current:
        self.lines.reset()
      return None
    if self.frame != model.frameId:
      self.frames.append((stamp, *fit))
      self.frame, self.stamp = model.frameId, stamp
      # Inferred centers are motion measurements only. They never count
      # as a verified pair or update the lane width.
      self.good = 0
      self.widths.clear()
      self.previews.clear()
      self.before_widths.clear()
    return self._track_measurements(speed, measured, stamp, 0.)

  def _clearance_target(self, model, speed, stamp, now, recovery, paired, blocked, measured):
    """Steer from one reliable marking when no two-line lock is available."""
    line, f = self.clear_line, recovery.feedback
    if speed < 10. or not self.clearance_allowed:
      line.clear('excluded')
    else:
      # Observing needs only the camera, so evidence outlasts a missed
      # steering return. A request always needs the exact current return.
      line.observe(model, speed, stamp, recovery.recovery.confidence_floor, .5*recovery.lane_width.width)
    if self.clearing and self._pair_returned(model, speed, stamp, recovery.recovery.confidence_floor):
      return None
    frames = line.frames(self.clearing)
    if frames is None:
      if self.clearing:
        self._reset()
        return 'line_lost'
      return None
    if not (paired and not blocked and f.fresh_return and f.can_keep_observation and f.previous_exact and f.latest
            and f.returned_can is not None and f.checked_at == now and recovery.frame == model.frameId
            and recovery.previous_stamp == stamp):
      return (f.blocked_by or 'feedback') if self.clearing else None
    if not self.clearing:
      self._reset()
      self.clearing = True
      self.floor = recovery.recovery.confidence_floor
      self.lines.side, self.lines.source = line.rows[-1][4], 'single'
    self.lines.width = 2.*line.target
    self.frames.clear()
    self.frames.extend(frames)
    self.frame, self.stamp, self.good = model.frameId, stamp, 0
    return self._track_measurements(speed, measured, stamp, 0.)

  def _pair_returned(self, model, speed, stamp, floor):
    """Hand back to the midpoint after eight fresh, precise pairs."""
    pairs = self.clear_pairs
    if pairs and pairs[-1][0] == stamp:
      return False
    g = lane_geometry(model, speed, confidence_floor=floor, lane_only=True, road_fit=True)
    bend = _preview(model, speed, g) if g.valid else None
    if not (g.valid and g.clear_midpoint and g.confidence >= .85 and g.max_line_std <= .16 and 2.7 <= g.min_width_m <= g.max_width_m <= 3.85
            and g.max_width_m-g.min_width_m <= .08 and abs(g.lane_offset) < .50 and abs(g.lane_slope) <= .025
            and bend is not None and (not pairs or 0. < stamp-pairs[-1][0] <= .10)):
      pairs.clear()
      return False
    pairs.append((stamp, g, bend))
    if len(pairs) < pairs.maxlen:
      return False
    self.frames.clear()
    self.frames.extend(list(pairs)[:-1])
    self.good = len(self.frames)
    self.frame, self.stamp = model.frameId-1, pairs[-2][0]
    pairs.clear()
    self.clearing = False
    self.clear_line.clear('pair')
    self.lines.reset()
    return True

  @property
  def firm(self):
    return self.memory is not None and self.memory.firm

  def _in_firm_bend(self, speed):
    return self.firm and bool(self.frames) and max(abs(self.feedforward), abs(self.frames[-1][2])*speed**2) > .55

  def _step(self, prior, wheel):
    """Keep pace with a firm bend that builds or relaxes faster than the ordinary step."""
    step = super()._step(prior, wheel)
    if not self.firm or self.hysteresis is not None or self.weight < 1. or self.speed < 10.:
      return step
    # Only the part of the change that the road itself accounts for gets
    # the longer step. A position correction keeps its ordinary pace.
    road = self.feedforward+self.outward-prior
    if road*(self.goal-prior) <= 0.:
      return step
    share = ramp(max(abs(self.feedforward), abs(self.frames[-1][2])*self.speed**2), .55, .85)
    size = .008 + share*min(self.FIRM_STEP-.008, .12*max(0., abs(road)-.06))
    return prior + _bound(self.goal-prior, max(abs(step-prior), size))

  def _outward(self, arc, feedback, limit):
    """Extra turn while a firm bend is carrying the car to its outside.

    The bend fitted near the car reads low while the road is still
    tightening. The ordinary correction is then too small to stop the
    drift. The two lines must measure the drift and the model must ask for
    more turn than the ordinary correction gives. Never go past the model.
    """
    side = copysign(1., arc)
    missing = min(side*feedback, side*(self.model_accel-arc)) - limit
    if (not self.firm or self.hysteresis is not None or self.weight < 1. or self.speed < 10. or missing <= 0.
        or side*self.offset <= -.20):
      return 0.
    share = ramp(side*self.drift, .10, .25)*ramp(abs(arc), .35, .60)
    return side*share*min(self.OUTWARD, missing)

  def _held_outside(self, arc, forward, limit):
    """Room past the ordinary limit while a firm bend holds the car outside.

    A bend that fits low leaves the ordinary correction too small to bring
    the car back, even after the drift stops. Both lines and the motion
    estimate must place the car well outside, and the bend must continue
    ahead. This only raises the limit.
    The correction itself still comes from the measured position and drift.
    """
    m = self.memory
    side = copysign(1., arc)
    outside = min(side*self.offset, side*forward)
    if (not self.firm or m.pair is None or m.side or m.left_out is not None or self.hysteresis is not None
        or self.weight < 1. or self.speed < 10. or outside <= 0.):
      return 0.
    # Where the bend ends ahead, the car needs to unwind on time.
    bend = min(abs(arc), max(0., side*self.frames[-1][2]*self.speed**2))
    # While it still tightens or relaxes, the request is already moving.
    past = [k for t, k in self.observer.arcs if self.stamp-t <= .40]
    change = (max(past)-min(past))*self.speed**2 if past else 1.
    room = max(0., LaneMemory.FIRM_BEND-limit-abs(arc))
    return side*min(room, self.OUTSIDE*ramp(outside, self.CENTER[1], .25)*ramp(bend, .35, .60)*(1.-ramp(change, .15, .30)))

  def _ceiling(self, arc):
    # Keep room for the whole correction on either side of a firm bend.
    # Below .85 m/s² this is the ordinary ceiling.
    if not self.firm:
      return self.CEILING
    return max(self.CEILING, min(abs(arc), LaneMemory.FIRM_BEND+.15) + .15 + .15*ramp(abs(arc), .85, 1.10))

  def _ease_out(self, selected, previous, speed, tracked, f, now):
    """Close the distance to the model steadily when a track ends.

    The two targets can be half a m/s² apart at the end of a track, and the
    curvature limit alone closes that in a tenth of a second. The model
    steers throughout. Only the remaining difference fades, always toward
    the model's current request. Only a bend that outgrows the lane check
    starts this, since the lane itself was still measured well. A driver, a
    maneuver, lost lines or a planned path out of the lane get no delay.
    """
    if (self.active or self.holding or not self.ready or not f.fresh_return or f.checked_at != now
        or self.reason not in ('bend', 'turn', 'confirming', f.blocked_by or 'feedback')
        or not tracked and not self.easing):
      self.easing = 0.
      return selected
    if tracked:
      if self.reason not in ('bend', 'turn'):
        self.easing = 0.
        return selected
      self.easing = _bound((previous-selected)*speed**2, .60)
      self.ease_step = DT_CTRL*max(self.EASE_RATE, abs(self.easing)/self.EASE_S)
    self.easing -= _bound(self.easing, self.ease_step)
    return selected + self.easing/speed**2

  def measured_midpoint(self, model):
    """Signed offset from this frame's two reliable markings, or zero when unsupported."""
    m = self.memory
    if (m is not None and m.pair is not None and m.left_out is None and not self.lines.side and
        m.position_support == 1. and not self.hysteresis and model is not None and model.frameId == self.frame and
        all(model.laneLineProbs[i] >= m.confidence_floor and model.laneLineStds[i] <= .20 for i in (1, 2))):
      return m.pair[1]
    return 0.

  def _memory_target(self, model, speed, stamp, now, recovery, paired, blocked, measured):
    floor = recovery.recovery.confidence_floor
    if self.memory.confidence_floor != floor:
      # Reconfirm both the lane and its width under the new acceptance rule.
      self._reset()
      self.memory = LaneMemory(confidence_floor=floor)
    memory, f = self.memory, recovery.feedback
    fresh = stamp != memory.stamp
    # Published only while tracking. A release must not leave a side behind.
    self.lines.side, self.lines.source = 0, None
    memory.update(model, speed, stamp, (self.estimate, self.drift/speed) if self.tracking else None, recovery.lane_width.width)
    feedback_ok = (paired and not blocked and f.fresh_return and f.can_keep_observation and f.previous_exact
                   and f.latest and f.returned_can is not None and f.checked_at == now)
    if not memory.ready:
      if fresh and memory.rechecking:
        # Observe a renewed opening from fresh pairs only. The paused gap
        # is not a new width measurement, even when the stripe leaves again.
        g = recovery.geometry
        if self.widths and not .01 <= stamp-self.widths[-1][0] <= .10:
          self.widths.clear()
        if (feedback_ok and memory.reason == 'ambiguous_width' and g.valid and
            g.confidence >= floor and g.max_line_std <= .20 and g.lane_width > memory.width+memory.OPEN_M):
          if self._split(model, speed, stamp, g):
            self._follow_split(memory, model)
            self.opening = False
        else:
          self.widths.clear()
      return memory.reason or 'confirming'
    self.frames.clear()
    self.frames.extend(memory.recent)
    self.frame, self.stamp, self.good = model.frameId, stamp, len(self.frames)
    if not feedback_ok:
      self.paired_since = None
      return f.blocked_by or 'feedback'
    if self.paired_since is None:
      self.paired_since = now
    if (not self.active and self.last_direct is None and now-self.paired_since < .10-1e-6
        and (memory.side or recovery.geometry.confidence < .85)):
      # A new start on weaker paint needs the steering to answer first.
      # A brief unwind resumes where it was, as it does with two lines.
      return 'confirming'
    # The planned path leaves the lane for a turn or a chosen exit.
    try:
      # A slowing car has a short path. Compare as far as it reaches.
      far = min(30., max(12., .8*speed), float(model.position.x[-1]))
      path = samples(model.position, (far,))[0]+.04
    except (IndexError, TypeError, ValueError, AttributeError):
      return 'path_bias'
    g = self.frames[-1][1]
    lane = g.lane_offset + far*(g.lane_slope+.5*self.frames[-1][2]*far)
    if not (isfinite(model.action.desiredCurvature) and abs(path-lane) <= .60):
      return 'path_bias'
    coasting = g.condition == 'coast'
    if coasting:
      # A prediction can continue an active track. A previous steering
      # request cannot establish a new track without a measurement.
      if not self.active:
        return 'faint_lines'
      self.hysteresis = 'coast'
    self.lines.source, self.lines.side, self.lines.width = ('single' if memory.side else None), memory.side, g.lane_width
    if fresh:
      # The answer belongs to the camera frame, never to one control tick.
      self.opening = (memory.pair is not None and recovery.geometry.valid
                      and self._split(model, speed, stamp, recovery.geometry))
      if self.opening:
        self._follow_split(memory, model)
    if self.opening:
      return 'changing_width'
    self.pair_offset = self.measured_midpoint(model)
    reason = self._track_measurements(speed, measured, stamp, 0.)
    self.tracking = reason == 'lane'
    return reason

  def _follow_split(self, memory, model):
    moved = self.opening_side
    steady = 2-moved
    if model.laneLineProbs[steady] >= .60 and model.laneLineStds[steady] <= .20:
      if not memory.rechecking:
        memory.width_at, memory.width, _ = self.split_origin
      memory.follow_steady(moved, memory.width)
      self.widths.clear()
      self.opening = False

  def _split(self, model, speed, stamp, g):
    if not self.widths:
      self.travel_history.clear()
      self.before_widths.clear()
      self.earlier_widths.clear()
    # The drift estimate is from the previous tick, before this image
    # gets a vote. Integrate once per camera frame.
    distance = 0.
    rechecking = self.memory is not None and self.memory.rechecking
    if self.travel_history and not rechecking:
      t, previous = self.travel_history[-1]
      distance = previous + self.drift*(stamp-t)
    self.travel_history.append((stamp, distance))
    self.widths.append((stamp, g.lane_width, g.lane_offset))
    self.previews.append((stamp, preview_growth(model, speed)))
    while len(self.widths) > 41 or stamp-self.widths[0][0] > 2.:
      self.earlier_widths.append(self.widths.popleft())
      self.before_widths.append(self.earlier_widths[-1])
    history = list(self.widths)
    if len(history) < 10:
      return False
    old, new = history[:5], history[-5:]
    start = LaneMemory.original_pair(old)
    current = median(row[1] for row in new)
    growth = current-start[1]
    if growth > LaneMemory.OPEN_M and self.earlier_widths:
      recovered = self._around_dip(history, start[1])
      if not recovered and not rechecking and self.memory is not None and self.active and self.hysteresis is None:
        recovered = self._settled_return(history, start[1], g)
      if recovered:
        start = LaneMemory.original_pair(recovered)
        # A fork can already be opening as the dip leaves the window.
        # Preserve the original checks on a continuing departure, but
        # never store the dip as the width of the through lane.
        if not self._still_opening(history, recovered, current-start[1]):
          old, growth = recovered, current-start[1]
    window = history
    rapid = False
    if self.memory is not None and growth > LaneMemory.OPEN_M and len(history) > 10:
      # A rapid fork can start near the end of two seconds of lateral
      # travel. If the adjacent groups independently cross the same
      # threshold, measure both edges over that opening. Retain the
      # long history for the paint check and the original lane width.
      previous = history[-10:-5]
      recent = median(row[1] for row in new) - median(row[1] for row in previous)
      # Two different initial widths can describe different openings.
      # A weak pair cannot justify replacing the long comparison.
      same_lane = abs(recent-growth) <= LaneMemory.RETURN_M
      clear = same_lane and len(self.frames) == 8 and all(
        view.confidence >= self.memory.confidence_floor and view.max_line_std <= .20 for _, view, _ in self.frames)
      # A small paint error can put the previous five-frame baseline
      # just above the long one. Once the full comparison has crossed,
      # check whether the latest three views also clear that baseline.
      last = median(row[1] for row in new[-3:])-median(row[1] for row in previous)
      rapid = (recent > LaneMemory.OPEN_M or (recent > LaneMemory.RETURN_M and last > LaneMemory.OPEN_M))
      rapid = rapid and all(.01 <= b[0]-a[0] <= .10 for a, b in pairwise(history[-10:]))
      if rapid and (rechecking or clear):
        window, old = history[-10:], previous
        if recent > LaneMemory.OPEN_M:
          growth = recent
        # The car can change direction during the opening. Correct only
        # the common movement supported by the preceding pair and the
        # measured tangent. The observer also sees the moving midpoint.
        if clear and not rechecking and len(history) >= 15:
          earlier = history[-15:-10]
          dt = new[2][0]-previous[2][0]
          baseline = previous[2][0]-earlier[2][0]
          stable = abs(median(row[1] for row in earlier)-median(row[1] for row in previous)) <= LaneMemory.RETURN_M
          if stable and .05 <= baseline <= .50:
            trend = dt/baseline*(median(row[2] for row in previous)-median(row[2] for row in earlier))
            tangent = dt*speed*median(view.lane_slope for _, view, _ in self.frames)
            if trend*tangent > 0.:
              travel = min((trend, tangent), key=abs)
              old = [(t, w, y+travel) for t, w, y in previous]
      elif (rapid and not rechecking and growth > self.BREATH_M and len(history) >= 15
            and self._spreading_pair(previous, new, recent, model, speed, g)):
        self.opening = False
        return False
    shift = median(row[2] for row in new) - median(row[2] for row in old)
    side = None
    if (growth > LaneMemory.OPEN_M and self.memory is not None and window is history and old[0] == history[0]
        and not rapid):
      side = self._gradual_opening(model, speed, history, start, growth, shift, g)
    if side is None:
      self.opening = (growth > LaneMemory.OPEN_M and abs(abs(shift) - .5*growth) < .06 and not parallel_spread(self, old, new, model, speed, g)
                      and not parallel_jitter(self, history, model, speed, growth)
                      and not self._breathing(window, g.lane_width, growth))
      side = shift
    else:
      self.opening = side != 0
    if self.opening and self._leaning(history, growth, speed):
      self.opening = False
    if self.opening:
      self.opening_side = int(side > 0.)
      self.split_origin = start  # keep the measured width and its timestamp, even for a rapid opening
    return self.opening

  def _leaning(self, history, growth, speed):
    """Width that grows alike here and ahead in a firm bend is the camera leaning.

    Cornering tilts the camera and scales the whole lane at once. A lane
    that really widens does so ahead of the car first, in proportion to the
    distance driven. This applies only past the ordinary bend limit.
    """
    if not (self.firm and growth <= self.BREATH_M and len(self.frames) == 8
            and min(abs(self.frames[-1][1].road_curvature), abs(self.frames[-1][2]))*speed**2 > .85):
      return False
    seen = {stamp: view[0] for stamp, view in self.previews if view is not None}
    ahead = [seen.get(stamp) for stamp, _, _ in history]
    if any(value is None or not isfinite(value) for value in ahead):
      return False
    reach = min(32., max(15., 1.25*speed))
    expected = growth*min(1., reach/(speed*(history[-1][0]-history[0][0])))
    # Check the whole window and its latest views, so a fork that only
    # now comes into sight is not averaged away.
    return (max(sum(ahead)/len(ahead), median(ahead[-10:])) <= max(.03, .5*expected)
            and median(ahead[-5:]) <= max(.05, .7*expected))

  def _gradual_opening(self, model, speed, history, start, growth, shift, g):
    """Resolve a slow opening in road coordinates. Return -1/1 for the leaving line, 0 for both."""
    if (not self.active or self.hysteresis is not None or self.memory.rechecking or speed < 10.
        or len(history) < 15 or not self.memory.width_known or self.memory.width_frames < self.memory.START
        or g.max_line_std > .20 or g.confidence < self.memory.confidence_floor
        or any(not .01 <= b[0]-a[0] <= .10 for a, b in pairwise(history[-10:]))):
      return None
    # Over a gradual split both the heading fit and integrated motion can follow
    # the moving midpoint. Compare each marking with the same path at two
    # distances, cancelling the car's lateral travel and the road's bend.
    preview = list(self.previews)[-5:]
    if len(preview) != 5 or any(p is None or t != row[0] for (t, p), row in zip(preview, history[-5:])):
      return None
    motion = list(self.travel_history)[-len(history):]
    if len(motion) != len(history) or any(t != row[0] for (t, _), row in zip(motion, history)):
      return None
    corrected = shift - (median(d for _, d in motion[-5:])-median(d for _, d in motion[:5]))
    if min(p[0] for _, p in preview) < LaneMemory.RETURN_M:
      # Parallel paint and opposite, one-sided displacements with and
      # without travel compensation do not identify a departing stripe.
      if (max(p[1] for _, p in preview) <= .05 and shift*corrected < 0. and
          abs(corrected) >= self.BREATH_SHARE*growth and abs(shift) < self.BREATH_SHARE*growth):
        return 0
      return None
    far = min(32., 1.5*speed)
    try:
      left, right, path = (samples(line, (.8*far, far)) for line in (model.laneLines[1], model.laneLines[2], model.position))
    except (AttributeError, IndexError, TypeError, ValueError):
      return None
    half = .5*start[1]
    answers = []
    for l, r, p in zip(left, right, path):
      dl, dr = p-l-half, r-p-half
      if dl+dr < growth+LaneMemory.RETURN_M:
        return None
      if abs(dl) <= LaneMemory.RETURN_M and dr-abs(dl) > LaneMemory.OPEN_M:
        answers.append(1)
      elif abs(dr) <= LaneMemory.RETURN_M and dl-abs(dr) > LaneMemory.OPEN_M:
        answers.append(-1)
      elif min(dl, dr) > LaneMemory.RETURN_M and abs(dl-dr) < LaneMemory.OPEN_M and abs(corrected) < .2*growth:
        answers.append(0)
      else:
        return None
    return answers[0] if answers[0] == answers[1] else None

  def _settled_return(self, history, narrow, g):
    """A settled return to the original pair can outlast the short dip comparison."""
    count = self.memory.settled.maxlen
    if (len(history) < count+5 or not g.valid or g.confidence < .90 or g.max_line_std > .10
        or self.memory.left_out is not None or len(self.previews) < count):
      return None
    recent = history[-count:]
    widths = [row[1] for row in recent]
    # No opening along the road or over the latest views. A new
    # departure from the recovered lane still needs its first decision.
    # The most recent five-view median can still be rising after
    # the last measurement has turned back inside the previous range.
    rising = median(widths[-5:])-median(widths[-10:-5]) > .02
    receding = widths[-1] < widths[-2] and widths[-1] <= max(widths[:-5])
    if (max(widths)-min(widths) > .08 or widths[-1] > max(widths[:-1]) or (rising and not receding)
        or any(p is None or abs(p[0]) > .02 or p[1] > .05 for _, p in list(self.previews)[-count:])):
      return None
    rows = list(self.earlier_widths) + history
    center = len(self.earlier_widths)+2
    # Only restore a width established before the low median. A new
    # narrow corridor with its own full set of views is independent.
    settled = median(widths)
    for i in range(center-5, -1, -1):
      group = rows[i:i+5]
      old = median(row[1] for row in group)
      if old-narrow <= LaneMemory.OPEN_M or abs(settled-old) > LaneMemory.RETURN_M:
        continue
      # Following one stripe skips pairs for a moment. The lane memory
      # survives that, so older views may have the same short gap. Only
      # the latest views must be consecutive.
      if (any(not .01 <= b[0]-a[0] <= LaneMemory.SPLIT_COAST_S for a, b in pairwise(rows[i:-count]))
          or any(not .01 <= b[0]-a[0] <= .10 for a, b in pairwise(rows[-count-1:]))):
        return None
      # A longer change is a new corridor if the narrow width itself
      # settled. A series of inconsistent dips cannot establish it.
      for j in range(max(i, center-count+1), center+1):
        section = [row[1] for row in rows[j:j+count]]
        if max(section)-min(section) <= .08 and old-median(section) > LaneMemory.OPEN_M:
          return None
      return group
    return None

  @staticmethod
  def _still_opening(history, recovered, growth):
    # The pair must have left the recovered width, with the same marking
    # still moving away over four independent groups of camera frames.
    if growth <= LaneMemory.RETURN_M or len(history) < 20:
      return False
    recent = history[-20:]
    if any(not .01 <= b[0]-a[0] <= .10 for a, b in pairwise(recent)):
      return False
    groups = [recent[i:i+5] for i in range(0, 20, 5)]
    widths = [median(row[1] for row in group) for group in groups]
    shift = median(row[2] for row in groups[-1])-median(row[2] for row in recovered)
    travel = median(row[2] for row in groups[-1])-median(row[2] for row in groups[0])
    change = widths[-1]-widths[0]
    return (change > LaneMemory.RETURN_M and all(a < b for a, b in pairwise(widths)) and shift*travel > 0.
            and abs(abs(travel)-.5*change) < .15*change)

  def _around_dip(self, history, width):
    """Find the lane on either side of a brief narrowing at the start of the window.

    The dip must be large enough to look like an opening all by itself.
    Require independent five-view medians around it. Use the narrower of
    the matching groups so a fork beginning during recovery still counts.
    """
    rows = list(self.earlier_widths) + history
    center = len(self.earlier_widths) + 2
    before, after = [], []
    for i in range(len(rows)-4):
      if rows[i][0]-rows[center][0] > self.DIP_S:
        break
      if i <= center <= i+4 or rows[i+4][0]-rows[i][0] > .50:
        continue
      w = median(row[1] for row in rows[i:i+5])
      if w-width > LaneMemory.OPEN_M:
        (before if i < center else after).append((w, i))
    # Bound elapsed time, including views skipped for weak paint.
    pairs = (min(a, b) for a in before for b in after
             if rows[b[1]][0]-rows[a[1]+4][0] <= self.DIP_S and abs(a[0]-b[0]) <= LaneMemory.RETURN_M)
    match = max(pairs, default=None)
    if match is not None:
      return rows[match[1]:match[1]+5]
    return None

  def _spreading_pair(self, old, new, growth, model, speed, g):
    # Once total growth exceeds the bounce range, a car crossing a
    # symmetric widening can still make one edge appear stationary.
    # Require both comparisons to show nearly equal shares
    # in the recent opening, plus precise paint and a parallel preview.
    motion = self.travel_history
    if (len(self.frames) != 8 or len(motion) < 10 or motion[-3][0] != new[2][0] or motion[-8][0] != old[2][0]):
      return False
    shift = median(row[2] for row in new)-median(row[2] for row in old)
    tangent = speed*(new[2][0]-old[2][0])*median(view.lane_slope for _, view, _ in self.frames)
    travel = motion[-3][1]-motion[-8][1]
    if max(abs(shift-tangent), abs(shift-travel)) > .10*growth:
      return False
    aligned = [(t, w, y+tangent) for t, w, y in old]
    return parallel_spread(self, aligned, new, model, speed, g)

  def _breathing(self, history, width, growth):
    """Both markings moved apart. Camera bounce does that, a split moves one."""
    # Compare the ends of the window and a small change passes the test
    # above even when it is symmetric. Fit how far the midpoint moved per
    # metre of width over every frame, less the car's own motion. One
    # departing marking gives a half. A larger opening is always a split.
    motion = list(self.travel_history)[-len(history):]
    if growth > self.BREATH_M or width > 3.75 or len(motion) != len(history) or motion[0][0] != history[0][0]:
      return False
    # A real opening is wider ahead before the car reaches it.
    ahead = [view[0] for _, view in list(self.previews)[-5:] if view is not None]
    if not ahead or median(ahead) > .5*growth:
      return False
    centers = [y-travel for (_, _, y), (_, travel) in zip(history, motion)]
    middle, mean = sum(centers)/len(centers), sum(w for _, w, _ in history)/len(history)
    variance = sum((w-mean)**2 for _, w, _ in history)
    return abs(sum((w-mean)*(y-middle) for (_, w, _), y in zip(history, centers))) < self.BREATH_SHARE*variance

  def _target(self, model, speed, stamp, now, recovery, paired, blocked, measured):
    reason = None
    if self.memory is not None:
      reason = self._memory_target(model, speed, stamp, now, recovery, paired, blocked, measured)
      return self._acquire(model, speed, stamp) if reason == 'lane' else reason
    if self.lines is not None:
      if not self.clearing:
        reason = self._boundary_target(model, speed, stamp, now, recovery, paired, blocked, measured)
      if reason != 'lane' and (self.clearing or not recovery.geometry.valid):
        reason = self._clearance_target(model, speed, stamp, now, recovery, paired, blocked, measured) or reason
    if reason is None:
      reason = self._pair_target(model, speed, stamp, now, recovery, paired, blocked, measured)
    if reason != 'lane':
      return reason
    return self._acquire(model, speed, stamp)

  def _pair_target(self, model, speed, stamp, now, recovery, paired, blocked, measured):
    reason = super()._target(model, speed, stamp, now, recovery, paired, blocked, measured)
    if reason not in ('lane', recovery.feedback.blocked_by or 'feedback'):
      return reason
    g = recovery.geometry
    if not (g.valid and recovery.frame == model.frameId and recovery.previous_stamp == stamp
            and isfinite(model.action.desiredCurvature) and abs(g.path_bias) <= .50):
      return 'path_bias'

    # A single marking can move slowly enough to pass the short width
    # window at a fork. Compare the observed span over two seconds too.
    if not self.widths or self.widths[-1][0] != stamp:
      self.widths.append((stamp, g.lane_width, g.lane_offset))
      if self.road_fit:
        self.previews.append((stamp, preview_growth(model, speed)))
      while len(self.widths) > 41 or stamp-self.widths[0][0] > 2.:
        self.before_widths.append(self.widths.popleft())
      if len(self.widths) >= 10:
        # Only veto a sustained widening with one nearly stationary edge.
        # Narrowing and common motion of both lines are not a split.
        history = list(self.widths)
        old, new = history[:5], history[-5:]
        growth = median(row[1] for row in new) - median(row[1] for row in old)
        shift = median(row[2] for row in new) - median(row[2] for row in old)
        self.opening = growth > .12 and abs(abs(shift) - .5*growth) < .06
        if self.opening and (parallel_spread(self, old, new, model, speed, g) or
                             (reason == 'lane' and parallel_jitter(self, history, model, speed, growth))):
          self.opening = False
        if self.opening:
          # The five-frame median can still describe a split after both
          # boundaries have returned. Require two fresh matching pairs.
          width = median(row[1] for row in old)
          center = median(row[2] for row in old)
          returned = all(abs(y-center) + .5*abs(w-width) <= .04 for _, w, y in new[-2:])
          # A short dip two seconds ago can look like a fork as it
          # leaves the window. Only discount a dip bracketed by matching
          # widths during continuous, precise, full-weight tracking.
          dip = False
          if (self.active and self.weight == 1. and len(self.before_widths) == 5
              and len(history) >= 15 and stamp-self.before_widths[0][0] <= 2.30
              and growth <= .16 and g.confidence >= .95 and g.max_line_std <= .12
              and g.max_width_m-g.min_width_m <= .03):
            before = median(row[1] for row in self.before_widths)
            after = median(row[1] for row in history[5:10])
            dip = (abs(before-after) <= .03 and min(before, after)-width >= .035
                   and max(row[1] for row in new)-min(before, after) <= .10)
          if dip:
            self.opening = False
          if returned and g.confidence >= .90 and g.max_line_std <= .12 and g.max_width_m-g.min_width_m <= .05:
            self.opening = False
      else:
        self.opening = False
    # A moving fork boundary can clear the two-second check for just
    # one camera frame. After a second opening, require a complete clean
    # observation window before starting another acquisition ramp.
    if self._width_unsettled(stamp, reason == 'lane'):
      return 'changing_width' if self.opening else 'width_confirming'
    return reason

  def _unexplained(self, request, model_accel, speed):
    """Distance from the model to what both lane lines support, now or ahead.

    Entering or leaving a bend, the model already steers for the road ahead
    while the lane target follows the road under the car. That lead is not a
    disagreement when a precise pair measures the same bend ahead. A turn
    that reverses is different. A request still on the old side trails it.
    """
    ahead = self.frames[-1][2]*speed**2 if self.firm and self.frames and request*model_accel > 0. else request
    low, high = min(request, ahead), max(request, ahead)
    return max(0., model_accel-high, low-model_accel)

  def _acquire(self, model, speed, stamp):
    model_accel = model.action.desiredCurvature * speed**2
    self.lane_goal = self.goal
    self.disagreement = self._unexplained(self.lane_goal, model_accel, speed)
    prior_disagreement = self._unexplained(self.prior*speed**2, model_accel, speed)
    if prior_disagreement > .60 or self.disagreement > .50:
      if self.disputed_at is None:
        self.disputed_at = stamp
      if (prior_disagreement > .60 or self.disagreement > .60
          or stamp-self.disputed_at >= .30-1e-6):
        return 'disagreement'
    else:
      self.disputed_at = None

    # The existing eight-frame width check already qualified this window.
    # Resume the normal blend as soon as steering feedback also qualifies.
    if self.ramped != stamp:
      if self.ramped is None and abs(self.lane_goal-model_accel) > 1e-6:
        # If a brief feedback interruption left a reachable lane request,
        # resume the ramp from that request rather than steering back toward
        # the model first. The exact return and lane vetoes are checked above.
        self.weight = min(1., max(0., (self.prior*speed**2-model_accel)/(self.lane_goal-model_accel)))
      dt = min(.10, stamp-self.ramped) if self.ramped is not None else .05
      self.ramped = stamp
      # Use the remaining reachable step for a verified two-line
      # correction before an outward drift grows. Keep the original blend
      # for returning motion, disagreement, turns and uncertain paint.
      if (self.road_fit and speed >= 10. and self.weight < 1. and self.good >= 8
          and self.paired_since is not None and stamp-self.paired_since >= .10
          and self.hysteresis is None and abs(self.offset) >= .10 and self.offset*self.rate > 0.
          and self.offset*(self.lane_goal-model_accel) > 0. and self.disagreement <= .25
          and abs(self.arc) <= .25 and all(g.confidence >= .85 and g.max_line_std <= .15 for _, g, _ in self.frames)):
        dt += min(dt, .008 / max(self.disagreement, .008))
      if self.memory is None:
        self.weight = min(1., self.weight + dt)
      else:
        # Authority follows the evidence in both directions.
        position = self.memory.position_support
        if position < 1. and self.memory.left_out is not None:
          # A fade toward a larger correction in the disputed direction
          # would make the old half-width error worse on a bend.
          direction = 1. if self.memory.left_out else -1.
          if self.offset*direction < 0. and (model_accel-self.lane_goal)*direction < 0.:
            position = 1.
        if self.memory.side and not self.memory.width_known:
          # One marking and no measured width cannot tell a leaving stripe
          # from the lane. Yield when the model steers away from the paint.
          # A pull back toward the paint agrees with holding the distance.
          away = 1. if self.memory.side == 1 else -1.
          position = min(position, ramp(away*(model_accel-self.lane_goal), *self.AWAY_YIELD))
        level = min(ramp(self.memory.trust, .10, .55), position)
        # Through a gap in the paint, hand over gradually. The estimate
        # still follows the wheel, so a returning marking simply resumes.
        # A split has no settled lane to resume, so it keeps the fast release.
        fall = self.COAST_FADE if self.hysteresis == 'coast' and self.memory.left_out is None else 2.
        self.frame_weight = min(level, self.weight + 2.*dt) if level >= self.weight else max(level, self.weight - fall*dt)
    if self.memory is not None:
      # At low speed the same acceleration step asks for much more
      # curvature. Spread the approved increase over the control ticks.
      # Repeated ticks cannot grant more weight or slow withdrawal.
      self.weight = min(self.frame_weight, self.weight + 2.*DT_CTRL) if speed < 10. else self.frame_weight
      if self.weight <= 0.:
        return 'faint_lines'
    if self.weight < 1.:
      self.goal = _bound(model_accel + self.weight * (self.lane_goal-model_accel), max(self.CEILING, abs(self.lane_goal)))
    return 'lane'

  def _lane_weight(self, speed):
    return self.weight

  def choose(self, model, speed, stamp, now, recovery, **kwargs):
    self.disagreement = self.lane_goal = None
    self.clearance_allowed = kwargs.get('clearance', False)
    self.prior = kwargs['previous']
    # The signal alone enters preLaneChange. Only a fresh maneuver can
    # retire the previous lane's width, even if the driver later cancels.
    if (self.memory is not None and self.memory.width_at is not None and not kwargs['ready']
        and 0. <= now-stamp <= .10 and recovery.previous_stamp == stamp and recovery.frame == model.frameId
        and str(getattr(getattr(model, 'meta', None), 'laneChangeState', None)) in ('laneChangeStarting', 'laneChangeFinishing')):
      self.memory = LaneMemory(confidence_floor=self.memory.confidence_floor)
    self._read_wheel(kwargs.get('measured', 0.), speed, now)
    tracked = self.active or self.holding
    self.model_accel, self.outward = model.action.desiredCurvature*speed**2, 0.
    selected = super().choose(model, speed, stamp, now, recovery, **kwargs)
    f = recovery.feedback
    previous = kwargs['previous']
    # A fresh but unequal return cannot build any more lane authority.
    # Unwind toward the current model for a short, bounded interval. A
    # missing publication, stale packet or lane veto ends it immediately.
    self.holding = bool(self.last_direct is not None and not self.active and self.ready
                        and self.reason == (f.blocked_by or 'feedback') and self.disputed_at is None
                        and f.checked_at == now and f.fresh_return and f.can_keep_observation
                        and f.latest and f.older and .005 <= f.latest[0]-f.older[0] <= .015
                        and f.REQUEST_AGE_S[0] <= now-f.older[0] <= f.REQUEST_AGE_S[1] and 0. < now-self.last_direct <= self.RELEASE
                        and abs(previous-model.action.desiredCurvature)*speed**2 <= .50)
    if self.active:
      self.last_direct = now
    elif self.holding:
      selected = previous + _bound(selected-previous, .002/speed**2)
      recovery.status.update(path_recovery_curvature_delta=selected-model.action.desiredCurvature,
                             path_recovery_state='paused', centering_reference='midpoint')
    else:
      # A disagreement must clear before a new acquisition can begin.
      disputed_at = self.disputed_at if self.reason == 'disagreement' else None
      self._clear_tracking()
      self.disputed_at = disputed_at
    selected = self._ease_out(selected, previous, speed, tracked, f, now)
    f.max_steer = f.FIRM_STEER if (self.active or self.holding) and self._in_firm_bend(speed) else f.MAX_STEER
    recovery.status['lane_reference_easing_mps2'] = self.easing
    if self.observer is not None:
      source = self.lines.source or 'midpoint'
      if self.active:
        self.lines.counts[source] += 1
        if self.lines.side:
          recovery.status.update(centering_reference=source, lane_reference_side='left' if self.lines.side == 1 else 'right',
                                 lane_reference_width_m=self.lines.width)
      recovery.status.update(lane_reference_source=source if self.active else 'model',
                             lane_reference_source_ticks=self.lines.counts.copy())
      recovery.status.update(lane_reference_observer='uni', lane_reference_observer_share=self.observer_share if self.active else 0.)
    recovery.status.update(
      lane_reference_weight=self._lane_weight(speed) if self.active else 0., lane_reference_holding=self.holding,
      lane_reference_position_support=self.memory.position_support if self.memory is not None and self.active else None,
      lane_reference_disagreement_mps2=self.disagreement,
      lane_reference_rate_error_mps=self.rate_error if self.active else None,
      lane_reference_arc_trim_mps2=self.arc_trim if self.active else None,
      lane_reference_target_mps2=self.lane_goal, lane_reference_estimate_m=self.estimate if self.active else None,
      lane_reference_drift_mps=self.drift if self.active else None,
      lane_reference_projected_rate_mps=self.projected_rate if self.active else None,
      lane_reference_applied_push_mps2=self.applied_push if self.active else None,
      lane_reference_push_mps2=self.push if self.active else None,
      lane_reference_neutral_mps2=self.neutral if self.active else None,
      lane_reference_near_mps2=self.near_arc if self.active else None,
      lane_reference_feedforward_mps2=self.feedforward if self.active else None)
    return selected


class LowSpeedApex(LaneMidpointController):
  """Apex with low-speed qualification and full lane weighting at 12 mph."""
  MIN_SPEED = 5.
  FULL_SPEED = 12. * .44704
  MAX_BOUNDARY_CURVATURE = .004

  def _observe(self, model, speed, stamp, floor):
    issue = super()._observe(model, speed, stamp, floor)
    if issue:
      return issue
    _, g, preview = self.frames[-1]
    left, right = g.boundary_curvatures
    if max(abs(left), abs(right)) <= CamryLaneReference.MAX_BOUNDARY_CURVATURE:
      return None
    # A moderate bend can exceed the near-field threshold well below
    # the lateral acceleration cap. Require the preview, both lines,
    # the current wheel response and the model to corroborate the bend.
    k = g.lane_curvature
    wheel = self.wheel/speed**2
    # Once tracking, a correction toward the midpoint can move the
    # wheel off the road arc. Require it to follow the previous request.
    correcting = (self.active and (wheel-k)*g.lane_offset > 0. and (self.prior-k)*g.lane_offset > 0.
                  and abs(wheel-self.prior) <= .00045 and abs(wheel-k) <= .0009)
    if (speed >= 10. and g.confidence >= .90 and g.max_line_std <= .15
        and g.max_width_m-g.min_width_m <= .10 and abs(left-right) <= .0004
        and abs(preview-k) <= .00025 and abs(model.action.desiredCurvature-k) <= .00045
        and (abs(wheel-k) <= .00045 or correcting)):
      return None
    # One noisy near boundary can exceed the bend limit even when the
    # midpoint and the longer preview still agree. Keep the current fit
    # only across a short interruption of an established gentle arc.
    if self._brief_boundary_noise(g, preview, speed, wheel, model.action.desiredCurvature):
      self.hysteresis = 'curvature'
      return None
    self._reset()
    return 'geometry'

  def _brief_boundary_noise(self, g, preview, speed, wheel, path):
    limit = CamryLaneReference.MAX_BOUNDARY_CURVATURE
    k = g.lane_curvature
    left, right = g.boundary_curvatures
    if not (speed >= 10. and self.good >= 4 and g.confidence >= .85 and g.max_line_std <= .15
            and g.max_width_m-g.min_width_m <= .08 and left*right > 0.
            and abs(k) <= limit and abs(preview) <= limit and abs(preview-k) <= .00025
            and wheel*k > 0. and path*k > 0. and abs(path-preview) <= .001
            and abs(wheel-preview) <= min(.0015, .25/speed**2) and abs(wheel-path) <= .001):
      return False
    # Compare the current arc with three recent camera observations.
    # A run of marginal frames cannot supply its own trusted baseline.
    recent = list(self.frames)[-4:-1]
    return (any(0. < self.stamp-t <= .20 and max(map(abs, prior.boundary_curvatures)) <= limit for t, prior, _ in recent)
            and abs(median(arc for _, _, arc in recent)-preview) <= .0006
            and all(abs(prior.lane_width-g.lane_width) <= .10 for _, prior, _ in recent))

  def __init__(self, *, observer=None):
    super().__init__(observer=observer)
    self._clear_low_speed()

  def _reset(self):
    super()._reset()
    self._clear_low_speed()

  def _clear_low_speed(self):
    self.qualified = 0
    self.last_qualified = None
    self.settled = False
    self.softness = 0.
    self.soft_frame = None
    self.persistent = 0.

  def _position_gain(self, forward, arriving):
    # Count each camera observation once. Enter near 3 cm, leave at 5.5 cm
    # or sooner if heading and wheel motion predict an outward crossing.
    if self.soft_frame != self.frame:
      self.soft_frame = self.frame
      # A sustained offset on the same side regains full feedback, even
      # inside the quiet region. Do not count repeated control ticks.
      if forward*self.persistent > 0.:
        self.persistent = max(-12, min(12, self.persistent + (1 if forward > 0. else -1)))
      else:
        self.persistent = 1 if forward > 0. else -1 if forward < 0. else 0
      reach = max(abs(self.offset), abs(forward), abs(forward + .5*arriving))
      self.settled = reach < (.055 if self.settled else .03)
      self.softness = min(1., self.softness + .2) if self.settled else 0.
    # Retain signed position feedback even at 1 mm. Do not soften the
    # heading, wheel damping, road curvature or the response to departure.
    quiet = min(1., max(0., (.055-abs(forward))/.025), max(0., (.06-abs(arriving))/.04))
    transient = min(1., (12-abs(self.persistent))/8.)
    return 1. - .70*self.softness*quiet*transient

  def _target(self, model, speed, stamp, now, recovery, paired, blocked, measured):
    reason = super()._target(model, speed, stamp, now, recovery, paired, blocked, measured)
    if reason != 'lane' or speed >= 10.:
      self._clear_low_speed()
      return reason

    if speed <= self.MIN_SPEED:
      reason = 'low_speed_floor'
    elif max(abs(measured), abs(model.action.desiredCurvature)) > self.MAX_BOUNDARY_CURVATURE:
      reason = 'low_speed_turn'
    elif self.memory is None and (self.good < 8 or self.hysteresis or any(
        g.confidence < .80 or g.max_line_std > .20 for _, g, _ in self.frames)):
      reason = 'low_speed_confidence'
    if reason != 'lane':
      self._clear_low_speed()
      return reason
    if self.memory is None:
      # The original confidence check can alternate. Require three
      # sequential accepted frames when using that check.
      if self.last_qualified != model.frameId:
        self.qualified = self.qualified + 1 if self.last_qualified == model.frameId - 1 else 1
        self.last_qualified = model.frameId
      if self.qualified < 3 and not self.active:
        return 'low_speed_confirming'

    # Only taper at the speed boundary. At the floor Apex is inactive.
    if speed < self.FULL_SPEED:
      path = model.action.desiredCurvature * speed**2
      self.goal = path + self._speed_share(speed)*(self.goal-path)
    return reason

  def _speed_share(self, speed):
    # Zero slope at 12 mph keeps small speed fluctuations from bringing
    # the model target back abruptly. Keep the acquisition ramp independent.
    u = min(1., max(0., (speed-self.MIN_SPEED)/(self.FULL_SPEED-self.MIN_SPEED)))
    return u*(2.-u)

  def _lane_weight(self, speed):
    return self.weight*self._speed_share(speed)

  def _low_speed_offset(self):
    # A small lateral measurement error produces more curvature at low
    # speed. Align the eight confirmed offsets to the time of the usual
    # three-frame median so averaging does not delay a moving midpoint.
    if self.speed >= 7. or len(self.frames) != 8:
      return self.offset
    at = self.frames[-2][0]
    aligned = sum(g.lane_offset + self.heading_speed*(at-t) for t, g, _ in self.frames)/len(self.frames)
    # Preserve the measured offset for all safety and confidence checks.
    return self.offset + min(1., 7.-self.speed)*(aligned-self.offset)

  def _goal(self, wheel):
    regular = super()._goal(wheel)
    if self.speed >= 10.:
      return regular
    # Ease position feedback at slow speeds while retaining damping.
    # Preserve the lane's curved reference and use the measured tangent
    # to anticipate crossing the midpoint during the steering delay.
    ratio = self.speed/10.
    relative = _bound(wheel-self.near_arc, .20)
    arriving = self.heading_speed - self.LAG*relative
    forward = self._low_speed_offset() + self.LAG*self.heading_speed - .5*self.LAG**2*relative
    rate = self.RESPONSE*sqrt(ratio)
    gain = self._position_gain(forward, arriving)
    feedback = _bound(gain*rate**2*forward + 2.*rate*arriving, self.LIMIT*ratio**2)
    low = _bound(self.feedforward + feedback, self.CEILING)
    return regular + min(1., (10.-self.speed)/2.)*(low-regular)


class RagePilotController(FrogPilotCamryTorque):
  """Run the same torque loop and feedback check for every centering step."""

  def __init__(self, CP, CI, *, mode='apex'):
    if CP.carFingerprint != RAGEPILOT_FINGERPRINT or CP.carName != 'toyota' or CP.lateralTuning.which() != 'torque':
      raise ValueError('Camry TSS2 torque controller required')
    # FrogPilot mutates the CP tune in place. Keep CarrotPilot independent of mode history.
    self.carrot_tune, self.camry_ci = CP.lateralTuning.torque, CI
    self.carrot_stock = (self.carrot_tune.latAccelFactor, self.carrot_tune.friction)
    self.response = WheelResponse()
    self.set_mode(mode)
    self.nearby = NearbyCorrections()
    super().__init__(CP, CI)

  def set_mode(self, mode):
    """Start fresh lane and feedback histories, retaining the Camry torque tune."""
    self.carrot = None
    if mode == 'carrot':
      from openpilot.selfdrive.controls.lib.carrot_camry import CarrotCamry
      self.carrot = CarrotCamry(self.carrot_tune, self.camry_ci, self.carrot_stock)
    self.recovery = ModelPathRecovery(ordinary_corrections=mode == 'pulse', partial_clearance=mode == 'apex')
    self.lane = LowSpeedApex() if mode == 'apex' else SteadyLaneReference()
    self.mode = mode

  def _reset_history(self):
    super()._reset_history()
    self.error_filter = ResponseFilter()
    self.response.history.clear()
    self.lane.clear_motion()
    self.lane.midpoint.clear()
    self.nearby.clear()
    self.build_share = self.motion = 0.
    self.travel_deg = None
    self.raw_steer = 0.

  def _gas_veto(self, cs):
    """The accelerator interrupts lane steering in every mode except Apex."""
    return cs.gasPressed and self.mode != 'apex'

  def prepare(self, cs, stamp, now, vm, params, valid):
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
            cs.steeringPressed or cs.leftBlinker or cs.rightBlinker or cs.brakePressed or self._gas_veto(cs) or
            self.driver_hold_frames or self.return_limit is not None)):
      self.response.history.clear()
      self.motion = 0.
      return False
    self._measure_response(cs, stamp, vm, params)
    return True

  def _measure_response(self, cs, stamp, vm, params):
    lane, f = self.lane, self.recovery.feedback
    v = cs.vEgo
    change = self.response.observe(stamp, f.output_time, v, cs.steeringAngleDeg, params.angleOffsetDeg, cs.steeringRateDeg,
                                   cs.steeringTorqueEps, cs.steeringTorque, params.roll, f.returned_can)
    if change is None or not isfinite(change):
      self.motion = 0.
      return
    self.travel_deg = change
    # The lane reference handles position, heading and road arc. Protect
    # fast crossings and taper this adjustment back out as travel grows.
    reach = max(abs(lane.offset), abs(lane.projected), abs(lane.rate)*.60)
    decel = (self.response.history[0][3]-v)/.2
    share = max(0., min(1., (.10-reach)/.045, (.12-abs(lane.arc))/.06, (.13-abs(lane.rate))/.05,
                          (decel-1.)/.5, (v-10.-.50*decel)))
    # Decay only the amount of easing over at most half a second at
    # 100 Hz. Sign and demand are recomputed every tick. Fade out before
    # the existing lane reference hands back at 10 m/s.
    # Start only with rapid travel on a nearly straight road. The wider
    # taper above lets an existing adjustment fade as the road turns.
    onset = min(1., (abs(change)-.65)/.10, (.06-abs(lane.arc))/.03)
    self.motion = max(0., self.motion-.02, onset) if share else 0.
    # Positive lane acceleration calls for a right turn. Give movement
    # into that turn more weight than movement away from it.
    # At zero demand neither side is favored. Ramp in the directional
    # weight over the same 0.04 m/s² used by the feedback filter.
    direction = max(-1., min(1., lane.goal/.04))
    toward = max(0., min(1., -change*direction/.5))
    self.error_filter.ease = share*self.motion*(.5+.5*toward)
    self.build_share = max(0., min(share, (decel-1.25)/.65, self.motion))
    self.error_filter.target = lane.goal
    if self.error_filter.ease:
      # Positive wheel angle turns left. Positive lateral PID error turns right.
      factor = vm.curvature_factor(v)
      if not (isfinite(factor) and factor > 0. and isfinite(vm.sR) and vm.sR > 0.):
        self.build_share = self.error_filter.ease = self.motion = 0.
        self.travel_deg = None
        self.response.history.clear()
        return
      self.error_filter.travel = -self.error_filter.ease*radians(change)*factor*v**2/vm.sR

  def _confirmed_centering(self, cs, model, limits):
    """Signed offset for an unambiguous correction on the current pair of lines."""
    lane, f = self.lane, self.recovery.feedback
    if lane.weight != 1. or lane.observer_share != 1.:
      return 0.

    # An exact return confirms the older command. The newer one also
    # has to fit the current motor and rate limits for the next step.
    if not (f.latest and isfinite(f.latest[1]) and isfinite(cs.steeringTorqueEps)):
      return 0.
    pending = round(f.latest[1]*SCALE)
    if apply_meas_steer_torque_limits(pending, f.returned_can, cs.steeringTorqueEps, limits) != pending:
      return 0.

    # Count a correction only when the measured and estimated offsets agree
    # and centering contributes more to the target than the bend itself.
    offset = lane.measured_midpoint(model)
    correction = lane.lane_goal - lane.feedforward
    if (min(abs(offset), abs(lane.estimate)) > lane.CENTER[1] and offset*lane.offset > 0. and
        offset*lane.estimate > 0. and offset*correction > 0. and abs(correction) > abs(lane.feedforward)):
      return offset
    return 0.

  def steer(self, active, cs, stamp, vm, params, limited, curvature, target, clipped, delay, llk, model, toggles, fresh, limits):
    if self.carrot is not None:
      self._was_active = active
      return self.carrot.steer(self, active, cs, vm, params, limited, curvature, clipped, delay)
    if self.mode == 'solo':
      # Keep the normal Camry torque loop, driver handoff and clipping.
      # No lane-specific filtering, pacing or pending commands in Solo.
      return self.update(active, cs, vm, params, limited, curvature, clipped, delay, llk, model, toggles, fresh_inputs=fresh)
    lane, recovery = self.lane, self.recovery
    f = recovery.feedback
    now = f.checked_at
    direct = lane.active and curvature == target and not clipped
    current = active and direct and fresh and now is not None and lane.observed_at == now
    verified = self.prepare(cs, stamp, now, vm, params, current)
    if self.travel_deg is None:
      self.nearby.clear()
      lane.midpoint.clear(lane.stamp)
    lane.slowdown = (now, self.build_share) if self.build_share else None
    correction = self._confirmed_centering(cs, model, limits) if limited and verified and self.mode == 'apex' else 0.
    before_i = self.pid.i
    raw, angle, log = self.update(active, cs, vm, params, limited, curvature, clipped, delay, llk, model, toggles,
                                  fresh_inputs=fresh, ordinary_lane=direct, centering_error=correction,
                                  centering=direct or (recovery.tracking_midpoint and curvature == target),
                                  lane_reference=direct or (recovery.recovery.lane_demand is not None and curvature == target))
    # Preserve the float32 boundary from the original actuator message.
    request = float(np.float32(raw))
    if (active and not clipped and not self.driver_hold_frames and self.return_limit is None and cs.canValid and
        not (cs.steeringPressed or self._gas_veto(cs) or cs.brakePressed or cs.leftBlinker or cs.rightBlinker)):
      if not direct and curvature == target:
        request = recovery.pace_city_request(request, cs.steeringTorqueEps, limits, roll=params.roll if fresh else 0.)
      if direct and self.build_share and f.latest and isfinite(f.latest[1]):
        adjusted = ease_buildup(request, round(f.latest[1]*SCALE), f.returned_can, cs.steeringTorqueEps, limits,
                                share=self.build_share, offset=lane.offset, travel=self.travel_deg,
                                desired=log.desiredLateralAccel, measured=log.actualLateralAccel,
                                departure=lane)
        if (adjusted-request)*(self.pid.i-before_i) > 0.:
          self.pid.i = before_i
        request = adjusted
      prior = request
      # Positive lateral acceleration turns right. Positive steer turns left.
      factor = self.torque_params.latAccelFactor
      hold = -lane._hold_arc()/factor if direct and isfinite(factor) and factor > 0. else 0.
      request = lane.finish(request, cs.steeringTorqueEps, limits, recovery, self.pid, before_i, hold=hold)
      if direct and self.travel_deg is not None:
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
        if lane.share or self.error_filter.applied:
          recovery.status['centering_midpoint_check'].update(
            wheel_travel_50ms_deg=round(float(self.travel_deg), 4), slowdown_share=round(float(self.build_share), 4),
            filtered_offset_m=round(float(lane.offset+lane.midpoint.adjustment), 5),
            feedback_reduction=round(float(self.error_filter.applied), 5), combined_change_can=self.nearby.adjustment)
      log.output, log.i = request, float(self.pid.i)
    self.raw_steer = raw
    return float(np.float32(request)), angle, log
