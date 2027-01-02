"""Bounded recovery from a persistent model-path bias in the active steering flow.
Positive offset means the car is left of the lane center; positive curvature
means a right turn in model coordinates. No fixed directional offset is used.
"""
from collections import deque
from dataclasses import dataclass
import math
from bisect import bisect_right

from openpilot.selfdrive.car import apply_meas_steer_torque_limits
from openpilot.selfdrive.car.toyota.values import TOYOTA_STEER_COMMAND_SCALE
from openpilot.selfdrive.frogpilot.ragepilot import RAGEPILOT_FINGERPRINT
from openpilot.selfdrive.toad_modeld.wide_lane import WideLaneChoice, WideLaneEvidence
from openpilot.selfdrive.toad_modeld.single_line_clearance import HALF_BODY_M, TYPICAL_WIDTH_M, LaneWidth, LineClearance, apparent_widening, check_boundary


PATH_RECOVERY_ENABLED = True
LANE_CONFIDENCE_KEY = 'RagePilotLaneConfidence'


def confidence_percent(value):
  """Settings are canonical integer percentages. Fall back to the original floor."""
  if isinstance(value, bytes) and len(value) == 2 and value.isdigit():
    value = int(value)
  return value if type(value) is int and 60 <= value <= 90 else 90


@dataclass(frozen=True)
class Observation:
  now: float
  model_time: float
  frame: int
  speed: float
  curvature: float
  lane_offset: float
  path_bias: float
  lane_width: float
  confidence: float
  geometry_valid: bool = True
  active: bool = True
  override: bool = False
  lane_change: bool = False
  blinker: bool = False
  lane_slope: float = 0.
  lane_curvature: float = 0.
  evidence_only: bool = False
  track_lane: bool = False
  early_allowed: bool = False
  wide_target_left_m: float = 0.
  strong_confirmed: bool = False
  keep_early_measurement: bool = False
  outside_margin: float = 0.
  verified_frame: bool = False
  traffic_centering: bool = False
  highway_bias: bool = False
  midpoint: bool = False
  path_consistent: bool = False
  measured_midpoint: bool = False
  forward_midpoint: float | None = None
  slow_drift: bool = False
  verified_corridor: bool = False


class PathRecovery:
  VERSION = 67
  DEAD_BAND_M = .10
  CENTER_TARGET_M = .05
  PATH_RELEASE_BAND_M = .03
  CONFIRM_SECONDS = 1.0
  EARLY_SECONDS = .60
  EARLY_FRAMES = 13  # 12 intervals at 20 Hz
  MAX_CURVATURE = .0015
  MAX_BASE_CURVATURE = .0015
  # Unwinding an inside bias is permitted on a wider range of bends.
  # Tightening needs independent support from each boundary.
  MAX_UNWIND_CURVATURE = .004
  MAX_UNWIND_LAT_ACCEL = 1.5
  # Only an existing verified two-line correction may cross the
  # acquisition boundary. Never acquire a lane from a large displacement.
  CONTINUATION_LIMIT_M = .65
  MAX_LAT_ACCEL = .12
  HIGHWAY_MIDPOINT_ACCEL = .045
  PACED_CITY_ACCEL = .035
  CURVATURE_RATE = .0003
  LAT_ACCEL_RATE = .045
  INITIAL_CURVATURE_RATE = .0006
  INITIAL_TRIM_LIMIT = .00005

  @classmethod
  def turn_allowed(cls, curvature, speed, offset, lane_curvature):
    return (abs(curvature) <= cls.MAX_BASE_CURVATURE or
            (curvature * offset < 0. and abs(curvature) <= cls.MAX_UNWIND_CURVATURE
             and abs(curvature) * speed * speed <= cls.MAX_UNWIND_LAT_ACCEL
             and .5 <= lane_curvature / curvature <= 2.))

  @classmethod
  def midpoint_target(cls, obs):
    """Absolute curvature from the two lane lines alone, positive right."""
    if (obs.forward_midpoint is None or not math.isfinite(obs.forward_midpoint)
        or obs.wide_target_left_m or not .5 <= obs.speed <= 35.):
      return None
    preview = max(12., min(30., .8 * obs.speed))
    horizon = max(12., min(45., 1.5 * obs.speed))
    # Remove the near tangent to recover road curvature from the same
    # two lines at preview. Project the heading once over the return.
    arc = 2. * (obs.forward_midpoint - obs.lane_offset - obs.lane_slope*preview) / preview**2
    error = obs.lane_offset - math.copysign(cls.CENTER_TARGET_M, obs.lane_offset)
    return arc + 2. * (error + obs.lane_slope*horizon) / horizon**2

  def __init__(self, confidence_pct=90):
    self.confidence_floor = confidence_percent(confidence_pct) / 100.
    self.previous_time = None
    self.previous_frame = None
    self.midpoint_samples = deque(maxlen=24)
    self.reset()

  def reset(self):
    self.traffic_centering = False
    self.midpoint = False
    self.midpoint_samples.clear()
    self.midpoint_check = None
    self.path_since = None
    self.path_fallback = False
    self.early_start = self.early_paired_since = None
    self.early_frames = 0
    self.early_min_width = self.early_max_width = 0.
    self.evidence_time = None
    self.evidence_direction = 0
    self.outside = False
    self.outside_frames = 0
    self.outside_stamp = None
    self.confirmed = False
    self.city_paced = False
    self.release_cap = None
    self.rechecked_width = False
    self.trim = 0.
    self.lane_demand = None
    self.lane_priority = False
    self.midpoint_advance = 0.

  def _check_width_history(self, obs, tolerance, frames, duration, bend, path_agrees):
    samples = self.midpoint_samples
    for i in range(len(samples)-1, -1, -1):
      if abs(obs.lane_width - samples[i][2]) > tolerance:
        break
    else:
      return

    mismatch = dict(prior_width_m=round(samples[i][2], 5), tolerance_m=tolerance,
                    recent_frames=len(samples)-i)  # Includes the new observation.
    # A single old width can disagree with a complete city measurement.
    # A jump still clears everything before this check. Do not carry
    # steering over a pause or start a correction with retained history.
    n = self.EARLY_FRAMES
    if (self.confirmed and self.trim and not self.city_paced and obs.verified_frame and not obs.evidence_only
        and 12. <= obs.speed < 22. and obs.track_lane and not bend
        and not (obs.traffic_centering or obs.outside_margin or obs.wide_target_left_m)
        and obs.path_consistent and path_agrees and abs(obs.path_bias) >= .10 and obs.confidence >= .90
        and mismatch['recent_frames'] >= n and obs.model_time - samples[1-n][0] >= self.EARLY_SECONDS - 1e-6):
      recent = list(samples)[1-n:]
      widths = [row[2] for row in recent] + [obs.lane_width]
      steps = [b-a for a, b in zip(widths, widths[1:])]
      drift = (sum(widths[-4:]) - sum(widths[:4])) / 4.
      # Require variation in both directions and reject a sustained trend.
      if (all(row[3] >= .90 for row in recent) and 2.7 <= min(widths) <= max(widths) <= 3.6
          and max(widths) - min(widths) <= .10 and abs(drift) <= WideLaneChoice.MAX_BASELINE_DRIFT_M
          and min(steps) < -.01 and max(steps) > .01):
        self.rechecked_width = True
        while len(samples) >= n:
          samples.popleft()
        return

    # An older width can disagree with a complete recent measurement.
    # Only retain consecutive high-confidence evidence in an already
    # confirmed freeway lane or a rate-limited city correction. A jump
    # still clears the entire history before this check.
    city = self.city_paced and 12. <= obs.speed < 22.
    if (self.confirmed and obs.verified_frame and (obs.speed >= 22. or city) and not bend
        and obs.path_consistent and path_agrees and abs(obs.path_bias) >= .10
        and obs.confidence >= .90 and 2.7 <= obs.lane_width <= 3.6 and not obs.wide_target_left_m):
      for _ in range(i+1):
        samples.popleft()
      if (len(samples) >= frames-1 and obs.model_time-samples[0][0] >= duration-1e-6
          and all(confidence >= .90 for _, _, _, confidence in samples)
          and (not city or max(x[2] for x in samples) - min(x[2] for x in samples) <= .10)):
        # A sustained opening or narrowing still needs reconfirmation.
        widths = [samples[-j][2] for j in range(frames-1, 0, -1)] + [obs.lane_width]
        steps = [b-a for a, b in zip(widths, widths[1:])]
        if min(steps) < -.01 and max(steps) > .01:
          return
    samples.clear()
    return mismatch

  def _early_confirmation(self, obs, fresh_frame, skipped):
    """Advance the same ramp only for a large bias in a steady two-line lane."""
    # A verified short mismatch can interrupt a 100 Hz steering tick
    # between consecutive good 20 Hz camera frames. Keep only the visual
    # history, and require 100 ms of paired feedback after that interruption.
    measuring = obs.keep_early_measurement and obs.evidence_only
    eligible = ((obs.early_allowed or measuring) and (obs.traffic_centering or (obs.track_lane and obs.speed >= 5.)) and
                2.7 <= obs.lane_width <= 3.6 and obs.confidence >= .85 and
                abs(obs.lane_offset) >= .15 and abs(obs.path_bias) >= .10)
    if not eligible or skipped:
      self.early_start = self.early_paired_since = None
      self.early_frames = 0
    if measuring:
      self.early_paired_since = None
    elif eligible and self.early_paired_since is None:
      self.early_paired_since = obs.now
    if eligible and fresh_frame:
      # Also reject gradual widening across frames, even if each frame's
      # individual corridor appears parallel.
      if (self.early_start is None or obs.lane_width > self.early_min_width + .15 or
          obs.lane_width < self.early_max_width - .15):
        self.early_start = obs.model_time
        self.early_frames = 0
        self.early_min_width = self.early_max_width = obs.lane_width
      self.early_min_width = min(self.early_min_width, obs.lane_width)
      self.early_max_width = max(self.early_max_width, obs.lane_width)
      self.early_frames += 1
    return (self.early_start is not None and self.early_frames >= self.EARLY_FRAMES and
            self.early_paired_since is not None and obs.now-self.early_paired_since >= .10-1e-6 and
            obs.model_time - self.early_start >= self.EARLY_SECONDS-1e-6)

  def update(self, obs):
    continuing_priority, self.lane_priority = self.lane_priority, False
    # The absolute lane request is not an additive trim for the next tick.
    last_demand = None if continuing_priority else self.lane_demand
    self.lane_demand = None
    values = (obs.now, obs.model_time, obs.speed, obs.curvature, obs.lane_offset,
              obs.path_bias, obs.lane_width, obs.confidence, obs.lane_slope, obs.lane_curvature, obs.wide_target_left_m, obs.outside_margin)
    dt = 0. if self.previous_time is None else obs.now - self.previous_time
    self.previous_time = obs.now
    self.gate = None
    continuing = (obs.slow_drift and obs.midpoint and self.midpoint and self.confirmed
                  and not obs.evidence_only and self.trim * obs.lane_offset > 0.)
    limit_m = self.CONTINUATION_LIMIT_M if continuing else .50
    if not all(math.isfinite(v) for v in values):
      self.gate = 'invalid_input'
    elif not obs.geometry_valid:
      self.gate = 'geometry'
    elif obs.override or obs.lane_change or obs.blinker:
      self.gate = 'driver' if obs.override else 'maneuver'
    elif not obs.active:
      self.gate = 'inactive'
    elif not .5 <= obs.speed <= 35.:
      self.gate = 'speed'
    elif (not 0 <= obs.now - obs.model_time <= .2 or not 0 <= dt <= .2
          or (self.previous_frame is not None and obs.frame < self.previous_frame)):
      self.gate = 'timing'
    elif not 2.6 <= obs.lane_width <= 4.2 or obs.confidence < self.confidence_floor:
      self.gate = 'lane_quality'
    elif not self.turn_allowed(obs.curvature, obs.speed, obs.lane_offset, obs.lane_curvature) and not obs.outside_margin > 0.:
      self.gate = 'turn'
    elif abs(obs.lane_offset) > limit_m:
      self.gate = 'lane_offset'
    elif abs(obs.path_bias) > limit_m:
      self.gate = 'path_bias'
    if self.gate:
      self.reset()
      self.previous_frame = obs.frame
      return 0., 'gated'
    fresh_frame = self.previous_frame is None or obs.frame > self.previous_frame
    skipped = fresh_frame and self.previous_frame is not None and obs.frame != self.previous_frame + 1
    self.previous_frame = obs.frame
    # In an unambiguous lane the camera midpoint sets the position target.
    # Keep the original path agreement rule for uncertain geometry and wide lanes.
    if obs.midpoint != self.midpoint:
      self.reset()
    # With model guidance, the car and predicted path must remain off-center on
    # the same side. A path already recovering toward center needs no trim.
    # After confirmation, keep the correction until the car is nearer center.
    # A brief weak path bias retains confirmation and lets the trim fade.
    # In a consistent corridor, confirm the vehicle offset continuously.
    # The model can move closer to center without losing the lane evidence.
    # It must still agree on the side at all three lookaheads.
    path_threshold = self.PATH_RELEASE_BAND_M if self.confirmed or obs.track_lane else self.DEAD_BAND_M
    # On the paint side of the wide-lane reference, match the 3 cm
    # clearance threshold. Keep ordinary centering thresholds for approach.
    inside_gap = obs.wide_target_left_m * obs.lane_offset > 0.
    center_target = 0. if inside_gap else self.CENTER_TARGET_M
    lane_threshold = center_target if self.confirmed else (self.PATH_RELEASE_BAND_M if inside_gap else self.DEAD_BAND_M)
    path_agrees = abs(obs.path_bias) > path_threshold and obs.lane_offset * obs.path_bias < 0.
    persistent_bias = abs(obs.lane_offset) > lane_threshold and (obs.midpoint or path_agrees)
    if not persistent_bias:
      self.reset()
      return 0., 'centered_or_recovering'
    direction = 1 if obs.lane_offset > 0 else -1
    outside = obs.outside_margin > 0.
    missing_measurement = (outside and self.outside_stamp is not None and
                           (skipped or (fresh_frame and not .01 <= obs.model_time-self.outside_stamp <= .10)))
    if (self.evidence_direction != direction or self.outside != outside or missing_measurement
        or obs.traffic_centering != self.traffic_centering):
      self.reset()
      self.evidence_direction = direction
      self.traffic_centering = obs.traffic_centering
      self.midpoint = obs.midpoint
      self.outside = outside
      self.evidence_time = obs.model_time
    if outside and fresh_frame:
      self.outside_frames += 1
      self.outside_stamp = obs.model_time
    regular = obs.model_time - self.evidence_time >= self.CONFIRM_SECONDS and (not outside or self.outside_frames >= 21)
    # Below 5 m/s elapsed time alone cannot confirm a lane. Require
    # the full sequence of independent, stable camera observations.
    if obs.traffic_centering:
      regular = False
    early_ready = self._early_confirmation(obs, fresh_frame, skipped)
    if (obs.strong_confirmed and obs.early_allowed and obs.track_lane and not skipped
        and .15 <= abs(obs.lane_offset) and .10 <= abs(obs.path_bias) and obs.confidence >= .85
        and 2.7 <= obs.lane_width <= 3.6 and obs.speed >= 5. and not obs.wide_target_left_m):
      early_ready = True
    if obs.traffic_centering and not (self.confirmed or obs.verified_frame):
      early_ready = False
    if obs.midpoint:
      # Time alone cannot confirm a midpoint. A gap, jump or gradual widening
      # starts a new measurement. A pause can keep observations only.
      samples = self.midpoint_samples
      bend = abs(obs.curvature) > self.MAX_BASE_CURVATURE or abs(obs.curvature)*obs.speed**2 > .50
      # Keep an already supported ordinary correction through a gentle
      # turn. A sharper bend still needs the full second of lane evidence.
      early_turn = obs.track_lane and obs.strong_confirmed and path_agrees and obs.early_allowed
      if bend and not obs.traffic_centering and not (early_turn or (self.confirmed and obs.track_lane and path_agrees)):
        frames, duration = 21, 1.
      elif obs.traffic_centering or obs.confidence < .90:
        # At the selected confidence floor, require the longer sequence
        # of measured lane positions instead of discarding the whole run.
        frames, duration = self.EARLY_FRAMES, self.EARLY_SECONDS
      else:
        frames, duration = 8, .35
      loss = mismatch = None
      if fresh_frame:
        jump = samples and (skipped or not .01 <= obs.model_time-samples[-1][0] <= .10
                            or abs(obs.lane_offset-samples[-1][1]) > .08
                            or abs(obs.lane_width-samples[-1][2]) > .15)
        if jump or not (obs.path_consistent and path_agrees and abs(obs.path_bias) >= .20):
          self.path_since = None
        elif self.path_since is None:
          self.path_since = obs.model_time
        width_tolerance = .10 if obs.confidence < .90 else .15
        if jump:
          if skipped:
            loss = 'skipped_frame'
          elif not .01 <= obs.model_time-samples[-1][0] <= .10:
            loss = 'frame_timing'
          elif abs(obs.lane_offset-samples[-1][1]) > .08:
            loss = 'offset_jump'
          else:
            loss = 'width_jump'
          samples.clear()
        else:
          mismatch = self._check_width_history(obs, width_tolerance, frames, duration, bend, path_agrees)
          if mismatch is not None:
            loss = 'width_history'
        samples.append((obs.model_time, obs.lane_offset, obs.lane_width, obs.confidence))
      ready = len(samples) >= frames and obs.model_time-samples[0][0] >= duration-1e-6
      window_ready = ready
      # The independent two-line history can span a change from path
      # guidance to midpoint. Recheck both boundaries and the return
      # before starting from zero, never carry a command through a pause.
      if (obs.measured_midpoint and obs.track_lane and obs.path_consistent and path_agrees
          and not (outside or obs.traffic_centering or obs.wide_target_left_m or skipped)):
        ready = True
      # A gradual width change invalidates the midpoint history. Keep
      # an existing ordinary correction only if the independent path has
      # supported it for a full second. Never bridge a jump or a pause.
      self.path_fallback = (not ready and self.confirmed and not obs.traffic_centering and
                            not obs.evidence_only and obs.verified_frame and self.path_since is not None and
                            obs.model_time-self.path_since >= self.CONFIRM_SECONDS)
      regular = (ready and (self.confirmed or obs.verified_frame)) or self.path_fallback
      early_ready = regular and obs.verified_frame
      # Diagnostics only. A new sample count need not reset evidence_time,
      # and an independent measurement can satisfy the ordinary window early.
      if obs.evidence_only:
        check = 'feedback_pause'
      elif self.path_fallback:
        check = 'path_fallback'
      elif not ready:
        check = 'frame_count' if len(samples) < frames else 'frame_span'
      elif not regular:
        check = 'verified_return'
      else:
        check = 'window_ready' if window_ready else 'independent_history'
      self.midpoint_check = dict(check=check, frames=len(samples), need_frames=frames, need_s=duration,
                                 span_s=round(obs.model_time-samples[0][0], 4) if samples else None,
                                 confidence=round(obs.confidence, 5), loss=loss)
      if self.rechecked_width:
        self.midpoint_check['width_rechecked'] = True
      if mismatch is not None:
        self.midpoint_check.update(mismatch)
    if not (regular or early_ready) or obs.evidence_only:
      self.trim = 0.
      self.midpoint_advance = 0.
      self.confirmed = False
    if obs.evidence_only:
      # Preserve only the measurement. Require a fresh unrestricted return.
      return 0., 'paused'
    # Feedback can settle on a later control tick of a new camera frame.
    # Only verified camera evidence with a fresh exact return can use it.
    if (fresh_frame and (regular or early_ready)) or (obs.verified_frame and early_ready):
      self.confirmed = True
    if not self.confirmed:
      return self.trim, 'confirming'
    # The fitted lane slope is relative to the vehicle heading. A slope opposite
    # the correction direction means the car is already heading into the lane.
    heading_distance = max(12., min(45., obs.speed * 1.5))
    projected_return = max(0., -direction * obs.lane_slope) * heading_distance
    closing_distance = projected_return
    # Check a small projected return against eight actual lane samples.
    # Estimate each boundary from the fitted midpoint and near width.
    # Credit the faster return so widening on one side alone cannot
    # authorize extra steering. Keep at least half the heading discount.
    if (obs.midpoint and obs.verified_frame and obs.track_lane and not (bend or outside or self.rechecked_width
        or obs.traffic_centering or obs.wide_target_left_m or self.path_fallback) and self.trim * direction > 0.
        and 12. <= obs.speed < 22. and 0. < dt <= .015 and abs(obs.lane_offset) >= .15
        and 0. < closing_distance < .075 and abs(obs.curvature) * obs.speed**2 < self.MAX_LAT_ACCEL
        and len(samples) >= 8 and all(samples[-i][3] >= .95 and 2.7 <= samples[-i][2] <= 3.6 for i in range(1, 9))):
      span, moved, width_change = (sum(samples[-i][j] - samples[-i-4][j] for i in range(1, 5)) / 4. for j in range(3))
      parallel_motion = abs(width_change) < 1e-6 or abs(moved) > .5 * abs(width_change) + .001
      if parallel_motion and .15 <= span <= .25 and abs(width_change) <= .04:
        return_speed = max(0., -direction * moved + .5 * abs(width_change)) / span
        self.midpoint_check['return_mps'] = round(return_speed, 5)
        closing_distance = min(closing_distance, max(.5 * closing_distance, return_speed * heading_distance / obs.speed))
    lane_error = max(0., abs(obs.lane_offset) - center_target - closing_distance)
    path_support = min(1., max(0., (abs(obs.path_bias) - self.DEAD_BAND_M) / self.DEAD_BAND_M))
    bias = lane_error * path_support
    if obs.midpoint and not self.path_fallback:
      # Use measured heading to discount a return already in progress.
      # The absolute lane target is selected after the geometry checks below.
      bias = lane_error
    elif obs.track_lane:
      # Taper toward zero as the predicted path approaches the center.
      # Cap the error by the remaining predicted offset to avoid adding
      # a large correction when the model is already bringing us back.
      residual = max(0., abs(obs.path_bias) - self.PATH_RELEASE_BAND_M)
      # Join the original response at half support (15 cm). Leave
      # stronger, sustained biases on the existing response curve.
      half_support = 1.5 * self.DEAD_BAND_M
      if abs(obs.path_bias) < half_support:
        support = .5 * residual / (half_support - self.PATH_RELEASE_BAND_M)
        bias = max(bias, min(lane_error, residual) * support)
    accel_cap = .06 if obs.wide_target_left_m else self.MAX_LAT_ACCEL
    bound = min(self.MAX_CURVATURE, accel_cap / obs.speed**2)
    if outside:
      # Never request more curvature than either measured boundary, nor
      # more than half the ordinary lateral acceleration allowance.
      bound = min(bound, obs.outside_margin, .06 / obs.speed**2)
    response_distance = max(12., min(45., obs.speed * 1.25))
    # Select the path before applying steering limits. The centerline
    # defines both the road arc and the return to center. Keep the
    # learned turn as the fallback and as the reference for a bounded
    # handover. Never add steering against a measured return.
    aim = self.midpoint_target(obs) if obs.midpoint and not (self.path_fallback or outside) else None
    if aim is None:
      target = direction * min(bound, 2 * bias / response_distance**2)
    else:
      allowance = min(bound, 2 * lane_error / response_distance**2)
      target = direction * min(allowance, max(0., direction * (aim - obs.curvature)))
      self.midpoint_check.update(aim_mps2=round(aim*obs.speed**2, 5),
                                 model_mps2=round(obs.curvature*obs.speed**2, 5))
    settled = False
    if obs.midpoint and obs.speed >= 22. and abs(obs.curvature)*obs.speed**2 <= .50:
      limit = self.HIGHWAY_MIDPOINT_ACCEL
      if (aim is not None and obs.verified_frame and obs.confidence >= .95
          and obs.model_time-self.evidence_time >= self.CONFIRM_SECONDS and lane_error > 0.
          and direction*self.trim*obs.speed**2 >= limit - .0001
          and len(samples) >= 8 and all(conf >= .95 for _, _, _, conf in list(samples)[-8:])):
        # Fit the turn to the measured distance still to recover. Aim
        # for the same absolute curvature regardless of the model turn.
        # Convert to the bounded delta only for the existing actuator ramp.
        settled = True
        goal = min(max(0., direction*aim), limit * min(1., lane_error/.20) / obs.speed**2)
        target = direction * max(0., goal - direction*obs.curvature)
        limit = .070
        self.midpoint_check['lane_goal_mps2'] = round(direction*goal*obs.speed**2, 5)
      target = direction * min(abs(target), limit / obs.speed**2)
    # Limit buildup after a rate constraint or a width recheck. The
    # recheck alone never grants permission to pace a steering request.
    # Use the existing ramp to avoid a step when the ceiling changes.
    if (self.city_paced or self.rechecked_width) and obs.midpoint and 12. <= obs.speed < 22. and abs(obs.curvature)*obs.speed**2 <= .50:
      target = direction * min(abs(target), self.PACED_CITY_ACCEL / obs.speed**2)
    if continuing:
      # Continue the correction already in progress without building
      # extra curvature beyond the normal acquisition range. Wind it
      # down as soon as heading projects a return to the lane.
      target = direction * min(abs(target), abs(self.trim), self.PACED_CITY_ACCEL / obs.speed**2)
      if closing_distance >= self.PATH_RELEASE_BAND_M:
        target = 0.
      self.midpoint_check['slow_drift'] = True
    # After an achievable low-speed release, wind down the existing
    # correction with the normal ramp. Let it grow normally again after
    # one confirmation window, even on a long uninterrupted approach.
    if self.release_cap is not None:
      ceiling, until = self.release_cap
      if obs.midpoint and 5. <= obs.speed < 12. and obs.now < until:
        target = direction * min(abs(target), ceiling)
      else:
        self.release_cap = None
    if obs.traffic_centering and obs.midpoint and obs.curvature * direction < 0. and closing_distance > 0.:
      # In slow traffic an opposing model turn can end the midpoint at
      # MAX_BASE_CURVATURE. Ease back as heading shows a return.
      remaining = max(0., self.MAX_BASE_CURVATURE - abs(obs.curvature))
      target = direction * min(abs(target), remaining)
    accel_rate = self.LAT_ACCEL_RATE / obs.speed**2
    step = min(self.CURVATURE_RATE, accel_rate) * dt
    # At low speed the normal ramp can take several seconds. Only speed up
    # the first part of a growing correction on verified two-line returns.
    # Keep the first step, release rate and steady target unchanged.
    if (not obs.midpoint and obs.verified_frame and 0. < dt <= .015 and accel_rate > self.CURVATURE_RATE
        and 0. < direction*self.trim < min(abs(target), self.INITIAL_TRIM_LIMIT)):
      support = min(1., max(0., (min(lane_error, abs(obs.path_bias)) - self.DEAD_BAND_M) / self.DEAD_BAND_M))
      rate = self.CURVATURE_RATE + support * (min(self.INITIAL_CURVATURE_RATE, accel_rate) - self.CURVATURE_RATE)
      step = max(step, min(rate * dt, self.INITIAL_TRIM_LIMIT - abs(self.trim)))
    # A confirmed freeway bias can lose most of its response to brief
    # pauses. Build just the initial portion sooner on exact returns.
    # Keep the original first tick, final target and release unchanged.
    if (obs.highway_bias and not (obs.midpoint or outside or obs.wide_target_left_m) and
        0. < dt <= .015 and 0. < direction*self.trim < direction*target and
        closing_distance < .05 and min(abs(obs.lane_offset), abs(obs.path_bias)) >= .15):
      initial = .012 / obs.speed**2
      step = max(step, min(3. * step, initial - abs(self.trim)))
    if not (obs.midpoint and not self.path_fallback and 0. < direction*self.trim < direction*target):
      self.midpoint_advance = 0.
    # A path predicting at least the current offset gets one bounded
    # unwind. The general city ramp must not spend that allowance again.
    outward_path = (obs.path_consistent and path_agrees and abs(obs.path_bias) >= max(.15, abs(obs.lane_offset)))
    limit_rise = outward_path or self.midpoint_advance > 0.
    if obs.midpoint and not self.path_fallback and 0. < dt <= .015:
      # Recheck wheel feedback on each faster step. Wind back at least
      # as quickly as we built up when heading predicts a return.
      rate = min(self.INITIAL_CURVATURE_RATE, 3.*accel_rate)
      if settled:
        step = max(step, rate*dt)
      if closing_distance > 0. and abs(target) < abs(self.trim):
        step = max(step, rate*dt)
      elif 0. < direction*self.trim < direction*target:
        current = abs(self.trim)
        limit = .5 * self.MAX_LAT_ACCEL / obs.speed**2
        if obs.verified_frame and obs.confidence >= .90:
          if lane_error >= .10:
            initial = min(.5*self.MAX_CURVATURE, (.028 if bend else .012)/obs.speed**2)
            step = max(step, min(rate*dt, initial-current))
          # The base turn can still point toward the nearer line even when
          # the path predicts a persistent offset. Advance only the part
          # that unwinds this turn, up to straight or the fitted lane curve.
          if (12. <= obs.speed < 22. and not (bend or outside or self.city_paced or obs.wide_target_left_m or obs.traffic_centering)
              and 2.7 <= obs.lane_width <= 3.6 and outward_path and lane_error >= .075
              and projected_return < self.CENTER_TARGET_M):
            outward = min(-direction * obs.curvature, direction * (obs.lane_curvature - obs.curvature))
            early = min(rate*dt, min(outward, limit, abs(target)) - current)
            if early > step:
              self.midpoint_advance += early - step
              step = early
        # Count this advance against normal growth at half the acceleration
        # allowance. This balance can only reduce growth, never slow release.
        if self.midpoint_advance:
          withheld = min(self.midpoint_advance, step, max(0., current + step - limit))
          step -= withheld
          self.midpoint_advance -= withheld
          self.midpoint_check['advance_mps2'] = round(self.midpoint_advance * obs.speed**2, 6)
    # A confirmed city drift can spend most of the available time
    # building trim. Advance only the first half of the normal allowance
    # while both boundaries and the path still support the same return.
    if (obs.midpoint and obs.verified_frame and not (limit_rise or self.path_fallback or self.city_paced or self.rechecked_width
                                                     or outside or bend or obs.traffic_centering or obs.wide_target_left_m)
        and 12. <= obs.speed < 22. and obs.confidence >= .95 and obs.path_consistent and path_agrees
        and 2.7 <= obs.lane_width <= 3.6 and 0. < dt <= .015 and lane_error >= .075 and closing_distance < .03
        and 0. < direction*self.trim < direction*target):
      step = max(step, min(3.*accel_rate*dt, .5*self.MAX_LAT_ACCEL/obs.speed**2 - abs(self.trim)))
    # Track the absolute two-line acceleration through small changes in
    # model curvature. Recompute the difference from the current model
    # only after choosing the request. A pause discards the reference.
    if (aim is not None and obs.verified_frame and obs.track_lane and not continuing_priority
        and not (self.rechecked_width or bend or obs.traffic_centering or obs.wide_target_left_m)
        and 12. <= obs.speed < 22. and 2.7 <= obs.lane_width <= 3.6 and 0. < dt <= .015
        and lane_error >= .075 and closing_distance < .03 and abs(obs.curvature)*obs.speed**2 < self.MAX_LAT_ACCEL
        and len(samples) >= 8 and all(samples[-i][3] >= .95 for i in range(1, 9))
        and direction * self.trim > 0. and direction * (aim - obs.curvature) > 0.):
      speed2 = obs.speed**2
      previous = last_demand if last_demand is not None else (obs.curvature + self.trim)*speed2
      goal = max(-self.MAX_LAT_ACCEL, min(self.MAX_LAT_ACCEL, aim * speed2))
      # Keep the faster onset inside the initial correction budget.
      # Once established, slew the combined request at the ordinary
      # rate. A falling lane target can unwind at the faster rate.
      building = direction * (goal - previous) > 0.
      established = abs(self.trim) * speed2 >= .5 * self.MAX_LAT_ACCEL
      increment = self.LAT_ACCEL_RATE * dt * (1. if building and established else 3.)
      if building and limit_rise:
        increment = min(increment, step * speed2)
      demand = previous + max(-increment, min(increment, goal - previous))
      self.trim = direction * min(allowance, max(0., direction * (demand / speed2 - obs.curvature)))
      self.lane_demand = (obs.curvature + self.trim) * speed2
      self.midpoint_check['lane_goal_mps2'] = round(goal, 5)
    else:
      self.trim += max(-step, min(step, target-self.trim))
    self.trim = max(-bound, min(bound, self.trim))
    if aim is not None:
      self.midpoint_check['request_mps2'] = round((obs.curvature + self.trim)*obs.speed**2, 5)
    if obs.midpoint and not self.path_fallback:
      # Keep the display state compatible. A heading discount can fully
      # account for the remaining offset without consulting the path bias.
      self.midpoint_check['heading_return_m'] = round(closing_distance, 5)
      if not lane_error:
        self.midpoint_check['check'] = 'heading_return' if closing_distance else 'center_target'
    state = 'recovering' if bias > 0 else ('releasing' if self.trim else 'waiting_for_path_bias')
    # In a confirmed, nearly straight city lane, the model can turn
    # toward the nearer marking harder than the two-line ramp can
    # correct. Use the absolute lane aim with the existing ramp as
    # its magnitude limit. Keep the ramp separate from the model so
    # losing verification cannot leave a stored steering increment.
    # Enter only for a model term within one 10 ms jerk allowance.
    if (aim is not None and obs.verified_corridor and not (bend or self.city_paced or self.rechecked_width)
        and 12. <= obs.speed < 22. and obs.track_lane and obs.path_consistent and len(samples) >= 8
        and obs.model_time - samples[-8][0] >= .30 and 0. < dt <= .015 and self.trim * aim > 0. and self.trim * obs.curvature < 0.
        and direction * (obs.curvature + self.trim) < 0. and abs(obs.curvature) * obs.speed**2 <= self.MAX_LAT_ACCEL
        and closing_distance < self.CENTER_TARGET_M and lane_error >= .075
        and all(direction * samples[-i][1] >= .15 for i in range(1, 9))
        and (continuing_priority or (abs(obs.curvature) * obs.speed**2 <= .05
                                    and closing_distance < self.PATH_RELEASE_BAND_M and abs(obs.lane_offset) >= .20
                                    and direction * (obs.lane_offset - samples[-8][1]) >= -.01))):
      goal = direction * min(abs(aim), abs(self.trim))
      applied = direction * min(bound, abs(goal - obs.curvature))
      self.lane_priority = True
      self.lane_demand = (obs.curvature + applied) * obs.speed**2
      self.midpoint_check.update(lane_priority=True, lane_goal_mps2=round(goal * obs.speed**2, 5),
                                 request_mps2=round(self.lane_demand, 5))
      return applied, state
    return self.trim, state


def recovery_enabled(car_params, controller, toggles):
  """Select the Camry correction independently of the driving model."""
  return (PATH_RECOVERY_ENABLED and car_params.carName == 'toyota' and car_params.carFingerprint == RAGEPILOT_FINGERPRINT
          and car_params.lateralTuning.which() == 'torque'
          and getattr(toggles, 'car_model', None) == RAGEPILOT_FINGERPRINT
          and getattr(toggles, 'ragepilot_enabled', False) is True
          and getattr(toggles, 'ragepilot_starpilot_response', False) is True
          and not getattr(controller, 'use_nnff', False) and not getattr(controller, 'use_nnff_lite', False))


def recovery_inputs_valid(sm, car_state):
  # controlsd receives carState on a dedicated socket. It is deliberately not
  # one of sm's subscriptions, so passing it to sm.all_checks raises KeyError.
  return bool(car_state.canValid and sm.all_checks(['modelV2', 'liveParameters']))


@dataclass(frozen=True)
class LaneGeometry:
  valid: bool = False
  lane_offset: float = 0.
  path_bias: float = 0.
  lane_width: float = 0.
  confidence: float = 0.
  lane_slope: float = 0.
  lane_curvature: float = 0.
  condition: str = "geometry_unavailable"
  wide: WideLaneEvidence | None = None
  strong_corridor: bool = False
  stable_shape: bool = False
  boundary_curvatures: tuple[float, float] = (0., 0.)
  parallel_lane: bool = False
  clear_midpoint: bool = False
  path_centered: bool = False
  min_width_m: float | None = None
  max_width_m: float | None = None
  near_lines: tuple[float, float] | None = None
  forward_midpoint: float | None = None
  slow_drift: bool = False
  max_line_std: float = math.inf
  road_curvature: float = 0.


def lane_geometry(model, speed, camera_offset=.04, *, confidence_floor=.90, lane_only=False, continuing=False, road_fit=False):
  """Fit the lane boundaries. A lane-only fit never samples the predicted path."""
  try:
    probabilities = [float(model.laneLineProbs[i]) for i in (1, 2)]
    confidence = min(probabilities)
    uncertainty = [float(model.laneLineStds[i]) for i in (1, 2)]
    if (any(not math.isfinite(v) or not confidence_floor <= v <= 1. for v in probabilities)
        or any(not math.isfinite(v) or not 0 <= v <= .35 for v in uncertainty)
        or not math.isfinite(speed) or not math.isfinite(camera_offset)):
      return LaneGeometry(condition='weak_lines')

    def xy(series):
      xs, ys = list(map(float, series.x)), list(map(float, series.y))
      if (len(xs) != len(ys) or len(xs) < 2
          or not all(math.isfinite(v) for v in (*xs, *ys))
          or any(b <= a for a, b in zip(xs, xs[1:]))):
        raise ValueError('Invalid geometry')
      return xs, ys

    def sample(points, distance):
      xs, ys = points
      if not xs[0] <= distance <= xs[-1]:
        raise ValueError('Short geometry')
      index = min(len(xs)-2, max(0, bisect_right(xs, distance)-1))
      fraction = (distance-xs[index])/(xs[index+1]-xs[index])
      return ys[index] + fraction*(ys[index+1]-ys[index])

    left, right, path = xy(model.laneLines[1]), xy(model.laneLines[2]), None if lane_only else xy(model.position)
    near = (0., 2.5, 5., 7.5, 10.)
    lookahead = max(12., min(30., speed*.8))
    distances = (*near, lookahead)
    boundaries = [(sample(left, distance), sample(right, distance)) for distance in distances]
    widths = [r - l for l, r in boundaries]
    # A widening or narrowing lane can indicate a merge or a fork even when
    # each individual width and the model's paint probabilities look plausible.
    spread = max(widths) - min(widths)
    # Both lines already meet the configured probability. Keep the tighter
    # position uncertainty for a wide lane and the independent early gate.
    precise = max(uncertainty) <= .25
    strong = confidence >= .85 and precise
    opening = (precise and min(widths) >= 2.7 and max(widths) <= 4.8 and widths[-1] >= 3.7
               and widths[-1]-widths[0] > .15 and all(b >= a-.05 for a, b in zip(widths, widths[1:])))
    rejected = any(not 2.6 <= width <= 4.2 for width in widths) or spread > .35
    if rejected and not opening:
      return LaneGeometry(condition='changing_width')
    for index, (edge, std) in enumerate(zip(getattr(model, 'roadEdges', ()), getattr(model, 'roadEdgeStds', ()))):
      if index >= 2 or not math.isfinite(std) or not 0. <= std <= .35:
        continue
      edge_points = xy(edge)
      side = -1 if index == 0 else 1
      if any(side * (sample(edge_points, distance) - lane[index]) < -.25
             for distance, lane in zip(distances, boundaries)):
        return LaneGeometry(condition='edge_conflict')
    centers = [(l + r) * .5 for l, r in boundaries]
    biases = (0., 0., 0.) if lane_only else tuple(sample(path, distances[i])-centers[i] for i in (2, 4, 5))
    wide = None
    # A centred path can straddle the midpoint by millimetres. Apply
    # the existing neutral band to all three samples together. A real
    # crossing still vetoes a side, including after a tug.
    max_bias = max(map(abs, biases))
    neutral = max_bias <= PathRecovery.PATH_RELEASE_BAND_M
    if (precise and (opening or (min(widths) >= 3.7 and spread <= .15))
        and abs(centers[0]+camera_offset) <= .50 and max_bias <= .50
        and (opening or neutral or all(b*biases[-1] > 0. for b in biases[:2]))
        and (neutral or not (min(biases) < -1e-6 and max(biases) > 1e-6))):
      wide = WideLaneEvidence(*boundaries[0], opening,
                              (widths[2], widths[4], widths[5]), biases, min(widths), max(widths))
    if rejected:
      return LaneGeometry(condition='changing_width', wide=wide)
    mean_y = sum(centers[:5])/5
    slope = sum((x-5.)*(y-mean_y) for x, y in zip(near, centers[:5]))/62.5
    # Fit a quadratic at the five evenly spaced near-field samples. The
    # linear fit alone gives the tangent five metres ahead on a bend.
    # Centered x² basis, orthogonal to the constant and linear terms.
    quadratic_basis = (12.5, -6.25, -12.5, -6.25, 12.5)
    quadratic = sum(w*y for w, y in zip(quadratic_basis, centers)) / 546.875
    offset = mean_y - 5.*slope + 12.5*quadratic + camera_offset
    slope -= 10.*quadratic
    # Mirrored float32 lane coordinates need not cancel exactly. An
    # effectively tangent lane must not trigger a faster release on one side.
    if abs(slope) <= 1e-7:
      slope = 0.
    bias = biases[-1]
    if not all(math.isfinite(v) for v in (offset, bias, slope)):
      return LaneGeometry()
    # Lane-heading slopes here are small. Use the exact signed curvature.
    curvature = 2.*quadratic / math.hypot(1., slope)**3
    # A far point alone can lie on a different branch. Only retain a
    # correction when both intermediate path samples support the same side.
    condition = 'consistent'
    if spread > .25:
      condition = 'changing_width'
    elif min(map(abs, biases)) <= 1e-6 or any(b*bias <= 0. for b in biases[:2]):
      # A path touching center to within float32 precision supplies
      # no signed support. Independent midpoint eligibility is unchanged.
      condition = 'path_crossing'
    if wide and (abs(offset) > .50 or (offset*bias > 0. and min(abs(offset), abs(bias)) > .03)):
      wide = None
    # The nearer path samples must independently support earlier centering.
    stable_shape = (max(uncertainty) <= .25 and condition == 'consistent' and min(widths) >= 2.7 and max(widths) <= 3.6
                    and spread <= .15 and all(abs(b) >= .10 for b in biases))
    # Parallel markings can be farther apart than the 3.6 m early
    # confirmation window without qualifying for a wide-lane reference.
    # Require tighter geometry across the entire lookahead in this band.
    parallel = (strong and condition == 'consistent' and 3.6 < max(widths) <= 3.85 and spread <= .10
                and max(uncertainty) <= .20 and all(.10 <= abs(b) <= .50 for b in biases))
    curves = (0., 0.)
    # Check the two painted boundaries independently of the predicted path.
    # A split, an opening, or inconsistent near and far shape is ambiguous.
    # Both probabilities already meet the selected confidence floor.
    # In a narrow, nearly parallel corridor use the same uncertainty
    # allowance as the established strong-corridor fit.
    stable_width = 2.7 <= min(widths) and max(widths) <= 3.6 and spread <= .10
    # Faded paint can be less certain than the other boundary. Only
    # accept that pair with an independently precise opposite marking,
    # a stable width and the longer midpoint history above. The actual
    # positions of both lines still determine the midpoint.
    asymmetric = (confidence < .90 and stable_width and
                  any(prob >= .90 and std <= .18 for prob, std in zip(probabilities, uncertainty)))
    # Keep computing both boundary fits through a small, short-lived loss of
    # precision on one line. The caller checks the age and full lane history.
    supported = (lane_only and continuing and confidence >= .80 and spread <= .05
                 and max(uncertainty) <= .23 and any(p >= .90 and s <= .16 for p, s in zip(probabilities, uncertainty)))
    midpoint_shape = ((max(uncertainty) <= (.25 if stable_width else .20) or asymmetric or supported) and
                      min(widths) >= 2.7 and max(widths) <= 3.85 and spread <= .15 and abs(slope) <= .04 and
                      not any(b*offset > 0. and abs(b) > PathRecovery.DEAD_BAND_M for b in biases) and
                      abs(centers[-1] - (offset-camera_offset + lookahead*(slope+quadratic*lookahead))) <= .25)
    clear_midpoint = midpoint_shape and max_bias <= .50
    # Require independent agreement at 5 m, 10 m and preview. An opening,
    # a crossing path or a distant reference cannot use this measurement.
    slow_drift = (midpoint_shape and stable_shape and stable_width and confidence >= .95
                  and 5. <= speed < 12. and .50 < abs(offset) <= PathRecovery.CONTINUATION_LIMIT_M
                  and max_bias <= PathRecovery.CONTINUATION_LIMIT_M and all(b*offset < 0. for b in biases)
                  and min(-boundaries[0][0], boundaries[0][1]) >= 1.)
    if (strong and stable_shape) or clear_midpoint:
      # Use the same 0–10 m fit independently on each boundary.
      def boundary_curvature(side):
        ys = [pair[side] for pair in boundaries[:5]]
        q = sum(w*y for w, y in zip(quadratic_basis, ys)) / 546.875
        tangent = sum((x-5.)*y for x, y in zip(near, ys)) / 62.5 - 10.*q
        return 2.*q / math.hypot(1., tangent)**3
      curves = (boundary_curvature(0), boundary_curvature(1))
    road_curvature = 0.
    if road_fit:
      # Keep the original ten-metre fit for the evidence gates. Fit the
      # longer arc from the same publication for the motion observer.
      span = min(25., max(10., .8*speed))
      middle = [.5*(sample(left, span*i/4.) + sample(right, span*i/4.)) for i in range(5)]
      arc = sum(w*y for w, y in zip((2., -1., -2., -1., 2.), middle)) / (.875*span**2)
      road_curvature = 2.*arc / math.hypot(1., slope)**3
    return LaneGeometry(True, offset, bias, widths[0], confidence, slope, curvature, condition, wide,
                        strong and stable_shape, stable_shape, curves, parallel, clear_midpoint, max_bias <= 1e-6,
                        min(widths), max(widths), boundaries[0], centers[-1]+camera_offset, slow_drift, max(uncertainty), road_curvature)
  except (AttributeError, TypeError, ValueError, IndexError, OverflowError):
    return LaneGeometry()


def _camry_output_error(output, age, limit=.8):
  """Absolute target versus returned command error in one fresh Toyota packet."""
  try:
    target, sent = output.toadPilotHighTorqueTargetCan, output.steerOutputCan
    if (0. <= age <= .03 and output.toadPilotSteerRequest and math.isfinite(target) and math.isfinite(sent)
        and abs(target) < limit * TOYOTA_STEER_COMMAND_SCALE and math.isfinite(output.steer)
        and abs(output.steer) < limit):
      return abs(target - sent) / TOYOTA_STEER_COMMAND_SCALE
  except (AttributeError, TypeError, ValueError):
    pass
  return math.inf


def matched_camry_output(output, age):
  return _camry_output_error(output, age) <= .01


class CamryCenteringFeedback:
  """Match the Camry's returned command to the request that produced it.

  card publishes its previous output before processing the next request.
  A newly computed request and that output are normally two ticks apart.
  Keep controlsd's general limit flag untouched for the torque controller.
  """
  # Age of the matched request at the check. Normally about 19 ms. A control
  # tick that runs late publishes its request late, so the next check can
  # find it 12 to 14 ms old. The value, the order of the publications and
  # their spacing identify the request. Age only bounds a stalled stream.
  REQUEST_AGE_S = (.010, .026)
  # Largest command that can confirm a return, as a share of full command.
  # A firm bend can need 1200 of the 1500 units by itself, so Apex raises
  # the limit while it follows one.
  MAX_STEER, FIRM_STEER = .80, .95

  def __init__(self):
    self.older = self.latest = None
    self.max_steer = self.MAX_STEER
    self.output_time = None
    self.previous_exact = self.previous_matched = False
    self.can_keep_observation = False
    self.fresh_return = False
    self.lag_start = None
    self.midpoint_active = False
    self.pending_release = None
    self.expected_step = self.pending_lane = None
    self.lane_checks = self.lane_misses = 0
    self.release_checks = self.release_misses = 0
    # The last returned packet with the motor torque of the same tick. card
    # limits the next command from exactly these two values.
    self.packet = None
    self.motor_limited = False
    self.motor_checks = 0
    self.checked_at = self.target_can = self.returned_can = self.blocked_by = None

  def record(self, stamp, steer, active):
    if not active or not math.isfinite(steer) or abs(steer) >= self.max_steer:
      self.older = self.latest = None
    else:
      self.older, self.latest = self.latest, (stamp, steer)

  def _motor_limit(self, target, sent, previous, limits):
    """Did Toyota's motor torque limit alone produce this lower return?

    The motor can fall behind after a request was published. card then
    steps the command back instead of up. The same calculation on the same
    inputs must give the returned integer. A request that was already out
    of reach of the rate limit is not explained, except for the one that
    was in flight when the motor limit stepped in.
    """
    was_limited, self.motor_limited = self.motor_limited, False
    if previous is None or limits is None or target == sent or target != round(target) or sent != round(sent):
      return False
    _, last, motor = previous
    rate_only = apply_meas_steer_torque_limits(target, last, target, limits)
    if apply_meas_steer_torque_limits(target, last, motor, limits) != sent or not (rate_only == target or was_limited):
      return False
    self.motor_limited = sent != rate_only
    return True

  def check(self, output, stamp, now, valid, limited, motor=None, limits=None):
    advancing = self.output_time is None or stamp > self.output_time
    error = _camry_output_error(output, now-stamp, self.max_steer)
    coherent = (valid and math.isfinite(error) and
                abs(output.steer * TOYOTA_STEER_COMMAND_SCALE - output.steerOutputCan) < .001)
    matched = coherent and (advancing or stamp == self.output_time) and error <= .01
    previous, self.packet = self.packet, None
    if coherent and advancing and motor is not None and math.isfinite(motor):
      self.packet = (stamp, output.steerOutputCan, motor)
    # Only the camera history can survive a short, fresh tracking error.
    # Never authorize a steering request using this looser comparison.
    self.fresh_return = coherent and advancing
    exact = motor_limit = False
    if coherent and self.older is not None and self.output_time is not None:
      # Require uninterrupted 100 Hz command and feedback streams. Never
      # infer a match from a repeated output or from similar torque alone.
      sent = output.steerOutputCan
      target = output.toadPilotHighTorqueTargetCan
      identified = (0. < now - stamp <= .015 and .005 <= stamp - self.output_time <= .015 and
                    .005 <= self.latest[0] - self.older[0] <= .015 and
                    self.REQUEST_AGE_S[0] <= now - self.older[0] <= self.REQUEST_AGE_S[1] and self.latest[0] < stamp and
                    round(self.older[1] * TOYOTA_STEER_COMMAND_SCALE) == target)
      exact = matched and identified and target == sent
      if identified and not exact and self.previous_exact and previous is not None and previous[0] == self.output_time:
        motor_limit = self._motor_limit(target, sent, previous, limits)
    if motor_limit:
      # The return is this request after a limit that can be recomputed.
      # It is verified feedback. The next step starts from what was sent.
      self.motor_checks += 1
      matched = exact = True
    else:
      self.motor_limited = False
    self.can_keep_observation = self.fresh_return and (error <= .03 or motor_limit)
    paired = matched and self.previous_matched
    # A persistent discrepancy still stops centering even if individual
    # commands arrive on time.
    if limited and paired:
      if self.lag_start is None:
        self.lag_start = now
    else:
      self.lag_start = None
    # The pending request is one control tick newer than the exact
    # return. The Camry can release up to 25 CAN units in that tick.
    # Only continue an existing midpoint correction on a same-sign
    # release, including a release all the way to zero. Require its
    # exact acknowledgement on the next tick. Never infer a zero
    # release by rounding an opposing request.
    missed = self.pending_release is not None and (not exact or self.older != self.pending_release)
    if missed:
      self.release_misses += 1
    self.pending_release = None
    aligned = False
    # A prepared step during lane tracking or the paced handoff is tied
    # to both publications. A normal rate limit alone cannot authorize a
    # continuation. Verify the preceding return and the next published step.
    predicted, self.expected_step = self.expected_step, None
    lane_miss = self.pending_lane is not None and (not exact or self.older != self.pending_lane)
    self.pending_lane = None
    if lane_miss:
      self.lane_misses += 1
      missed = True
    if limited and not missed and motor_limit:
      aligned = True
    elif (limited and not missed and exact and self.previous_exact
        and predicted is not None and self.older == predicted[0]
        and round(self.latest[1] * TOYOTA_STEER_COMMAND_SCALE) == predicted[1]):
      self.pending_lane = self.latest
      self.lane_checks += 1
      aligned = True
    elif limited and not missed and exact and self.previous_exact and self.lag_start is not None and 0. <= now - self.lag_start < .10:
      pending = round(self.latest[1] * TOYOTA_STEER_COMMAND_SCALE)
      if abs(self.latest[1] - output.steer) <= .01:
        aligned = True
      elif (self.midpoint_active and (pending * sent > 0 or self.latest[1] == 0.) and
            0 < abs(sent) - abs(pending) <= 25):
        aligned = True
        self.pending_release = self.latest
        self.release_checks += 1
    # A heartbeat may arrive after a new request has already started.
    # Record which check interrupted the ramp with the actual packet.
    self.checked_at = now
    self.target_can = round(output.toadPilotHighTorqueTargetCan) if coherent else None
    self.returned_can = round(output.steerOutputCan) if coherent else None
    self.blocked_by = None
    if missed:
      self.blocked_by = 'lane_step_miss' if lane_miss else 'release_miss'
    elif not coherent:
      self.blocked_by = 'invalid_return'
    elif not advancing:
      self.blocked_by = 'repeated_return'
    elif not matched:
      self.blocked_by = 'target_error'
    elif limited and not aligned:
      if not (exact and self.previous_exact):
        self.blocked_by = 'inexact_pair'
      elif self.lag_start is None or now - self.lag_start >= .10:
        self.blocked_by = 'sustained_limit'
      else:
        self.blocked_by = 'pending_step'
    self.midpoint_active = False
    self.previous_matched, self.previous_exact = matched, exact
    self.output_time = stamp
    return missed or not (advancing and matched) or (limited and not aligned), paired, aligned


class StrongLaneConfirmation:
  """Keep measured lane history separate from the steering command and ramp."""
  def __init__(self, capacity=16):
    self.samples = deque(maxlen=capacity)
    self.reset()

  def reset(self):
    self.frame = self.stamp = self.last = None
    self.samples.clear()
    self.last_dip = self.last_small_dip = None
    self.unmatched = self.matched_since = None

  @property
  def frames(self):
    return len(self.samples)

  def update(self, g, frame, stamp, now, allowed, paired, can_keep_observation, *, measure_bias=False, exact=False):
    # At a persistent offset, a probability just below .85 can still measure
    # the same stable lane. Never start or continue a command on that dip.
    measuring = measure_bias and g.stable_shape and g.confidence >= .80
    large = abs(g.lane_offset) >= .25 and abs(g.path_bias) >= .20
    if (not allowed or not (g.strong_corridor or measuring) or not .15 <= abs(g.lane_offset) <= .50
        or not .10 <= abs(g.path_bias) <= .50 or g.lane_offset*g.path_bias >= 0.
        or not 0. <= now-stamp <= .10 or (not paired and not can_keep_observation)
        or (self.last is not None and not 0. < now-self.last <= .10)):
      self.reset()
      return False
    self.last = now
    # A brief mismatch erases all command history in PathRecovery. Keep
    # only camera observations for up to 50 ms of fresh returns. Demand
    # another 100 ms of paired feedback before using those observations.
    if paired:
      self.unmatched = None
      if self.matched_since is None:
        self.matched_since = now
    else:
      self.matched_since = None
      if self.unmatched is None:
        self.unmatched = now
      elif now-self.unmatched >= .05-1e-6:
        self.reset()
        return False
    if self.frame != frame:
      if self.frame is None or frame != self.frame+1 or not .01 <= stamp-self.stamp <= .10:
        self.samples.clear()
        self.last_dip = self.last_small_dip = None
      # A single old measurement must not restart a whole camera window.
      # Retain only the uninterrupted suffix that still passes every check.
      # A jump or reversal from the last frame always empties the window.
      for index in range(len(self.samples)-1, -1, -1):
        _, offset, width = self.samples[index]
        if (abs(g.lane_offset-offset) > .08 + 1e-9 or abs(g.lane_offset) <= abs(offset)-.06
            or abs(g.lane_width-width) > .15 + 1e-9):
          for _ in range(index+1):
            self.samples.popleft()
          break
      if not g.strong_corridor:
        self.last_dip = frame
        if not large:
          self.last_small_dip = frame
      self.samples.append((stamp, g.lane_offset, g.lane_width))
      self.frame, self.stamp = frame, stamp
    # Keep the three-frame strong recheck and exact feedback. Smaller
    # offsets require the full 13-frame window after a confidence dip.
    if self.last_dip is not None and frame - self.last_dip < 8:
      if not large or (self.last_small_dip is not None and frame - self.last_small_dip < 8):
        if self.frames < PathRecovery.EARLY_FRAMES or stamp-self.samples[0][0] < PathRecovery.EARLY_SECONDS-1e-6:
          return False
      if frame - self.last_dip < 3 or not (measuring and exact and g.strong_corridor):
        return False
    return (self.frames >= 8 and stamp-self.samples[0][0] >= .35-1e-6 and paired and now-self.matched_since >= .10-1e-6)


def outside_bend_margin(g, curvature, speed):
  """Room to follow both measured boundaries on a moderate outside drift."""
  if not (g.strong_corridor and PathRecovery.MAX_BASE_CURVATURE < abs(curvature) <= .0025
          and 5. <= speed <= 35. and abs(curvature) * speed**2 <= 1.
          and .15 <= abs(g.lane_offset) <= .5 and g.lane_offset * curvature > 0.
          and g.path_bias * curvature < 0. and abs(g.path_bias) <= .5):
    return 0.
  ratios = [v / curvature for v in g.boundary_curvatures]
  if not all(1. < ratio <= 1.5 for ratio in ratios):
    return 0.
  return abs(curvature) * (min(ratios) - 1.)


class PersistentLaneBias:
  """Measure a sustained two-line bias independently of the steering ramp."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.last = self.frame = self.stamp = self.start = None
    self.frames = 0
    self.offset = self.width = 0.
    self.good_since = self.last_command_frame = None
    self.narrow = self.wide = 0.

  def update(self, g, frame, stamp, now, observe, close_return):
    # Save geometry only. The vehicle and predicted path have to remain
    # on the same side of the two-line midpoint for at least a second.
    if not (observe and g.valid and g.confidence >= .85 and 2.7 <= g.lane_width <= 3.6 and .15 <= abs(g.lane_offset) <= .50
            and .10 <= abs(g.path_bias) <= .50 and g.lane_offset*g.path_bias < 0.
            and 0. <= now-stamp <= .10):
      self.reset()
      return False
    if frame == self.frame and stamp != self.stamp:
      self.reset()
      return False
    if self.last is not None and not 0. < now-self.last <= .03:
      self.reset()
    self.last = now
    if not close_return:
      self.good_since = None
    elif self.good_since is None:
      self.good_since = now
    if frame != self.frame:
      if (self.frame is None or frame != self.frame+1 or not .01 <= stamp-self.stamp <= .10
          or abs(g.lane_offset-self.offset) > .08 or abs(g.lane_width-self.width) > .15):
        self.start = stamp
        self.frames = 0
        self.narrow = self.wide = g.lane_width
      self.narrow = min(self.narrow, g.lane_width)
      self.wide = max(self.wide, g.lane_width)
      if self.wide-self.narrow > .15:
        self.reset()
        return False
      self.offset, self.width = g.lane_offset, g.lane_width
      self.frame, self.stamp = frame, stamp
      self.frames += 1
    return (self.frames >= 21 and stamp-self.start >= PathRecovery.CONFIRM_SECONDS-1e-6
            and self.good_since is not None and now-self.good_since >= .10-1e-6)


def approaching_line(samples, g, frame, stamp, speed, observe):
  """Check for a growing offset in a stable lane over eight camera frames."""
  # The steady-offset check rejects a change of more than 8 cm across
  # its window. For drift, check for jumps between consecutive frames
  # and require both boundaries, heading and path to agree on motion.
  offset = abs(g.lane_offset)
  side = 1 if g.lane_offset > 0. else -1
  if not (observe and g.strong_corridor and 22. <= speed <= 35.
          and PathRecovery.DEAD_BAND_M < offset <= .50
          and offset + .05 <= -side*g.path_bias <= .50 and side*g.lane_slope*speed >= .10):
    samples.clear()
    return False
  if samples and frame != samples[-1][0]:
    prev, last, position, _ = samples[-1]
    if (frame != prev + 1 or not .01 <= stamp-last <= .10
        or not -.04 <= offset-side*position <= .08):
      samples.clear()
  if not samples or frame != samples[-1][0]:
    samples.append((frame, stamp, g.lane_offset, g.lane_width))
  # A few milliseconds of camera jitter can make eight consecutive
  # frames span less than 350 ms. Keep the last complete interval.
  while len(samples) > 8 and stamp-samples[1][1] >= .35-1e-6:
    samples.popleft()
  if len(samples) < 8 or stamp-samples[0][1] < .35-1e-6 or offset < .18:
    return False
  widths = [sample[3] for sample in samples]
  growth = offset - side*samples[0][2]
  # Subtract the contribution from width changes on either side.
  return (max(widths)-min(widths) <= .15 and growth >= PathRecovery.CENTER_TARGET_M
          and growth - .5*abs(g.lane_width-widths[0]) >= .03)


class MidpointResponses:
  """Observe the lane at the start, interruption and later control ticks. No steering state."""

  def __init__(self):
    # A new run can start at most once per tick. Keep only three seconds
    # of work, including when runs overlap or the clock stops advancing.
    self.one = deque(maxlen=128)
    self.three = deque(maxlen=256)
    # A single heartbeat can span several complete corrections.
    self.recent = deque(maxlen=8)
    self.current = self.previous = None
    self.driver = self.wide = self.gap = self.inactive = self.restricted = -math.inf

  def update(self, now, frame, stamp, geometry, valid, *, start, ended, runs, driver, wide, active, clearance, speed):
    if not start and self.current is None and not (self.one or self.three or self.recent):
      return []
    if not math.isfinite(now) or (self.previous is not None and now < self.previous):
      self.__init__()
      return []
    if not valid or (self.previous is not None and now-self.previous > .03):
      self.gap = now
    self.previous = now
    if driver:
      self.driver = now
    if wide:
      self.wide = now
    if not clearance:
      self.restricted = now
    if not active:
      self.inactive = now

    def measurement():
      # Line y values are in camera coordinates at x=0. The fitted offset
      # also includes the camera correction and the five-point lane fit.
      if not (valid and geometry.valid and geometry.near_lines is not None and 0. <= now-stamp <= .10):
        return None
      left, right = geometry.near_lines
      return dict(frame=frame, model_time=round(stamp, 6), left_m=round(geometry.lane_offset, 4),
                  speed_mps=round(speed, 3) if math.isfinite(speed) else None,
                  left_y_m=round(left, 4), right_y_m=round(right, 4), confidence=round(geometry.confidence, 4))

    if self.current is not None and ended is not None and ended['count'] == self.current['count']:
      self.current.update(end=measurement(), last=ended['last'], ticks=ended['ticks'], peak_mps2=ended['peak_mps2'],
                          reason=ended['reason'], blocked_by=ended.get('blocked_by'))
      self.current = None
    if start:
      self.current = dict(count=runs, start=round(now, 3), initial=measurement())
      self.one.append((now, self.current))

    for queue, seconds, key in ((self.one, 1., 'after_1s'), (self.three, 3., 'after_3s')):
      while queue and now-queue[0][0] >= seconds-1e-6:
        origin, result = queue.popleft()
        # Never substitute the next available lane for a missing reading.
        result[key] = dict(mono=round(now, 3), lane=measurement() if now-origin-seconds <= .03 else None,
                           later_runs=runs-result['count'], driver=self.driver > origin, wide=self.wide > origin,
                           inactive=self.inactive > origin, gap=self.gap > origin, clearance_lost=self.restricted > origin)
        if seconds == 1.:
          self.three.append((origin, result))
        else:
          self.recent.append(result)
          if self.current is result:
            self.current = None
    # The normal status heartbeat can repeat. Limit duplicate log volume.
    while self.recent and now-self.recent[0]['after_3s']['mono'] > 1.2:
      self.recent.popleft()
    return list(self.recent)


class ModelPathRecovery:
  """20 Hz geometry and persistent evidence, with a 100 Hz correction ramp."""
  def __init__(self, *, ordinary_corrections=True, partial_clearance=False):
    self.partial_clearance = partial_clearance
    self.ordinary_corrections = ordinary_corrections
    self.confidence_pct = 90
    self.recovery = PathRecovery()
    self.feedback = CamryCenteringFeedback()
    self.strong_lane = StrongLaneConfirmation()
    self.observed_lane = StrongLaneConfirmation(24)
    self.persistent_lane = PersistentLaneBias()
    self.corridor_history = PersistentLaneBias()
    self.sway_history = deque(maxlen=8)
    self.sway_step = False
    self.sway_limited_ticks = 0
    self.priority_step = False
    self.midpoint_step = False
    self.approach = deque(maxlen=12)
    self.approach_ticks = 0
    self.persistent_ticks = 0
    self.observation_pause = None
    self.clear_since = None
    self.observed_ticks = self.outside_ticks = 0
    self.strong_ticks = 0
    self.clearance = LineClearance()
    self.wide = WideLaneChoice()
    self.wide_target = 0.
    self.wide_ticks = 0
    self.lane_width = LaneWidth()
    self.boundary = self.line_check = None
    self.single_ticks = self.paired_ticks = 0
    self.run_start = self.run_stamp = None
    self.run_ticks = self.run_count = 0
    self.run_peak = self.run_offset = 0.
    self.last_run = None
    self.responses = MidpointResponses()
    self.reset_count = 0
    self.last_reset = None
    self.last_midpoint_loss = None
    self.frame = None
    self.bend_continuous = self.bend_recheck = self.inside_bend = False
    self.geometry = LaneGeometry()
    self.status = {}
    self.pause_start = self.tracking_gap_start = None
    self.parallel_pause = None
    self.traffic_command_frame = None
    self.midpoint_ticks = 0
    self.tracking_midpoint = False
    self.slow_release_ready = False
    self.line_rise = False
    self.line_rise_speed = None
    self.slow_release_ticks = 0
    self.city_ready = self.city_bend = self.paired_rise = False
    self.city_bend_ticks = 0
    self.city_rise_ticks = self.city_release_ticks = 0
    self.previous_stamp = None
    self.previous_width = None
    self.corridor_condition = 'unavailable'

  def update(self, model, *, speed, curvature, now, model_time, model_valid,
             enabled, active, override, blinker, limited=False, conditional=False, matched_output=False, clearance_allowed=False,
             confidence_pct=90, driver_time=None, driver_torque=0., traffic_centering=False, lane_first=False, midpoint_allowed=False):
    started = self.recovery.evidence_time
    previous_midpoint = self.recovery.midpoint
    previous_direction = self.recovery.evidence_direction
    prior_frame_time = self.previous_stamp
    prior_check = self.recovery.midpoint_check
    active_input = active
    reset_reason = None
    if traffic_centering:
      clearance_allowed = False
    pct = confidence_percent(confidence_pct) if conditional else 90
    if pct != self.confidence_pct:
      # Never carry a trim or a learned width across different acceptance rules.
      # Preserve the separate steering feedback history and diagnostic counters.
      reset_reason = "confidence_setting"
      self.confidence_pct = pct
      self.recovery = PathRecovery(pct)
      self.approach.clear()
      self.sway_history.clear()
      self.strong_lane.reset()
      self.observed_lane.reset()
      self.persistent_lane.reset()
      self.corridor_history.reset()
      self.observation_pause = None
      self.clear_since = None
      self.wide = WideLaneChoice()
      self.wide_target = 0.
      self.clearance.reset()
      self.lane_width = LaneWidth()
      self.frame = self.previous_stamp = self.previous_width = None
      self.pause_start = self.tracking_gap_start = None
    try:
      frame = int(model.frameId)
      lane_change = str(model.meta.laneChangeState) != 'off'
      turning = str(model.meta.turnDirection) != 'none'
    except (AttributeError, TypeError, ValueError):
      frame, lane_change, turning = -1, True, True
    fresh = (model_valid and math.isfinite(now) and math.isfinite(model_time)
             and 0 <= now-model_time <= .2 and frame >= 0
             and (driver_time is None or 0. <= now-driver_time <= .05))
    if not enabled or not fresh:
      self.frame = None
      self.bend_continuous = self.bend_recheck = self.inside_bend = False
      self.geometry = LaneGeometry()
      self.boundary = self.line_check = None
      self.previous_stamp = self.previous_width = None
      self.corridor_condition = 'unavailable'
    elif frame != self.frame:
      previous = self.geometry
      self.geometry = lane_geometry(model, speed, confidence_floor=self.recovery.confidence_floor)
      # A dip below 85% can still meet the configured one-second check.
      # Only keep that check across one camera frame bracketed by strong
      # observations of the same inside bend. Never carry a steering trim.
      g = self.geometry
      if traffic_centering and self.previous_stamp is not None and (
          not .01 <= model_time - self.previous_stamp <= .10 or abs(g.lane_offset - previous.lane_offset) > .08):
        reset_reason = 'traffic_discontinuity'
        self.recovery.reset()
      bend = (conditional and active and clearance_allowed and driver_time is not None and not limited
              and matched_output and abs(curvature) > PathRecovery.MAX_BASE_CURVATURE
              and PathRecovery.turn_allowed(curvature, speed, g.lane_offset, g.lane_curvature))
      adjacent = (self.frame is not None and frame == self.frame + 1 and self.previous_stamp is not None
                  and .01 <= model_time - self.previous_stamp <= .10 and previous.stable_shape and g.stable_shape
                  and g.lane_offset * previous.lane_offset > 0. and abs(g.lane_offset - previous.lane_offset) <= .08
                  and abs(g.lane_width - previous.lane_width) <= .15)
      if self.bend_recheck and not (adjacent and bend and g.strong_corridor):
        reset_reason = "bend_recheck"
        self.recovery.reset()
      self.bend_continuous = adjacent and self.inside_bend
      self.inside_bend = bend and g.strong_corridor
      self.bend_recheck = False
      if clearance_allowed and active and not (override or blinker or turning or lane_change):
        # A path exactly on the midpoint supplies no signed correction
        # evidence but the two measured boundaries still give a width.
        measured = g.condition == 'consistent' or (g.condition == 'path_crossing' and g.path_centered)
        self.lane_width.update(model_time, g.lane_width if measured else None)
      else:
        self.lane_width = LaneWidth()
      self.boundary = self.line_check = None
      self.corridor_condition = self.geometry.condition
      if conditional and self.geometry.condition == 'weak_lines':
        verified = self.lane_width.verified_at
        reference = self.lane_width.width if verified is not None and 0. <= model_time - verified <= 10. else None
        widening = apparent_widening(model, reference)
        if widening and not (clearance_allowed and matched_output):
          self.line_check = 'changing_width'
        elif clearance_allowed:
          # A wider span can only regain away-from-paint clearance after
          # independent checks of width, opposite edge and stable gap.
          width = max(TYPICAL_WIDTH_M, self.lane_width.width) if widening else self.lane_width.width
          self.boundary, self.line_check = check_boundary(
            model, speed, .04, width, confidence_floor=self.recovery.confidence_floor, require_wide=widening,
            allow_partial=self.partial_clearance)
        if self.line_check == 'changing_width':
          self.corridor_condition = 'changing_width'
      if self.previous_stamp is not None and not 0. < model_time-self.previous_stamp <= .15:
        self.corridor_condition = 'frame_gap'
      elif self.previous_width is not None and self.geometry.valid and abs(self.geometry.lane_width-self.previous_width) > .25:
        self.corridor_condition = 'width_jump'
      self.previous_stamp = model_time
      self.previous_width = self.geometry.lane_width if self.geometry.valid else None
      self.frame = frame
    elif conditional and model_time != self.previous_stamp:
      # Re-publishing a frame with a different timestamp cannot renew its evidence.
      self.corridor_condition = 'repeated_frame'
    geometry = self.geometry
    # Keep the ordinary midpoint independent of side clearance. A
    # single marking, opening, wide reference or maneuver never qualifies.
    ordinary_pair = (midpoint_allowed and not clearance_allowed and not traffic_centering
                     and 5. <= speed <= 35. and geometry.wide is None and geometry.confidence >= .90
                     and geometry.clear_midpoint and self.corridor_condition == 'consistent'
                     and not (self.wide.opened or self.wide.selected))
    # A confirmed low-speed drift can continue only on fresh paired
    # feedback and an uninterrupted sequence of the same two boundaries.
    history_samples = self.recovery.midpoint_samples
    slow_drift = (geometry.slow_drift and self.recovery.midpoint and self.recovery.confirmed
                  and clearance_allowed and not (traffic_centering or limited or geometry.wide) and self.wide.opened is None
                  and 5. <= speed < 12. and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE
                  and self.corridor_condition == 'consistent' and matched_output and self.feedback.previous_exact
                  and self.feedback.fresh_return and len(history_samples) >= 8 and 0. <= now-model_time <= .075
                  and self.recovery.previous_frame is not None and 0 <= frame-self.recovery.previous_frame <= 1
                  and 0. <= model_time-history_samples[-1][0] <= .10
                  and abs(geometry.lane_offset-history_samples[-1][1]) <= .05
                  and all(row[3] >= .95 and abs(row[2]-geometry.lane_width) <= .10
                          and row[1]*geometry.lane_offset > 0. for row in list(history_samples)[-8:]))
    midpoint = (self.ordinary_corrections and lane_first and conditional and enabled and active and fresh and driver_time is not None
                and (clearance_allowed or traffic_centering or ordinary_pair) and 2. <= speed <= 35.
                and not (override or blinker or lane_change or turning or self.wide.side or self.wide.direction or self.wide_target)
                and (geometry.clear_midpoint or slow_drift) and not (geometry.wide and geometry.wide.opening)
                and self.corridor_condition in ('consistent', 'path_crossing') and 0. <= now-model_time <= .10
                and PathRecovery.turn_allowed(curvature, speed, geometry.lane_offset, geometry.lane_curvature))
    if midpoint and (abs(curvature) > PathRecovery.MAX_BASE_CURVATURE or abs(curvature)*speed**2 > .50):
      midpoint = (geometry.confidence >= .90 and geometry.lane_offset*curvature < 0. and abs(curvature)*speed**2 <= 1.5 and
                  all(.5 <= k/curvature <= 2. for k in geometry.boundary_curvatures))
    # Require an initial 15 cm offset in slow traffic. Once confirmed,
    # keep using the normal release band while the same lane converges.
    # Never use the lower probability band for a single line or side.
    if traffic_centering:
      converging = (midpoint and self.recovery.midpoint and self.recovery.confirmed and self.recovery.traffic_centering
                    and geometry.lane_offset*self.recovery.evidence_direction > PathRecovery.CENTER_TARGET_M)
      active = (active and conditional and 2. <= speed < 5. and fresh and driver_time is not None and
                geometry.wide is None and (abs(geometry.lane_offset) >= .15 or converging) and
                (midpoint or (geometry.confidence >= .90 and geometry.strong_corridor and
                              self.corridor_condition == 'consistent' and abs(geometry.path_bias) >= .10)) and
                self.feedback.fresh_return and self.feedback.can_keep_observation and 0. <= now-model_time <= .10)
    # Navigation is a veto only. A reported junction cannot acquire or inherit a side.
    condition = 'consistent' if midpoint else self.corridor_condition
    if not enabled:
      condition = 'disabled'
    elif not fresh:
      condition = 'stale'
    elif override:
      condition = 'driver'
    elif not active or limited:
      condition = 'inactive' if not active else 'limited'
    elif blinker or lane_change or turning:
      condition = 'maneuver'
    # The one-second check can keep measuring a clear lane through the
    # same brief tracking error as the eight-frame check. No command
    # survives a pause. Longer gaps and invalid returns reset the clock.
    turn_allowed = PathRecovery.turn_allowed(curvature, speed, geometry.lane_offset, geometry.lane_curvature)
    margin = (outside_bend_margin(geometry, curvature, speed)
              if conditional and enabled and active and clearance_allowed and fresh and driver_time is not None
              and not (self.wide.side or self.wide.direction or self.wide_target or blinker or lane_change or turning or override)
              and matched_output and not limited else 0.)
    turn_allowed |= margin > 0.
    bend_measurement = (self.bend_continuous and abs(curvature) > PathRecovery.MAX_BASE_CURVATURE
                        and self.recovery.evidence_time is not None and not geometry.strong_corridor)
    # Keep only the one-second midpoint measurement through a brief
    # steering mismatch in a parallel lane. A 3.7 m lane can provide a
    # midpoint without being wide enough for a side selection.
    parallel = (started is not None and geometry.parallel_lane and self.feedback.fresh_return and self.wide.opened is None
                and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE)
    tracking_gap = (conditional and not matched_output and self.feedback.can_keep_observation
                    and (midpoint or geometry.strong_corridor or bend_measurement or parallel) and driver_time is not None
                    and not self.wide.side and not self.wide.direction and not self.wide_target
                    and turn_allowed and (((clearance_allowed or (ordinary_pair and midpoint)) and speed >= 5.) or (traffic_centering and active)))
    # A matched return while limited can precede an unpaired one.
    # Count only consecutive unpaired time against 50 ms, and keep a
    # separate 100 ms ceiling on the whole uninterrupted pause.
    if (conditional and active and (midpoint or self.corridor_condition == 'consistent')
        and ((limited and matched_output) or tracking_gap)):
      if self.pause_start is None:
        self.pause_start = now
      if not tracking_gap:
        self.tracking_gap_start = None
      elif self.tracking_gap_start is None:
        self.tracking_gap_start = now
    else:
      self.pause_start = self.tracking_gap_start = None
    paused = (self.pause_start is not None and 0. <= now-self.pause_start < .10-1e-6
              and (self.tracking_gap_start is None or 0. <= now-self.tracking_gap_start < .05-1e-6))
    if started is None or not fresh or reset_reason:
      self.parallel_pause = None
    if tracking_gap and paused and parallel:
      self.parallel_pause = now
    if self.parallel_pause is not None:
      # Keep the original 50 ms unpaired and 100 ms pause deadlines.
      # A renewed pair may only restart the ordinary one-second ramp
      # after 100 ms of paired feedback and an exact fresh return.
      if not (clearance_allowed and self.feedback.can_keep_observation and driver_time is not None
              and not (self.wide.side or self.wide.direction or self.wide_target or (geometry.wide and geometry.wide.opening))
              and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE):
        self.recovery.reset()
        self.parallel_pause = None
      elif not matched_output:
        if not (tracking_gap and paused):
          self.recovery.reset()
          self.parallel_pause = None
      elif not limited:
        if now-self.parallel_pause >= .10-1e-6 and self.feedback.previous_exact:
          self.parallel_pause = None
        else:
          paused = True
    if tracking_gap and paused and bend_measurement:
      self.bend_recheck = True
    allowed = (conditional and enabled and fresh and active and clearance_allowed and matched_output
               and (not limited or paused) and not (blinker or lane_change or turning)
               and (self.corridor_condition == 'consistent' or
                    (self.corridor_condition == 'path_crossing' and geometry.wide is not None
                     and max(map(abs, geometry.wide.biases)) <= .03))
               and 5. <= speed <= 35. and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE)
    minimum_gap = max(TYPICAL_WIDTH_M, self.lane_width.width) * .5
    observe_width = (conditional and enabled and fresh and active and clearance_allowed
                     and not (override or blinker or lane_change or turning))
    # A brief simultaneous probability dip can finish a gesture in an
    # existing wide-lane offer. This second fit is for gesture timing only.
    # Never give it to clearance, centering, or the steering reference.
    offer = geometry
    weak_pair = False
    if (geometry.condition == 'weak_lines' and self.wide.opened is not None and not (self.wide.ready and self.wide.selected)
        and self.wide.last_wide is not None and 0. <= now-self.wide.last_wide <= .60
        and lane_first and conditional and enabled and fresh and active and clearance_allowed
        and 5. <= speed < 15. and matched_output and not limited and not (blinker or lane_change or turning)
        and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE):
      try:
        both = all(.40 <= model.laneLineProbs[i] < self.recovery.confidence_floor
                   and 0. <= model.laneLineStds[i] <= .18 for i in (1, 2))
      except (AttributeError, IndexError, TypeError, ValueError):
        both = False
      if both:
        candidate = lane_geometry(model, speed, confidence_floor=.40)
        if (candidate.valid and candidate.wide is not None and not candidate.wide.opening
            and 4.05 <= candidate.min_width_m <= candidate.max_width_m <= 4.2
            and candidate.max_width_m-candidate.min_width_m <= .10
            and (candidate.condition == 'consistent' or candidate.path_centered)):
          offer, weak_pair = candidate, True
    self.wide.update(offer, frame, model_time, now, driver_time, driver_torque, override, allowed or weak_pair, minimum_gap,
                     observe_width=observe_width, weak_pair=weak_pair)
    choosing = bool(self.wide.direction) or (self.wide.selected_at is not None and model_time <= self.wide.selected_at)
    if choosing:
      condition = 'driver'
    # A tug selects a reference inside two markings. Only use it on a
    # stable parallel section. A changing or conflicting path gets no trim.
    target, bias = 0., geometry.path_bias
    consistent = self.corridor_condition == 'consistent'
    if self.wide.ready and self.wide.side and not (override or choosing):
      target, bias, consistent = self.wide.reference(geometry)
      if abs(geometry.lane_offset-target) > .50 or abs(bias) > .50:
        # A distant reference cannot extend the ordinary correction range.
        target, bias, consistent = 0., geometry.path_bias, self.corridor_condition == 'consistent'
      if not limited:
        condition = 'consistent' if consistent else 'path_crossing'
    elif conditional and geometry.wide is not None and geometry.wide.opening:
      consistent = False
      if condition == 'consistent':
        condition = 'changing_width'
    if bool(target) != bool(self.wide_target) or target*self.wide_target < 0.:
      reset_reason = "reference_change"
      self.recovery.reset()
    self.wide_target = target
    strong_allowed = (conditional and enabled and active and fresh and clearance_allowed and consistent
                      and not (override or choosing or blinker or lane_change or turning or target)
                      and 5. <= speed <= 35. and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE
                      and driver_time is not None
                      and (not limited or paused))
    measure_bias = (self.feedback.fresh_return and self.feedback.can_keep_observation and matched_output
                    and not (self.wide.side or self.wide.direction or geometry.wide))
    strong_confirmed = self.strong_lane.update(geometry, frame, model_time, now, strong_allowed,
                                             matched_output, self.feedback.can_keep_observation,
                                             measure_bias=measure_bias, exact=self.feedback.previous_exact and not limited)
    # A blind spot or a fork can clear while a measured two-line bias
    # persists. No command or early confirmation is carried through it.
    # Keep only a full second of strictly consistent camera observations.
    # Recheck clearance, timing and paired feedback on fresh frames before
    # using the ordinary correction ramp. This history never selects a side.
    if not limited:
      self.observation_pause = None
    elif self.observation_pause is None:
      self.observation_pause = now
    observe = (conditional and enabled and fresh and active and consistent and driver_time is not None
               and not (override or choosing or blinker or lane_change or turning or target or self.wide.side)
               and 5. <= speed <= 35. and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE
               and self.feedback.can_keep_observation and (matched_output or limited)
               and (self.observation_pause is None or 0. <= now-self.observation_pause < .10-1e-6))
    seen = self.observed_lane.update(geometry, frame, model_time, now, observe,
                                     matched_output, self.feedback.can_keep_observation)
    if not (observe and clearance_allowed and matched_output and geometry.strong_corridor):
      self.clear_since = None
    elif self.clear_since is None:
      self.clear_since = model_time
    rechecked = (seen and strong_allowed and not limited and matched_output and self.clear_since is not None
                 and model_time - self.clear_since >= .10-1e-6 and self.observed_lane.frames >= 21
                 and model_time - self.observed_lane.samples[0][0] >= PathRecovery.CONFIRM_SECONDS-1e-6)
    # The shorter early-response window requires almost constant position.
    # Keep measuring a slowly growing offset while fresh returns are
    # rate-limited. No command survives a pause. Before using the history
    # require 100 ms of close returns and a new exact timed request match.
    history = self.persistent_lane
    observe_bias = (conditional and enabled and active and fresh and consistent
                    and not (override or choosing or blinker or lane_change or turning or target or self.wide.side or geometry.wide)
                    and driver_time is not None and 5. <= speed <= 35. and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE
                    and self.feedback.fresh_return)
    persistent = history.update(geometry, frame, model_time, now, observe_bias and clearance_allowed, self.feedback.can_keep_observation)
    # A slow drift can move more than 8 cm over a second without a jump
    # between frames. Track it only in a continuous strong, ordinary lane.
    # Clearance and paired returns must be re-established for 100 ms.
    corridor = self.corridor_history.update(geometry, frame, model_time, now, observe_bias and geometry.strong_corridor,
                                            clearance_allowed and matched_output and not limited and self.feedback.can_keep_observation)
    # Steering returns arrive at 100 Hz. If the first tick of a confirmed
    # model frame was limited, use a later exact match in that same frame.
    # Never start a second ramp in a frame that already issued a request.
    verified = (strong_allowed and not limited and matched_output and geometry.strong_corridor
                and 0. <= now-model_time <= .05 and self.feedback.previous_exact and self.feedback.fresh_return
                and not (self.wide.side or self.wide.direction or geometry.wide)
                and (history.last_command_frame != frame or self.recovery.confirmed))
    drift_ready = (corridor and self.clear_since is not None and model_time-self.clear_since >= .10-1e-6
                   and abs(geometry.path_bias) >= .15)
    # Only measurements can span a brief, close tracking error. Start the
    # ordinary ramp on a fresh exact return after 100 ms of clear pairs.
    approaching = approaching_line(self.approach, geometry, frame, model_time, speed,
                                  observe_bias and clearance_allowed and self.feedback.can_keep_observation
                                  and (not limited or paused) and 0. <= now-model_time <= .10)
    approach_ready = (approaching and verified and self.clear_since is not None
                      and model_time-self.clear_since >= .10-1e-6)
    persistent_ready = (persistent or drift_ready or approach_ready) and verified
    traffic_verified = (traffic_centering and active and not limited and matched_output and self.feedback.previous_exact
                        and 0. <= now-model_time <= .05 and self.traffic_command_frame != frame)
    # On a bend only unwind an inside offset supported independently
    # by both boundaries. Do not accelerate a request into the turn.
    highway_bias = False
    if (conditional and active and enabled and fresh and clearance_allowed and driver_time is not None and
        consistent and geometry.strong_corridor and geometry.confidence >= .95 and
        22. <= speed <= 35. and not (limited or target or choosing or self.wide.side or geometry.wide) and
        matched_output and self.feedback.previous_exact and self.feedback.fresh_return and
        0. <= now-model_time <= .05 and self.recovery.evidence_time is not None):
      duration = model_time-self.recovery.evidence_time
      lateral = abs(curvature) * speed**2
      if lateral <= .50:
        highway_bias = verified and duration >= .65
      elif lateral <= 1.5 and curvature * geometry.lane_offset < 0. and duration >= PathRecovery.CONFIRM_SECONDS:
        highway_bias = all(.5 <= k/curvature <= 2. for k in geometry.boundary_curvatures)
    midpoint = midpoint and not (target or choosing or self.wide.side or self.wide.direction)
    if midpoint:
      consistent = True
      verified = (matched_output and not limited and self.feedback.previous_exact and self.feedback.fresh_return
                  and 0. <= now-model_time <= .05
                  and (self.recovery.confirmed or (self.traffic_command_frame if traffic_centering else history.last_command_frame) != frame))
      active = active and self.feedback.can_keep_observation and (matched_output or paused)
    trim, state = self.recovery.update(Observation(
      now=now, model_time=model_time, frame=frame, speed=speed, curvature=curvature,
      lane_offset=geometry.lane_offset-target, path_bias=bias, wide_target_left_m=target,
      lane_width=geometry.lane_width, confidence=geometry.confidence, outside_margin=margin if not target else 0.,
      geometry_valid=geometry.valid and fresh and enabled and (not conditional or consistent),
      # An independent midpoint controller needs the lane evidence, side
      # choice and single-line clearance, but no competing ordinary trim.
      active=active and (self.ordinary_corrections or bool(target)) and (not (limited or tracking_gap) or paused),
      override=override or choosing, evidence_only=paused,
      track_lane=conditional and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE,
      highway_bias=highway_bias, midpoint=midpoint, slow_drift=slow_drift and not margin,
      path_consistent=self.corridor_condition == 'consistent',
      traffic_centering=traffic_centering, early_allowed=(traffic_centering or clearance_allowed) and matched_output,
      measured_midpoint=(geometry.strong_corridor and self.feedback.fresh_return and
                         (persistent or (strong_confirmed and geometry.confidence >= .90
                                         and (self.strong_lane.last_dip is None or frame-self.strong_lane.last_dip >= 8)))),
      strong_confirmed=strong_confirmed or rechecked or persistent_ready,
      verified_frame=verified if midpoint else ((verified and (strong_confirmed or persistent_ready)) or traffic_verified),
      keep_early_measurement=(strong_allowed or traffic_centering) and tracking_gap and paused,
      lane_change=lane_change or turning, blinker=blinker, lane_slope=geometry.lane_slope,
      lane_curvature=geometry.lane_curvature,
      verified_corridor=(midpoint and clearance_allowed and not (limited or paused or geometry.wide or margin)
                         and matched_output and self.feedback.previous_exact and self.feedback.fresh_return
                         and self.feedback.checked_at == now and 0. <= now - driver_time <= .03
                         and geometry.min_width_m is not None and geometry.max_width_m is not None
                         and 2.7 <= geometry.min_width_m <= geometry.max_width_m <= 3.6
                         and max(map(abs, geometry.boundary_curvatures)) <= PathRecovery.MAX_BASE_CURVATURE),
      forward_midpoint=geometry.forward_midpoint if midpoint and not geometry.wide else None))
    if self.recovery.confirmed:
      if traffic_centering:
        self.traffic_command_frame = frame
      else:
        history.last_command_frame = frame
    # Mutually exclusive. A single marking never supplies a lane midpoint
    # or inherits confirmation or command history from two-line centering.
    wide_clearance = self.boundary is not None and self.boundary.wide_span is not None
    single = (conditional and clearance_allowed and condition == 'weak_lines' and self.boundary is not None
              and (not wide_clearance or matched_output) and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE)
    if single and self.boundary.partial:
      single = (matched_output and lane_first and self.feedback.fresh_return and self.feedback.previous_exact
                and not (self.wide.side or self.wide.direction or self.wide.opened is not None)
                and abs(curvature)*speed**2 <= .10)
    gap_trim, gap_state = self.clearance.update(self.boundary, now, model_time, frame, speed, single)
    if single:
      trim, state = gap_trim, gap_state
      condition = 'left_line' if self.boundary.direction > 0 else 'right_line'
    # The status heartbeat is slower than the control loop. Keep cumulative
    # request counts so a short intervention isn't lost between snapshots.
    if trim:
      if single:
        self.single_ticks += 1
      else:
        self.paired_ticks += 1
        if midpoint and not self.recovery.path_fallback:
          self.midpoint_ticks += 1
        if approach_ready:
          self.approach_ticks += 1
        if margin > 0.:
          self.outside_ticks += 1
        if (persistent_ready and not (strong_confirmed or rechecked)
            and model_time-self.recovery.evidence_time < PathRecovery.CONFIRM_SECONDS):
          self.persistent_ticks += 1
        if rechecked and not strong_confirmed and model_time-self.recovery.evidence_time < PathRecovery.CONFIRM_SECONDS:
          self.observed_ticks += 1
        if strong_confirmed and model_time-self.recovery.evidence_time < PathRecovery.EARLY_SECONDS:
          self.strong_ticks += 1
        if target:
          self.wide_ticks += 1
    gate = self.recovery.gate
    if single:
      gate = None
    elif gate == 'geometry':
      gate = self.corridor_condition if fresh and enabled else condition
    elif gate == 'inactive' and active:
      gate = 'feedback_timeout' if self.pause_start is not None else 'steering_feedback'
    elif state == 'paused':
      gate = 'unpaired_feedback' if tracking_gap else 'limited_feedback'
    # The status heartbeat can miss a complete reset and restart. Preserve
    # the last timer loss even if the next sample already says confirming.
    reference_changed = (started is not None and self.recovery.evidence_time is not None and
                         previous_direction == self.recovery.evidence_direction and previous_midpoint != self.recovery.midpoint)
    if reference_changed and not reset_reason:
      reset_reason = 'midpoint_entry' if self.recovery.midpoint else 'midpoint_exit'
    if started is not None and started != self.recovery.evidence_time:
      self.reset_count += 1
      elapsed = max(0., prior_frame_time - started) if prior_frame_time is not None else None
      reason = reset_reason or gate or ('direction_change' if self.recovery.evidence_time is not None else state)
      self.last_reset = dict(count=self.reset_count, reason=reason, mono=round(now, 3) if math.isfinite(now) else None,
                             measured_s=round(elapsed, 3) if elapsed is not None and math.isfinite(elapsed) else None,
                             paired=bool(matched_output), limited=bool(limited))
    # The heartbeat is slower than the camera. Capture a lost measurement
    # before a new reference or the next sample overwrites the evidence.
    check = self.recovery.midpoint_check
    if prior_check and prior_check['frames']:
      if check is None:
        loss = reset_reason or gate or state
        if loss == 'inactive' and active_input and midpoint:
          loss = self.feedback.blocked_by if self.feedback.checked_at == now else None
          loss = loss or 'steering_feedback'
        elif loss == 'centered_or_recovering':
          loss = None
      elif check['loss']:
        loss = check['loss']
      elif (prior_check['need_frames'] < check['need_frames'] and
            check['check'] in ('frame_count', 'frame_span')):
        loss = 'longer_window'
      else:
        loss = None
      if loss:
        self.last_midpoint_loss = dict(
          reason=loss, frame=frame, mono=round(now, 3) if math.isfinite(now) else None,
          before=prior_check['frames'], after=check['frames'] if check else 0,
          need_before=prior_check['need_frames'], need_after=check['need_frames'] if check else None,
          prior_confidence=prior_check['confidence'], confidence=round(geometry.confidence, 5) if geometry.valid else None,
          width_m=round(geometry.lane_width, 5) if geometry.valid else None,
          min_width_m=round(geometry.min_width_m, 5) if geometry.min_width_m is not None else None,
          max_width_m=round(geometry.max_width_m, 5) if geometry.max_width_m is not None else None)
        if check and 'prior_width_m' in check:
          self.last_midpoint_loss.update({k: check[k] for k in ('prior_width_m', 'tolerance_m', 'recent_frames')})
    # A feedback pause can drop all trim without clearing lane evidence.
    # Report each completed ordinary two-line request independently of
    # evidence resets. Keep only the latest record between heartbeats.
    ordinary = bool(trim) and not (single or target) and math.isfinite(now)
    gap = self.run_stamp is not None and not 0. < now - self.run_stamp <= .03
    if self.run_start is not None and (not ordinary or gap or trim * self.run_peak < 0.):
      self.run_count += 1
      reason = 'timing' if gap else 'reference_change' if single or target else 'direction_change' if ordinary else gate or reset_reason or state
      self.last_run = dict(count=self.run_count, start=round(self.run_start, 3), last=round(self.run_stamp, 3),
                           ticks=self.run_ticks, peak_mps2=round(self.run_peak, 5), start_left_m=round(self.run_offset, 3),
                           reason=reason, paired=bool(matched_output), limited=bool(limited),
                           release_checks=self.feedback.release_checks, release_misses=self.feedback.release_misses)
      if check is not None:
        self.last_run['midpoint_check'] = check
      # Save the last decision before the next control tick replaces
      # the pending request. Never combine it with an old return.
      if self.feedback.checked_at == now:
        pending = self.feedback.latest
        self.last_run.update(blocked_by=self.feedback.blocked_by,
                             pending_can=round(pending[1] * TOYOTA_STEER_COMMAND_SCALE) if pending else None,
                             pending_raw_can=round(pending[1] * TOYOTA_STEER_COMMAND_SCALE, 4) if pending else None,
                             target_can=self.feedback.target_can, returned_can=self.feedback.returned_can,
                             frame=frame, model_time=round(model_time, 6) if fresh else None,
                             lane_slope=round(geometry.lane_slope, 6) if fresh and geometry.valid else None,
                             end_left_m=round(geometry.lane_offset, 3) if fresh and geometry.valid else None)
      self.run_start = self.run_stamp = None
      self.run_ticks = 0
      self.run_peak = 0.
    if ordinary:
      if self.run_start is None:
        self.run_start, self.run_offset = now, geometry.lane_offset
      self.run_stamp = now
      self.run_ticks += 1
      acceleration = trim * speed**2
      if abs(acceleration) > abs(self.run_peak):
        self.run_peak = acceleration

    responses = self.responses.update(
      now, frame, model_time, geometry, fresh and enabled and self.corridor_condition in ('consistent', 'path_crossing'),
      start=ordinary and self.run_ticks == 1 and midpoint and not self.recovery.path_fallback,
      ended=self.last_run, runs=self.run_count + int(ordinary), driver=override or choosing,
      wide=bool(target or self.wide.side), active=active_input, clearance=clearance_allowed or traffic_centering or (ordinary_pair and midpoint), speed=speed)

    if check is not None and ordinary_pair and midpoint:
      check['side_warning'] = True
    self.status = {'centering_responses': responses,
                   'centering_last_run': self.last_run, 'centering_run_ticks': self.run_ticks,
                   'path_recovery_gate': gate, 'centering_last_reset': self.last_reset,
                   'centering_reference': 'line' if single else 'wide' if target else 'midpoint' if midpoint and not self.recovery.path_fallback else 'model',
                   'midpoint_ticks': self.midpoint_ticks,
                   'centering_evidence_frames': len(self.recovery.midpoint_samples) if midpoint else self.recovery.early_frames,
                   'centering_midpoint_check': check, 'centering_last_midpoint_loss': self.last_midpoint_loss,
                   'path_recovery_version': PathRecovery.VERSION,
                   'lane_confidence_pct': self.confidence_pct, 'visible_line_check': self.line_check,
                   'wide_lane_last_end': self.wide.last_end, 'wide_lane_cue': self.wide.cue, 'wide_lane_ready': self.wide.cue is not None,
                   'wide_lane_prompt_only': self.wide.prompt_only,
                   'wide_lane_blocked_by': self.wide.blocked_by, 'wide_lane_frames': len(self.wide.frames),
                   'wide_lane_baseline_frames': len(self.wide.ordinary), 'wide_lane_baseline_cleared_mono': self.wide.cleared_at,
                   'wide_lane_baseline_m': self.wide.ordinary_width if self.wide.ordinary_stamp is not None else None,
                   'wide_lane_baseline_age_s': model_time-self.wide.ordinary_stamp if self.wide.ordinary_stamp is not None else None,
                   'wide_lane_min_width_m': geometry.wide.min_width if geometry.wide else None,
                   'wide_lane_max_width_m': geometry.wide.max_width if geometry.wide else None,
                   'wide_lane_request_ticks': self.wide_ticks,
                   'wide_lane_opening': bool(geometry.wide and geometry.wide.opening),
                   'wide_lane_side': {1: 'left', -1: 'right'}.get(self.wide.side),
                   'wide_lane_source': 'tug' if self.wide.selected else None,
                   'wide_lane_target_left_m': target, 'wide_lane_min_gap_m': self.wide.minimum_gap if target else None,
                   'centering_approach_ticks': self.approach_ticks,
                   'persistent_lane_ticks': self.persistent_ticks, 'persistent_lane_frames': self.persistent_lane.frames,
                   'outside_bend_ticks': self.outside_ticks, 'outside_bend_margin': margin,
                   'strong_lane_early_ticks': self.strong_ticks, 'retained_lane_ticks': self.observed_ticks,
                   'one_line_request_ticks': self.single_ticks, 'two_line_request_ticks': self.paired_ticks,
                   'visible_line_target_m': (self.boundary.distance + self.boundary.error if single and self.boundary.partial else
                                             (minimum_gap if wide_clearance else self.lane_width.width * .5) if single else None),
                   'visible_line_gap_m': self.boundary.distance - HALF_BODY_M if single else None,
                   'conditional_centering': bool(conditional), 'centering_condition': condition,
                   'strong_lane_frames': self.strong_lane.frames, 'centering_paired': bool(matched_output),
                   'path_recovery_confirmed': bool(gap_trim) if single else self.recovery.confirmed,
                   'path_recovery_enabled': bool(enabled), 'path_recovery_state': state,
                   'path_recovery_active': bool(trim), 'path_recovery_curvature_delta': trim,
                   'path_recovery_lane_offset_m': geometry.lane_offset if geometry.valid else None,
                   'path_recovery_path_bias_m': geometry.path_bias if geometry.valid else None}
    # Smooth only the model component of an ordinary two-line request.
    # Avoid switching the filter on and off with each dip in paint
    # confidence. This history cannot authorize a centering request.
    # Leave headroom for the entire ramp before smoothing into a turn.
    # Otherwise the growing trim can itself switch the filter off.
    steady_limit = .5 if speed >= 22. else .25
    room = curvature*geometry.lane_offset <= 0. or abs(curvature)*speed**2 + PathRecovery.MAX_LAT_ACCEL <= steady_limit
    # Keep the model smoothing confidence separate from lane eligibility.
    floor = .85 if 12. <= speed < 22. and abs(curvature)*speed**2 <= .12 and abs(curvature) <= .00065 else .90
    samples = self.recovery.midpoint_samples
    self.tracking_midpoint = (midpoint and active and speed >= 12. and room
                              and not (limited or paused or geometry.wide or self.recovery.path_fallback)
                              and matched_output and self.feedback.fresh_return and self.corridor_condition == 'consistent'
                              and len(samples) >= 8 and model_time-samples[-8][0] >= .30
                              and all(samples[-i][3] >= floor for i in range(1, 9)))
    self.feedback.midpoint_active = bool(midpoint and ordinary and self.recovery.confirmed and not self.recovery.path_fallback)
    if not self.feedback.midpoint_active or not 5. <= speed < 12.:
      self.recovery.release_cap = None
    if not self.feedback.midpoint_active or not 12. <= speed < 22.:
      self.recovery.city_paced = False
    demand = abs(curvature + trim) * speed**2
    self.city_bend = demand > .25
    # An ordinary two-line correction may continue through a side
    # warning. Bound only its increases to the packet Toyota can return.
    # This path has no authority to acquire a side or hold a release.
    # A small return heading can coexist with persistent offset. Only
    # count it as stalled if eight fresh frames still show the same
    # side and the car has made less than a centimetre of progress.
    stalled = (ordinary_pair and self.recovery.lane_demand is not None and len(samples) >= 8
               and abs(geometry.lane_offset) >= .15 and abs(geometry.lane_slope) * speed * 1.5 < .01
               and abs(samples[-8][1]) - abs(geometry.lane_offset) < .01)
    paired_rise = (ordinary_pair and geometry.confidence >= .95 and demand <= .25
                   and (geometry.lane_offset * geometry.lane_slope >= 0. or stalled)
                   and geometry.lane_offset * trim > 0. and geometry.lane_offset * geometry.path_bias < 0.
                   and 2.7 <= geometry.lane_width <= 3.6 and abs(geometry.lane_offset) >= .10
                   and abs(geometry.path_bias) >= .08 and len(samples) >= 8)
    self.city_ready = (self.feedback.midpoint_active and 12. <= speed < 22. and (clearance_allowed or paired_rise)
                       and not (limited or paused or geometry.wide) and matched_output and self.feedback.fresh_return
                       and self.feedback.previous_exact and geometry.confidence >= .90
                       and self.corridor_condition == 'consistent' and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE
                       and demand <= .50)
    self.paired_rise = self.city_ready and paired_rise
    # Road bank can leave the torque on the opposite side from the
    # centering acceleration. Pace an existing two-line correction only.
    self.midpoint_step = (self.feedback.midpoint_active and verified and self.tracking_midpoint
                          and 12. <= speed < 22. and demand <= .25 and abs(curvature)*speed**2 <= .25
                          and geometry.clear_midpoint and .15 <= abs(geometry.lane_offset) <= .50
                          and geometry.lane_offset * trim > 0. and geometry.lane_offset * geometry.path_bias < 0.
                          and len(samples) >= 8 and all(samples[-i][3] >= .90 for i in range(1, 9)))
    # Only taper an established correction for a modest offset. Leave
    # larger drifts on their normal response. Require eight strong frames
    # and fresh, exact feedback for each candidate release.
    self.slow_release_ready = (self.feedback.midpoint_active and 5. <= speed < 12. and clearance_allowed
                               and not (limited or paused or geometry.wide or traffic_centering)
                               and verified and self.feedback.fresh_return
                               and self.corridor_condition == 'consistent' and abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE
                               and abs(geometry.lane_offset) <= 2. * PathRecovery.DEAD_BAND_M
                               and geometry.lane_offset * geometry.path_bias < 0.
                               and abs(geometry.path_bias) > PathRecovery.PATH_RELEASE_BAND_M
                               and len(samples) >= 8 and all(samples[-i][3] >= .90 for i in range(1, 9))
                               and self.run_ticks >= 10 and abs(trim)*speed**2 >= .01 and demand <= .25)
    if self.city_ready and self.city_bend:
      # Crossing the straight-road threshold can expose a full torque
      # step mid-correction. Only continue an already paced, settled ramp
      # on a mild bend with both lines supporting the turn. Require the
      # measured heading to close at least 10 cm/s and the model path to
      # predict at least 5 cm of recovery without crossing the midpoint.
      closing_speed = -math.copysign(1., geometry.lane_offset) * geometry.lane_slope * speed
      self.city_ready = (self.recovery.city_paced and curvature*trim > 0. and closing_speed >= .10
                         and abs(self.run_peak) >= PathRecovery.PACED_CITY_ACCEL-1e-6
                         and abs(trim)*speed**2 <= PathRecovery.PACED_CITY_ACCEL+1e-6
                         and len(samples) >= PathRecovery.EARLY_FRAMES
                         and model_time-samples[0][0] >= PathRecovery.EARLY_SECONDS-1e-6
                         and .10 <= abs(geometry.path_bias) <= abs(geometry.lane_offset) - PathRecovery.CENTER_TARGET_M
                         and geometry.lane_offset*geometry.path_bias < 0.
                         and all(.5 <= k/curvature <= 2. for k in geometry.boundary_curvatures))
    self.status.update(midpoint_slow_release_ticks=self.slow_release_ticks,
                       midpoint_city_rise_ticks=self.city_rise_ticks, midpoint_city_release_ticks=self.city_release_ticks,
                       midpoint_city_paced=self.recovery.city_paced, midpoint_city_bend_ticks=self.city_bend_ticks)
    # Shape only increases toward the nearer marking. Keep the
    # normal feedback checks for every centering decision, even when
    # the preceding request exceeded the physical rise limit.
    previous_speed, self.line_rise_speed = self.line_rise_speed, speed if active and fresh else None
    self.line_rise = (self.ordinary_corrections and previous_speed is not None and abs(speed - previous_speed) <= .5
                      and conditional and enabled and active and fresh and driver_time is not None
                      and 18. <= speed <= 35. and not (override or blinker or turning or lane_change or choosing or target)
                      and lane_first and clearance_allowed and not (geometry.wide or self.wide.side or self.wide.direction)
                      and self.corridor_condition == 'consistent' and geometry.clear_midpoint
                      and geometry.strong_corridor and geometry.confidence >= .95
                      and 0. <= now - model_time <= .10 and abs(curvature) * speed**2 <= .50
                      and .18 <= abs(geometry.lane_offset) <= .50
                      and geometry.path_bias * geometry.lane_offset < 0.
                      and self.feedback.fresh_return and self.feedback.can_keep_observation)
    # An unsupported model turn can cancel the ordinary midpoint
    # correction and then build torque toward the closer marking.
    # Measure the two boundaries independently through that turn gate.
    opposing = self._outward_turn(
      frame, model_time, speed, curvature, geometry,
      self.ordinary_corrections and conditional and enabled and fresh and active_input and lane_first and (midpoint_allowed or clearance_allowed)
      and not (override or blinker or turning or lane_change or choosing or target or traffic_centering
               or self.wide.side or self.wide.direction or self.wide.opened)
      and self.corridor_condition == 'consistent' and driver_time is not None
      and 0. <= now-driver_time <= .03 and 0. <= now-model_time <= .10 and self.feedback.checked_at == now
      and self.feedback.can_keep_observation and self.feedback.fresh_return)
    self.sway_step = (opposing and not trim and self.recovery.gate == 'turn'
                      and matched_output and self.feedback.previous_exact and self.feedback.blocked_by is None)
    self.status['outward_rise_limited_ticks'] = self.sway_limited_ticks
    self.priority_step = self.recovery.lane_priority and self.feedback.midpoint_active
    return curvature + trim

  def _outward_turn(self, frame, stamp, speed, curvature, g, valid):
    """Measure a persistent bias on a nearly straight two-line road."""
    history = self.sway_history
    if not (valid and 5. <= speed < 8. and g.clear_midpoint and g.strong_corridor and not g.wide
            and g.confidence >= .95 and .15 <= abs(g.lane_offset) <= .50
            and g.path_bias * g.lane_offset < 0. and max(map(abs, g.boundary_curvatures)) <= .00065
            and abs(g.lane_slope) < .01 and abs(curvature) <= .003):
      history.clear()
      return False
    if not history or frame != history[-1][0]:
      if history:
        old, when, position, width = history[-1]
        if (frame != old + 1 or not .01 <= stamp-when <= .10 or position*g.lane_offset < 0.
            or abs(position-g.lane_offset) > .08 or abs(width-g.lane_width) > .15):
          history.clear()
      history.append((frame, stamp, g.lane_offset, g.lane_width))
    return (len(history) == history.maxlen and stamp-history[0][1] >= .30 and g.lane_offset * curvature < 0.
            and PathRecovery.MAX_BASE_CURVATURE < abs(curvature) < .003)

  def pace_city_request(self, steer, motor_torque, limits, *, roll=0.):
    """Bound the next same-direction request using the pending Toyota packet."""
    eligible, self.city_ready = self.city_ready, False
    slow, self.slow_release_ready = self.slow_release_ready, False
    f = self.feedback
    step, self.midpoint_step = self.midpoint_step, False
    priority, self.priority_step = self.priority_step, False
    soften, self.sway_step = self.sway_step, False
    if soften and steer * self.geometry.lane_offset > 0.:
      self.line_rise = False
      return self._limit_outward(steer, motor_torque, limits)
    if priority:
      self.line_rise = False
      return self._pace_priority(steer, motor_torque, limits)
    if (step and .025 <= abs(roll) <= .10 and roll * self.geometry.lane_offset > 0.
        and f.latest is not None and f.returned_can is not None and f.blocked_by is None
        and all(math.isfinite(y) for y in (steer, f.latest[1], motor_torque))
        and limits.STEER_DELTA_DOWN == 25 and limits.STEER_DELTA_UP == 15):
      scale = TOYOTA_STEER_COMMAND_SCALE
      previous, requested = round(f.latest[1] * scale), round(steer * scale)
      if (requested * previous > 0 and requested * self.geometry.lane_offset > 0.
          and max(abs(previous), abs(requested)) < .5 * scale
          and apply_meas_steer_torque_limits(previous, f.returned_can, motor_torque, limits) == previous):
        achieved = apply_meas_steer_torque_limits(requested, previous, motor_torque, limits)
        delta = abs(requested) - abs(previous)
        if delta > limits.STEER_DELTA_UP and abs(achieved) == abs(previous) + limits.STEER_DELTA_UP:
          self.city_rise_ticks += 1
          return math.copysign((abs(achieved) - .03) / scale, steer)
        if delta < -limits.STEER_DELTA_DOWN and abs(achieved) == abs(previous) - limits.STEER_DELTA_DOWN:
          self.city_release_ticks += 1
          return achieved / scale
    rise, self.line_rise = self.line_rise, False
    if (rise and not (eligible or slow) and f.latest is not None and math.isfinite(f.latest[1])
        and f.returned_can is not None and math.isfinite(steer) and math.isfinite(motor_torque)):
      scale = TOYOTA_STEER_COMMAND_SCALE
      previous = round(f.latest[1] * scale)
      requested = round(steer * scale)
      # Never pace reversals or releases. The pending step must be
      # achievable, and the integer result must match Toyota exactly.
      if (requested * previous > 0 and requested * self.geometry.lane_offset > 0. and abs(requested) < .5 * scale
          and limits.STEER_DELTA_UP == 15 and abs(requested) > abs(previous) + limits.STEER_DELTA_UP
          and apply_meas_steer_torque_limits(previous, f.returned_can, motor_torque, limits) == previous):
        achieved = apply_meas_steer_torque_limits(requested, previous, motor_torque, limits)
        if achieved * previous > 0 and abs(achieved) == abs(previous) + limits.STEER_DELTA_UP:
          return math.copysign((abs(achieved) - .03) / scale, steer)
    if not ((eligible or slow) and f.latest is not None and f.returned_can is not None and f.blocked_by is None
            and math.isfinite(motor_torque) and math.isfinite(steer) and math.isfinite(f.latest[1])):
      return steer
    scale = TOYOTA_STEER_COMMAND_SCALE
    previous = round(f.latest[1] * scale)
    requested = round(steer * scale)
    if previous * requested <= 0 or max(abs(previous), abs(requested)) >= .5 * scale:
      return steer
    # The latest published command is a tick ahead of the exact return.
    # Do not project through an existing mismatch or motor torque limit.
    if apply_meas_steer_torque_limits(previous, f.returned_can, motor_torque, limits) != previous:
      return steer
    delta = abs(requested) - abs(previous)
    if slow:
      # A confirmed low-speed release should ask for the exact step
      # Toyota can return. Do not queue the remainder for another tick.
      # Only help unwind a request toward the nearer line. A command
      # already correcting the offset must remain free to unwind.
      if previous * self.geometry.lane_offset <= 0.:
        return steer
      # Keep the 25-unit Toyota release and the existing feedback checks.
      # Pass larger drops, zero and reversals straight through.
      if not (limits.STEER_DELTA_DOWN == 25 and 25 < -delta <= 45 and f.checked_at is not None):
        return steer
      achievable = apply_meas_steer_torque_limits(requested, previous, motor_torque, limits)
      if abs(achievable) != abs(previous) - limits.STEER_DELTA_DOWN or achievable * previous <= 0:
        return steer
      # Additional releases cannot extend the window or halve the cap again.
      if self.recovery.release_cap is None:
        self.recovery.release_cap = (.5 * abs(self.recovery.trim), f.checked_at + self.recovery.CONFIRM_SECONDS)
      self.slow_release_ticks += 1
      return achievable / scale
    # Mirror the next integer release only when the normal Toyota
    # limiter would send that exact packet during a measured drift.
    # Never retain the remainder. Reversals and driver input bypass this.
    if (self.paired_rise and -delta > limits.STEER_DELTA_DOWN
        and limits.STEER_DELTA_DOWN == 25 and self.geometry.lane_offset * self.geometry.lane_slope > 0.
        and requested * self.geometry.lane_offset < 0.):
      achievable = apply_meas_steer_torque_limits(requested, previous, motor_torque, limits)
      if achievable * previous > 0 and abs(achievable) == abs(previous) - limits.STEER_DELTA_DOWN:
        self.city_release_ticks += 1
        return achievable / scale
    if self.city_bend or self.paired_rise:
      # Never delay an unwind. Check the exact motor-limited packet before
      # reducing an increase, using the same motor sample as the pending check.
      if (requested * self.geometry.lane_offset >= 0 or delta < limits.STEER_DELTA_UP or
          abs(apply_meas_steer_torque_limits(requested, previous, motor_torque, limits)) != abs(previous) + limits.STEER_DELTA_UP):
        return steer
    if delta >= limits.STEER_DELTA_UP and abs(steer)*scale > abs(previous) + limits.STEER_DELTA_UP - .03:
      # Leave a fraction of a CAN unit for the normalized float comparison.
      magnitude = abs(previous) + limits.STEER_DELTA_UP - .03
      self.city_rise_ticks += 1
      self.city_bend_ticks += int(self.city_bend)
    elif limits.STEER_DELTA_DOWN < -delta <= limits.STEER_DELTA_DOWN + 6 and abs(requested) > .05 * scale:
      # Match the same small releases as the freeway controller. The
      # existing feedback check requires the exact return on the next tick.
      magnitude = abs(previous) - limits.STEER_DELTA_DOWN
      self.city_release_ticks += 1
    else:
      return steer
    # Matching an increase during a warning must not latch the lower
    # acceleration ceiling after the warning clears.
    if not self.paired_rise:
      self.recovery.city_paced = True
    return math.copysign(magnitude / scale, steer)

  def _limit_outward(self, steer, motor, limits):
    """Allow only the next achievable rise in torque toward the nearer line."""
    f = self.feedback
    if (f.latest is None or f.returned_can is None or not f.previous_exact or not f.fresh_return
        or f.blocked_by is not None or not all(math.isfinite(v) for v in (steer, f.latest[1], motor))
        or limits.STEER_DELTA_UP != 15 or limits.STEER_DELTA_DOWN != 25):
      return steer
    scale = TOYOTA_STEER_COMMAND_SCALE
    pending = round(f.latest[1] * scale)
    requested = round(steer * scale)
    if (requested * pending <= 0 or abs(requested) >= .5 * scale or
        apply_meas_steer_torque_limits(pending, f.returned_can, motor, limits) != pending):
      return steer
    # Halve the ordinary 15-unit rise, rounded up. Never hold a
    # release or reversal and never keep a remainder for another tick.
    bound = abs(pending) + (limits.STEER_DELTA_UP + 1) // 2
    if abs(steer) * scale > bound:
      step = int(math.copysign(bound, requested))
      if apply_meas_steer_torque_limits(step, pending, motor, limits) == step:
        self.sway_limited_ticks += 1
        return step / scale
    return steer

  def _pace_priority(self, steer, motor, limits):
    """One fresh Toyota step. Bound unsupported effort during a change of reference."""
    f = self.feedback
    if (f.latest is None or f.returned_can is None or not f.previous_exact or not f.fresh_return
        or f.blocked_by is not None or not all(math.isfinite(v) for v in (steer, f.latest[1], motor))
        or limits.STEER_DELTA_UP != 15 or limits.STEER_DELTA_DOWN != 25):
      return steer
    scale = TOYOTA_STEER_COMMAND_SCALE
    pending = round(f.latest[1] * scale)
    if (pending * steer <= 0. or max(abs(steer * scale), abs(pending)) >= .5 * scale or
        apply_meas_steer_torque_limits(pending, f.returned_can, motor, limits) != pending):
      return steer
    # Never build more than two release steps of new effort without
    # measured motor support. Do not carry a previous correction forward.
    if steer * self.geometry.lane_offset < 0.:
      support = min(abs(pending) + limits.STEER_DELTA_UP, math.copysign(1., steer) * motor)
      cap = max(2 * limits.STEER_DELTA_DOWN, support)
      steer = math.copysign(min(abs(steer), cap / scale), steer)
    requested = round(steer * scale)
    if requested * pending <= 0:
      return steer
    sent = apply_meas_steer_torque_limits(requested, pending, motor, limits)
    if abs(sent) == abs(pending) + limits.STEER_DELTA_UP and abs(requested) >= abs(sent):
      self.city_rise_ticks += 1
      return math.copysign((abs(sent) - .03) / scale, sent)
    if abs(sent) == abs(pending) - limits.STEER_DELTA_DOWN and abs(requested) < abs(sent):
      self.city_release_ticks += 1
      return sent / scale
    return steer
