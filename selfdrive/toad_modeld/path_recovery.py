"""Bounded recovery from a persistent model-path bias in the active steering flow.
Positive offset means the car is left of the lane center; positive curvature
means a right turn in model coordinates. No fixed directional offset is used.
"""
from dataclasses import dataclass
import math
from bisect import bisect_right

from openpilot.selfdrive.car.toyota.values import TOYOTA_STEER_COMMAND_SCALE
from openpilot.selfdrive.frogpilot.toadpilot import TOADPILOT_FINGERPRINT
from openpilot.selfdrive.toad_modeld.wide_lane import WideLaneChoice, WideLaneEvidence
from openpilot.selfdrive.toad_modeld.single_line_clearance import HALF_BODY_M, TYPICAL_WIDTH_M, LaneWidth, LineClearance, apparent_widening, check_boundary


PATH_RECOVERY_ENABLED = True
LANE_CONFIDENCE_KEY = 'RagePilotLaneConfidence'


def confidence_percent(value):
  """Settings are canonical integer percentages. Fall back to the original floor."""
  if isinstance(value, bytes) and len(value) == 2 and value.isdigit():
    value = int(value)
  return value if type(value) is int and 70 <= value <= 90 else 90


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


class PathRecovery:
  VERSION = 20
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
  MAX_LAT_ACCEL = .12
  CURVATURE_RATE = .0003
  LAT_ACCEL_RATE = .045

  @classmethod
  def turn_allowed(cls, curvature, speed, offset, lane_curvature):
    return (abs(curvature) <= cls.MAX_BASE_CURVATURE or
            (curvature * offset < 0. and abs(curvature) <= cls.MAX_UNWIND_CURVATURE
             and abs(curvature) * speed * speed <= cls.MAX_UNWIND_LAT_ACCEL
             and .5 <= lane_curvature / curvature <= 2.))

  def __init__(self, confidence_pct=90):
    self.confidence_floor = confidence_percent(confidence_pct) / 100.
    self.previous_time = None
    self.previous_frame = None
    self.reset()

  def reset(self):
    self.early_start = self.early_paired_since = None
    self.early_frames = 0
    self.early_min_width = self.early_max_width = 0.
    self.evidence_time = None
    self.evidence_direction = 0
    self.outside = False
    self.outside_frames = 0
    self.outside_stamp = None
    self.confirmed = False
    self.trim = 0.

  def _early_confirmation(self, obs, fresh_frame, skipped):
    """Advance the same ramp only for a large bias in a steady two-line lane."""
    # A verified short mismatch can interrupt a 100 Hz steering tick
    # between consecutive good 20 Hz camera frames. Keep only the visual
    # history, and require 100 ms of paired feedback after that interruption.
    measuring = obs.keep_early_measurement and obs.evidence_only
    eligible = ((obs.early_allowed or measuring) and obs.track_lane and obs.speed >= 5. and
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
    values = (obs.now, obs.model_time, obs.speed, obs.curvature, obs.lane_offset,
              obs.path_bias, obs.lane_width, obs.confidence, obs.lane_slope, obs.lane_curvature, obs.wide_target_left_m, obs.outside_margin)
    dt = 0. if self.previous_time is None else obs.now - self.previous_time
    self.previous_time = obs.now
    self.gate = None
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
    elif abs(obs.lane_offset) > .5:
      self.gate = 'lane_offset'
    elif abs(obs.path_bias) > .5:
      self.gate = 'path_bias'
    if self.gate:
      self.reset()
      self.previous_frame = obs.frame
      return 0., 'gated'
    fresh_frame = self.previous_frame is None or obs.frame > self.previous_frame
    skipped = fresh_frame and self.previous_frame is not None and obs.frame != self.previous_frame + 1
    self.previous_frame = obs.frame
    # Only intervene when the car and the predicted path remain off-center on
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
    persistent_bias = (abs(obs.lane_offset) > lane_threshold
                       and abs(obs.path_bias) > path_threshold
                       and obs.lane_offset * obs.path_bias < 0)
    if not persistent_bias:
      self.reset()
      return 0., 'centered_or_recovering'
    direction = 1 if obs.lane_offset > 0 else -1
    outside = obs.outside_margin > 0.
    missing_measurement = (outside and self.outside_stamp is not None and
                           (skipped or (fresh_frame and not .01 <= obs.model_time-self.outside_stamp <= .10)))
    if self.evidence_direction != direction or self.outside != outside or missing_measurement:
      self.reset()
      self.evidence_direction = direction
      self.outside = outside
      self.evidence_time = obs.model_time
    if outside and fresh_frame:
      self.outside_frames += 1
      self.outside_stamp = obs.model_time
    regular = obs.model_time - self.evidence_time >= self.CONFIRM_SECONDS and (not outside or self.outside_frames >= 21)
    early_ready = self._early_confirmation(obs, fresh_frame, skipped)
    if (obs.strong_confirmed and obs.early_allowed and obs.track_lane and not skipped
        and .15 <= abs(obs.lane_offset) and .10 <= abs(obs.path_bias) and obs.confidence >= .85
        and 2.7 <= obs.lane_width <= 3.6 and obs.speed >= 5. and not obs.wide_target_left_m):
      early_ready = True
    if not (regular or early_ready):
      self.trim = 0.
      self.confirmed = False
    if obs.evidence_only:
      # The visual observation is still valid, but this tick has no steering
      # authority. Drop all trim and require a new unrestricted model frame.
      self.trim = 0.
      self.confirmed = False
      return 0., 'paused'
    # Feedback can settle on a later control tick of a new camera frame.
    # Only the separately verified one-second history can use that frame.
    if (fresh_frame and (regular or early_ready)) or (obs.verified_frame and early_ready):
      self.confirmed = True
    if not self.confirmed:
      return self.trim, 'confirming'
    # The fitted lane slope is relative to the vehicle heading. A slope opposite
    # the correction direction means the car is already heading into the lane.
    heading_distance = max(12., min(45., obs.speed * 1.5))
    closing_distance = max(0., -direction * obs.lane_slope) * heading_distance
    lane_error = max(0., abs(obs.lane_offset) - center_target - closing_distance)
    path_support = min(1., max(0., (abs(obs.path_bias) - self.DEAD_BAND_M) / self.DEAD_BAND_M))
    bias = lane_error * path_support
    if obs.track_lane:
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
    target = direction * min(bound, 2 * bias / response_distance**2)
    step = min(self.CURVATURE_RATE, self.LAT_ACCEL_RATE / obs.speed**2) * dt
    self.trim += max(-step, min(step, target-self.trim))
    self.trim = max(-bound, min(bound, self.trim))
    state = 'recovering' if bias > 0 else ('releasing' if self.trim else 'waiting_for_path_bias')
    return self.trim, state


class SteadyCentering:
  """One continuous lane-centering trim, expressed as lateral acceleration.

  Positive error means the car is left of the reference and asks for positive
  (right) curvature. The driving model plans its own way back to the position
  it prefers, so a correction that switches off near the midpoint lets the car
  drift out and has to start again. This keeps a slow integral of the measured
  offset: it settles on the steady trim that cancels the model's preference
  and then stays there. Lost evidence freezes it and later fades it, and a
  maneuver fades it quickly. Only the driver's hands, a changed reference or
  setting, or invalid input end it in a single step.
  """
  VERSION = 21
  # Enough to overrule a model that pulls back to its own preferred line.
  MAX_LAT_ACCEL = .30
  MAX_CURVATURE = PathRecovery.MAX_CURVATURE
  DEAD_BAND_M = .02       # A soft band: the error grows from zero at its edge.
  FILTER_SECONDS = .30    # Smooths frame-to-frame lane jitter.
  KP = .15                # m/s² per metre of offset.
  KD = .20                # m/s² per m/s of drift across the lane.
  KI = .05                # m/s² per metre-second of sustained offset.
  RATE = .10              # m/s³ while following the lane.
  FADE_RATE = .03         # m/s³ after evidence has been missing for HOLD_SECONDS.
  RELEASE_RATE = .50      # m/s³ for a signal, a lane change, braking or stale data.
  HOLD_SECONDS = 1.0
  SETTLED_SPEED = .01     # m/s toward the reference that still counts as not closing.
  MAX_FRAME_GAP = .15

  def __init__(self):
    self.previous_time = None
    self.reset()

  def reset(self):
    self.integral = self.output = 0.
    self.error = self.drift = self.frame = self.stamp = self.lost = None
    self.saturated = False

  def _fade(self, rate, dt):
    step = rate * dt
    self.output -= max(-step, min(step, self.output))
    # Never let stored correction exceed what is still being requested.
    self.integral = max(-abs(self.output), min(abs(self.output), self.integral))

  def update(self, mode, *, now, model_time, frame, speed, error=0., drift=0., cap=MAX_LAT_ACCEL):
    """mode: 'measure', 'hold' (soft loss), 'release' (hard gate) or 'driver'.

    Returns the curvature trim and a state from the existing status vocabulary.
    """
    if not all(map(math.isfinite, (now, model_time, speed, error, drift, cap))) or speed < .5:
      self.previous_time = None
      mode, dt = 'driver', 0.
    else:
      dt = 0. if self.previous_time is None else now - self.previous_time
      self.previous_time = now
      if not 0. <= dt <= .2:
        mode = 'driver'
    if mode == 'driver':
      self.reset()
      return 0., 'gated'
    if mode == 'release':
      self._fade(self.RELEASE_RATE, dt)
      self.integral = 0.
      self.error = self.drift = None
      self.frame = self.stamp = self.lost = None
      return self._curvature(speed), 'gated'
    if mode == 'hold':
      if self.lost is None:
        self.lost = now
      if now - self.lost >= self.HOLD_SECONDS:
        self._fade(self.FADE_RATE, dt)
      return self._curvature(speed), 'paused'
    self.lost = None
    if frame != self.frame:
      # Lane evidence arrives at camera rate. Each frame counts once.
      step = 0. if self.stamp is None else model_time - self.stamp
      continuous = self.error is not None and 0. < step <= self.MAX_FRAME_GAP
      self.frame, self.stamp = frame, model_time
      if not continuous:
        self.error, self.drift = error, drift
      else:
        blend = 1. - math.exp(-step / self.FILTER_SECONDS)
        self.error += blend * (error - self.error)
        self.drift += blend * (drift - self.drift)
        outside = math.copysign(max(0., abs(self.error) - self.DEAD_BAND_M), self.error)
        # Stop accumulating once the request has reached its bound, and while
        # the car is already closing on the reference. The stored trim then
        # only grows for an offset that is not going away by itself.
        wound = self.saturated and outside * self.integral > 0.
        closing = -self.drift * math.copysign(1., outside) if outside else 0.
        if not wound and closing < self.SETTLED_SPEED:
          self.integral += self.KI * outside * step
        self.integral = max(-cap, min(cap, self.integral))
    outside = math.copysign(max(0., abs(self.error) - self.DEAD_BAND_M), self.error)
    request = self.integral + self.KP * outside + self.KD * self.drift
    self.saturated = abs(request) >= cap
    target = max(-cap, min(cap, request))
    step = self.RATE * dt
    self.output += max(-step, min(step, target - self.output))
    self.output = max(-cap, min(cap, self.output))
    # Inside the band the stored trim only holds position.
    return self._curvature(speed), 'recovering' if outside else 'centered_or_recovering'

  def _curvature(self, speed):
    trim = self.output / speed**2
    return max(-self.MAX_CURVATURE, min(self.MAX_CURVATURE, trim))


def recovery_enabled(car_params, controller, toggles):
  """Select the Camry correction independently of the driving model."""
  return (PATH_RECOVERY_ENABLED and car_params.carName == 'toyota' and car_params.carFingerprint == TOADPILOT_FINGERPRINT
          and car_params.lateralTuning.which() == 'torque'
          and getattr(toggles, 'car_model', None) == TOADPILOT_FINGERPRINT
          and getattr(toggles, 'toadpilot_enabled', False) is True
          and getattr(toggles, 'toadpilot_starpilot_response', False) is True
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


def lane_geometry(model, speed, camera_offset=.04, *, confidence_floor=.90):
  """Measure lane/path agreement; invalid or uncertain geometry fails closed."""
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

    left, right, path = xy(model.laneLines[1]), xy(model.laneLines[2]), xy(model.position)
    near = (0., 2.5, 5., 7.5, 10.)
    lookahead = max(12., min(30., speed*.8))
    distances = (*near, lookahead)
    boundaries = [(sample(left, distance), sample(right, distance)) for distance in distances]
    widths = [r - l for l, r in boundaries]
    # A widening or narrowing lane can indicate a merge or a fork even when
    # each individual width and the model's paint probabilities look plausible.
    spread = max(widths) - min(widths)
    strong = confidence >= .85 and max(uncertainty) <= .25
    opening = (strong and min(widths) >= 2.7 and max(widths) <= 4.8 and widths[-1] >= 3.7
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
    biases = tuple(sample(path, distances[i])-centers[i] for i in (2, 4, 5))
    wide = None
    # A centred path can straddle the midpoint by millimetres. Apply
    # the existing neutral band to all three samples together. A real
    # crossing still vetoes a side, including after a tug.
    neutral = max(map(abs, biases)) <= PathRecovery.PATH_RELEASE_BAND_M
    if (strong and (opening or (min(widths) >= 3.7 and spread <= .15))
        and abs(centers[0]+camera_offset) <= .50 and max(map(abs, biases)) <= .50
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
    elif any(b*bias <= 0. for b in biases[:2]):
      condition = 'path_crossing'
    if wide and (abs(offset) > .50 or (offset*bias > 0. and min(abs(offset), abs(bias)) > .03)):
      wide = None
    # The nearer path samples must independently support earlier centering.
    stable_shape = (max(uncertainty) <= .25 and condition == 'consistent' and min(widths) >= 2.7 and max(widths) <= 3.6
                    and spread <= .15 and all(abs(b) >= .10 for b in biases))
    curves = (0., 0.)
    if strong and stable_shape:
      # Use the same 0–10 m fit independently on each boundary.
      def boundary_curvature(side):
        ys = [pair[side] for pair in boundaries[:5]]
        q = sum(w*y for w, y in zip(quadratic_basis, ys)) / 546.875
        tangent = sum((x-5.)*y for x, y in zip(near, ys)) / 62.5 - 10.*q
        return 2.*q / math.hypot(1., tangent)**3
      curves = (boundary_curvature(0), boundary_curvature(1))
    return LaneGeometry(True, offset, bias, widths[0], confidence, slope, curvature, condition, wide,
                        strong and stable_shape, stable_shape, curves)
  except (AttributeError, TypeError, ValueError, IndexError, OverflowError):
    return LaneGeometry()


def _camry_output_error(output, age):
  """Absolute target versus returned command error in one fresh Toyota packet."""
  try:
    target, sent = output.toadPilotHighTorqueTargetCan, output.steerOutputCan
    if (0. <= age <= .03 and output.toadPilotSteerRequest and math.isfinite(target) and math.isfinite(sent)
        and abs(target) < .8 * TOYOTA_STEER_COMMAND_SCALE and math.isfinite(output.steer) and abs(output.steer) < .8):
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
  def __init__(self):
    self.older = self.latest = None
    self.output_time = None
    self.previous_exact = self.previous_matched = False
    self.can_keep_observation = False
    self.fresh_return = False
    self.lag_start = None

  def record(self, stamp, steer, active):
    if not active or not math.isfinite(steer) or abs(steer) >= .8:
      self.older = self.latest = None
    else:
      self.older, self.latest = self.latest, (stamp, steer)

  def check(self, output, stamp, now, valid, limited):
    advancing = self.output_time is None or stamp > self.output_time
    error = _camry_output_error(output, now-stamp)
    coherent = (valid and math.isfinite(error) and
                abs(output.steer * TOYOTA_STEER_COMMAND_SCALE - output.steerOutputCan) < .001)
    matched = coherent and (advancing or stamp == self.output_time) and error <= .01
    # Only the camera history can survive a short, fresh tracking error.
    # Never authorize a steering request using this looser comparison.
    self.fresh_return = coherent and advancing
    self.can_keep_observation = self.fresh_return and error <= .03
    paired = matched and self.previous_matched
    exact = False
    if matched and self.older is not None and self.output_time is not None:
      # Require uninterrupted 100 Hz command and feedback streams. Never
      # infer a match from a repeated output or from similar torque alone.
      sent = output.steerOutputCan
      exact = (0. < now - stamp <= .015 and .005 <= stamp - self.output_time <= .015 and
               .005 <= self.latest[0] - self.older[0] <= .015 and
               .014 <= now - self.older[0] <= .026 and self.latest[0] < stamp and
               round(self.older[1] * TOYOTA_STEER_COMMAND_SCALE) == output.toadPilotHighTorqueTargetCan == sent)
    # Only classify a mismatch as resolved once both returns were exact
    # and the latest request is within the usual 1% of the new return.
    if limited and paired:
      if self.lag_start is None:
        self.lag_start = now
    else:
      self.lag_start = None
    aligned = (limited and exact and self.previous_exact and self.lag_start is not None and
               0. <= now - self.lag_start < .10 and abs(self.latest[1] - output.steer) <= .01)
    self.previous_matched, self.previous_exact = matched, exact
    self.output_time = stamp
    return not (advancing and matched) or (limited and not aligned), paired, aligned


class ModelPathRecovery:
  """20 Hz lane geometry feeding one continuous 100 Hz centering trim."""
  def __init__(self):
    self.confidence_pct = 90
    self.recovery = PathRecovery()
    self.steady = SteadyCentering()
    self.feedback = CamryCenteringFeedback()
    self.clearance = LineClearance()
    self.wide = WideLaneChoice()
    self.wide_target = 0.
    self.wide_ticks = 0
    self.lane_width = LaneWidth()
    self.boundary = self.line_check = None
    self.single_ticks = self.paired_ticks = 0
    self.reset_count = 0
    self.last_reset = None
    self.mode = None
    self.frame = None
    self.geometry = LaneGeometry()
    self.status = {}
    self.previous_stamp = None
    self.previous_width = None
    self.corridor_condition = 'unavailable'

  def update(self, model, *, speed, curvature, now, model_time, model_valid,
             enabled, active, override, blinker, limited=False, conditional=False, matched_output=False, clearance_allowed=False,
             confidence_pct=90, driver_time=None, driver_torque=0.):
    pct = confidence_percent(confidence_pct) if conditional else 90
    if pct != self.confidence_pct:
      # Never carry a trim or a learned width across different acceptance rules.
      self.confidence_pct = pct
      self.recovery = PathRecovery(pct)
      self.steady.reset()
      self.wide = WideLaneChoice()
      self.wide_target = 0.
      self.clearance.reset()
      self.lane_width = LaneWidth()
      self.frame = self.previous_stamp = self.previous_width = None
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
      self.geometry = LaneGeometry()
      self.boundary = self.line_check = None
      self.previous_stamp = self.previous_width = None
      self.corridor_condition = 'unavailable'
    elif frame != self.frame:
      self.geometry = lane_geometry(model, speed, confidence_floor=self.recovery.confidence_floor)
      if clearance_allowed and active and not (override or blinker or turning or lane_change):
        self.lane_width.update(model_time, self.geometry.lane_width if self.geometry.condition == 'consistent' else None)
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
            model, speed, .04, width, confidence_floor=self.recovery.confidence_floor, require_wide=widening)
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
    # Navigation is a veto only. A reported junction cannot acquire or inherit a side.
    condition = self.corridor_condition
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
    straight = abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE
    allowed = (conditional and enabled and fresh and active and clearance_allowed and matched_output
               and not limited and not (blinker or lane_change or turning)
               and (self.corridor_condition == 'consistent' or
                    (self.corridor_condition == 'path_crossing' and geometry.wide is not None
                     and max(map(abs, geometry.wide.biases)) <= .03))
               and 5. <= speed <= 35. and straight)
    minimum_gap = max(TYPICAL_WIDTH_M, self.lane_width.width) * .5
    observe_width = (conditional and enabled and fresh and active and clearance_allowed
                     and not (override or blinker or lane_change or turning))
    self.wide.update(geometry, frame, model_time, now, driver_time, driver_torque, override, allowed, minimum_gap,
                     observe_width=observe_width)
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
    elif conditional and self.corridor_condition == 'path_crossing' and geometry.valid:
      # Held at the midpoint, the car sees the model's path cross toward the
      # side it prefers. The two markings still define the lane.
      consistent = True
      if condition == 'path_crossing':
        condition = 'consistent'
    # A chosen side is a different reference. Nothing carries across the change.
    if bool(target) != bool(self.wide_target) or target*self.wide_target < 0.:
      self.recovery.reset()
      self.steady.reset()
    self.wide_target = target
    # Mutually exclusive. A single marking never supplies a lane midpoint.
    wide_clearance = self.boundary is not None and self.boundary.wide_span is not None
    single = (conditional and clearance_allowed and condition == 'weak_lines' and self.boundary is not None
              and (not wide_clearance or matched_output) and straight)
    gap_trim, gap_state = self.clearance.update(self.boundary, now, model_time, frame, speed, single)
    gate = None
    if not conditional:
      trim, state = self.recovery.update(Observation(
        now=now, model_time=model_time, frame=frame, speed=speed, curvature=curvature,
        lane_offset=geometry.lane_offset, path_bias=bias, lane_width=geometry.lane_width, confidence=geometry.confidence,
        geometry_valid=geometry.valid and fresh and enabled, active=active and not limited, override=override,
        lane_change=lane_change or turning, blinker=blinker, lane_slope=geometry.lane_slope,
        lane_curvature=geometry.lane_curvature))
      gate = self.recovery.gate
      if gate == 'geometry':
        gate = self.corridor_condition if fresh and enabled else condition
      confirmed, mode = self.recovery.confirmed, None
    else:
      error = geometry.lane_offset - target
      # Withdraw at once for the driver. Fade quickly for a maneuver or missing
      # data. Any other doubt about the lane freezes the trim, then fades it.
      if not enabled or override or choosing:
        mode, gate = 'driver', 'disabled' if not enabled else 'driver'
      elif not fresh or not active or blinker or lane_change or turning or single:
        mode = 'release'
        gate = 'stale' if not fresh else 'inactive' if not active else 'one_line' if single else 'maneuver'
      elif not (geometry.valid and consistent):
        mode, gate = 'hold', self.corridor_condition if self.corridor_condition != 'consistent' else condition
      elif limited:
        mode, gate = 'hold', 'steering_feedback'
      elif not 5. <= speed <= 35.:
        mode, gate = 'hold', 'speed'
      elif not straight:
        mode, gate = 'hold', 'turn'
      elif abs(error) > .5:
        mode, gate = 'hold', 'lane_offset'
      elif abs(geometry.path_bias) > .5:
        # A plan that leaves the lane is a maneuver this trim must not oppose.
        mode, gate = 'hold', 'path_bias'
      else:
        mode = 'measure'
      if (target and mode != 'measure') or (self.wide.side and not self.wide.ready):
        # Holding a chosen side needs current evidence on every tick, and a
        # fresh choice is never opposed while its reference is being prepared.
        mode = 'driver'
      before = self.steady.output
      trim, state = self.steady.update(
        mode, now=now, model_time=model_time, frame=frame, speed=speed, error=error,
        # The fitted lane slope is relative to the vehicle heading.
        drift=speed * geometry.lane_slope, cap=.06 if target else SteadyCentering.MAX_LAT_ACCEL)
      if mode in ('driver', 'release') and self.mode in ('measure', 'hold') and before:
        self.reset_count += 1
        self.last_reset = dict(count=self.reset_count, reason=gate, mono=round(now, 3) if math.isfinite(now) else None,
                               lat_accel=round(before, 4), paired=bool(matched_output), limited=bool(limited))
      self.mode = mode
      confirmed = mode == 'measure'
      if single:
        # The fading two-line trim and the one-line clearance share one bound.
        bound = min(SteadyCentering.MAX_CURVATURE, PathRecovery.MAX_LAT_ACCEL / max(speed, .5)**2)
        trim, state = max(-bound, min(bound, trim + gap_trim)), gap_state
        condition = 'left_line' if self.boundary.direction > 0 else 'right_line'
        confirmed, gate = bool(gap_trim), None
    # The status heartbeat is slower than the control loop. Keep cumulative
    # request counts so a short intervention isn't lost between snapshots.
    if trim:
      if single:
        self.single_ticks += 1
      else:
        self.paired_ticks += 1
        if target:
          self.wide_ticks += 1
    steady = self.steady
    self.status = {'path_recovery_gate': gate, 'centering_last_reset': self.last_reset,
                   'path_recovery_version': SteadyCentering.VERSION,
                   'lane_confidence_pct': self.confidence_pct, 'visible_line_check': self.line_check,
                   'wide_lane_last_end': self.wide.last_end, 'wide_lane_cue': self.wide.cue, 'wide_lane_ready': self.wide.opened is not None,
                   'wide_lane_request_ticks': self.wide_ticks,
                   'wide_lane_opening': bool(geometry.wide and geometry.wide.opening),
                   'wide_lane_side': {1: 'left', -1: 'right'}.get(self.wide.side),
                   'wide_lane_source': 'tug' if self.wide.selected else None,
                   'wide_lane_target_left_m': target, 'wide_lane_min_gap_m': self.wide.minimum_gap if target else None,
                   'one_line_request_ticks': self.single_ticks, 'two_line_request_ticks': self.paired_ticks,
                   'visible_line_target_m': (minimum_gap if wide_clearance else self.lane_width.width * .5) if single else None,
                   'visible_line_gap_m': self.boundary.distance - HALF_BODY_M if single else None,
                   'conditional_centering': bool(conditional), 'centering_condition': condition,
                   'centering_paired': bool(matched_output), 'centering_mode': mode,
                   'centering_lat_accel': steady.output if conditional else None,
                   'centering_stored_lat_accel': steady.integral if conditional else None,
                   'centering_filtered_offset_m': steady.error if conditional else None,
                   'centering_at_limit': bool(conditional and steady.saturated),
                   'path_recovery_confirmed': bool(confirmed),
                   'path_recovery_enabled': bool(enabled), 'path_recovery_state': state,
                   # For two markings, active means moving the car. A stored trim that only holds position is not.
                   'path_recovery_active': bool(trim) and (not conditional or single or state == 'recovering'),
                   'path_recovery_curvature_delta': trim,
                   'path_recovery_lane_offset_m': geometry.lane_offset if geometry.valid else None,
                   'path_recovery_path_bias_m': geometry.path_bias if geometry.valid else None}
    return curvature + trim
