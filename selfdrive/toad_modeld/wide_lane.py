"""Temporary within-lane references for the Camry. Positive side means left."""
from collections import deque
from dataclasses import dataclass
import math
from statistics import median


@dataclass(frozen=True)
class WideLaneEvidence:
  left: float
  right: float
  opening: bool
  widths: tuple[float, float, float]
  biases: tuple[float, float, float]  # model path right of the observed midpoint at 5 m, 10 m and lookahead
  min_width: float
  max_width: float


class WideLaneChoice:
  """Offer a side only inside a stable, already wide lane."""
  MAX_APPROACH_M = .30
  WINDOW_S = 3.
  FRAME_COUNT = 13
  # Require more evidence to start an offer than to keep one open.
  OFFER_WIDTH_M = 4.05
  OFFER_WIDENING_M = .65
  OFFER_FRAMES = 8
  OFFER_SECONDS = .35
  MIN_WIDTH_M = 4.
  MIN_WIDENING_M = .60
  MAX_BASELINE_AGE_S = 10.
  MAX_BASELINE_DRIFT_M = .015
  BASELINE_BAND_M = .03

  def __init__(self):
    self.frames = deque(maxlen=self.FRAME_COUNT)
    # Only the prompt deadline and ordinary lane measurements survive a
    # veto. A side, gesture or steering reference may never survive one.
    self.ordinary = deque(maxlen=2*self.FRAME_COUNT)
    self.offer_start = None
    self.last_end = None
    self.ordinary_width = 0.
    self.ordinary_stamp = self.cleared_at = None
    self.reset()

  def reset(self, reason=None):
    if reason is not None and (self.selected or self.opened is not None):
      self.last_end = dict(reason=reason, side={1: 'left', -1: 'right'}.get(self.selected), mono=self.previous)
    self.blocked_by = reason
    self.frames.clear()
    self.prompt_frame = self.last_wide = None
    self.prompt_only = False
    self.minimum_gap = 0.
    self.first = self.opened = self.previous = self.neutral = None
    self.start = self.ack_until = self.selected_at = None
    self.direction = self.selected = 0
    self.sustained = self.ready = False
    self.cue = None

  @property
  def side(self):
    return self.selected

  def reference(self, geometry):
    """Measure the path from the selected paint, retaining the gap along the whole horizon."""
    side = self.side
    evidence = geometry.wide
    # Limit how far centering can draw us over. If already closer, let
    # the car stay there until it encroaches on the clearance reference.
    cap = max(self.MAX_APPROACH_M, side*geometry.lane_offset)

    def shift(width):
      return side * min(cap, width*.5 - self.minimum_gap)

    target = shift(geometry.lane_width)
    shifted = [bias+shift(width) for bias, width in zip(evidence.biases, evidence.widths)]
    # Use the least remaining error. No approach if any point already
    # reaches or crosses the reference. Never redirect a crossing path.
    bias = min(shifted, key=abs)
    return target, bias, all(b*bias > 0. for b in shifted)

  def observe_ordinary(self, geometry, frame, stamp, now):
    # Hysteresis around 3.7 m prevents small fluctuations and signal
    # dropouts from looking like the start of a different wide lane.
    # Both probabilities already passed the selected floor in lane_geometry.
    if (not geometry.valid or geometry.wide is not None
        or geometry.condition not in ('consistent', 'path_crossing')
        or not 2.7 <= geometry.lane_width < 3.7 or not 0. <= now-stamp <= .15):
      self.ordinary.clear()
      return
    if self.ordinary:
      last_frame, last_stamp, _ = self.ordinary[-1]
      if (frame, stamp) == (last_frame, last_stamp):
        return
      if frame != last_frame+1 or not .01 <= stamp-last_stamp <= .10:
        self.ordinary.clear()
    self.ordinary.append((frame, stamp, geometry.lane_width))
    n = self.FRAME_COUNT
    if len(self.ordinary) >= n and stamp-self.ordinary[-n][1] >= .55:
      history = [width for _, _, width in self.ordinary]
      widths = history[-n:]
      # A slow widening can stay inside the 15 cm range on every frame.
      # Do not advance the reference or its timestamp on a trend.
      drift = (sum(widths[-4:]) - sum(widths[:4])) / 4.
      width, span = median(widths), max(widths) - min(widths)
      # Noise can hide that trend briefly. Check the preceding 13 frames
      # too, unless the new lane is already steady within 3 cm. One noisy
      # reading must not discard the comparison window.
      if len(history) == 2*n and span > self.BASELINE_BAND_M:
        previous = median(history[:n])
        if abs(width - previous) > self.BASELINE_BAND_M:
          # After a clearance reset, two windows can disagree because the
          # lane narrowed and settled. Never learn a rising trend. Use the
          # pooled median to avoid treating a low sample as extra room.
          if not (self.ordinary_stamp is None and self.BASELINE_BAND_M < previous - width <= .06
                  and max(history) <= 3.6 and max(history) - min(history) <= .26
                  and span <= .12 and min(widths) < width < max(widths)):
            return
          width = max(width, median(history))
      if span <= .15 and abs(drift) <= self.MAX_BASELINE_DRIFT_M:
        self.ordinary_width = width
        self.ordinary_stamp = stamp
        self.cleared_at = None
        if max(widths) <= 3.6:
          self.offer_start = None

  def observe(self, frame, stamp, evidence, prompt_only=False):
    if self.prompt_frame:
      last_frame, last_stamp, old = self.prompt_frame
      if frame == last_frame:
        return stamp == last_stamp
      if (frame != last_frame+1 or not .01 <= stamp-last_stamp <= .10 or
          abs(evidence.left-old.left) > .15 or abs(evidence.right-old.right) > .15):
        return False
    self.prompt_frame = frame, stamp, evidence
    self.prompt_only = prompt_only
    if prompt_only:
      # Keep only the existing gesture window. A dip immediately discards
      # all steering evidence. Require 13 full-width frames again.
      self.frames.clear()
      self.first = None
      self.ready = False
      return True
    self.last_wide = stamp
    if self.first is None:
      self.first = stamp
    self.frames.append((frame, stamp, evidence))
    # All frames must describe an already wide lane at the car and ahead.
    # The longer steering interval remains independent of the choice prompt.
    # A steady near width can mask a fluctuating or fanning far marking.
    widest = max(row.max_width for _, _, row in self.frames)
    narrowest = min(row.min_width for _, _, row in self.frames)
    if widest - narrowest > .15:
      return False
    if self.opened is None and len(self.frames) >= self.OFFER_FRAMES and stamp-self.first >= self.OFFER_SECONDS-1e-6:
      if self.offer_start is None:
        self.offer_start = self.previous
      if 0. <= self.previous-self.offer_start <= self.WINDOW_S:
        self.opened = self.offer_start
    self.ready = len(self.frames) == self.FRAME_COUNT and stamp-self.frames[0][1] >= .55
    return True

  def update(self, geometry, frame, stamp, now, driver_time, torque, pressed, allowed, minimum_gap, *, observe_width=True, weak_pair=False):
    if observe_width:
      self.observe_ordinary(geometry, frame, stamp, now)
    else:
      self.ordinary.clear()
      # A driver tug may begin during the prompt. A lane change, braking
      # or a loss of localization invalidates the previous lane instead.
      if self.ordinary_stamp is not None and not (pressed and allowed and self.opened is not None):
        self.cleared_at = now if math.isfinite(now) else None
        self.ordinary_stamp = None
    evidence = geometry.wide
    recent = self.ordinary_stamp is not None and 0. <= stamp-self.ordinary_stamp <= self.MAX_BASELINE_AGE_S
    entering = self.opened is None
    min_width = self.OFFER_WIDTH_M if entering else self.MIN_WIDTH_M
    growth = self.OFFER_WIDENING_M if entering else self.MIN_WIDENING_M
    # Brief fluctuations after entry can close a prompt
    # between display updates. Never start a prompt, retain an active
    # reference or extend the original deadline on narrower measurements.
    hold = (self.opened is not None and self.last_wide is not None and recent and not (self.selected and self.ready)
            and 0. <= now - self.opened <= self.WINDOW_S
            and 0. <= stamp - self.last_wide <= .60 and geometry.confidence >= .90 and evidence is not None
            and max(3.85, self.ordinary_width + .45) <= evidence.min_width <= evidence.max_width <= 4.2
            and evidence.max_width - evidence.min_width <= .10)
    prompt_only = weak_pair
    reason = None
    if weak_pair and (entering or self.last_wide is None or not recent or not 0. <= now-self.last_wide <= .60
                      or not 0. <= now-self.opened <= self.WINDOW_S or self.selected and self.ready):
      reason = 'weak_lines'
    elif evidence is not None and evidence.opening:
      reason = 'opening'
    elif not geometry.valid:
      reason = geometry.condition
    elif not allowed:
      reason = 'control_or_clearance'
    elif evidence is None:
      reason = 'geometry'
    elif not self.selected and not recent:
      reason = 'baseline_missing' if self.ordinary_stamp is None else 'baseline_expired'
    elif not min_width <= evidence.min_width <= evidence.max_width <= 4.2:
      reason = 'width'
    elif evidence.min_width < self.ordinary_width + growth - 1e-6:
      reason = 'widening'
    if hold and reason in ('width', 'widening'):
      reason, prompt_only = None, True
    if reason is None and (driver_time is None or not math.isfinite(torque) or
          not 0. <= now - driver_time <= .05 or not 0. <= now - stamp <= .15 or
          (self.previous is not None and not .001 <= driver_time - self.previous <= .05)):
      reason = 'input_timing'
    if reason is not None:
      self.reset(reason)
      return
    self.previous = driver_time
    if not self.observe(frame, stamp, evidence, prompt_only):
      self.reset('unstable_or_skipped')
      return
    # The learned ordinary width expires after ten seconds. Its expiry
    # must never move a live side reference closer to the marking.
    # The prompt learns a stable ordinary lane in 13 frames. The separate
    # clearance estimate needs 20 and excludes lanes over 3.60 m. Respect
    # both recent measurements when setting the reference after widening.
    if recent:
      minimum_gap = max(minimum_gap, self.ordinary_width * .5)
    self.minimum_gap = max(self.minimum_gap, minimum_gap)
    self.cue = None
    self.blocked_by = None
    if self.opened is None:
      self.blocked_by = 'window_expired' if self.offer_start is not None else 'confirming'
      return
    if self.selected or driver_time-self.opened > self.WINDOW_S:
      if not self.selected:
        self.blocked_by = 'window_expired'
      if pressed:
        self.reset('driver')
      elif self.ack_until is not None and driver_time <= self.ack_until:
        self.cue = 'left' if self.selected > 0 else 'right'
      self.direction = 0
      return

    self.cue = 'choose'
    # Same pulse shape as the Camry HUD gesture. Consume distinct carState
    # samples only, with two reliable boundaries and a clear junction report.
    if not pressed and abs(torque) <= 25.:
      if self.direction and self.sustained and .09-1e-6 <= driver_time-self.start <= .45+1e-6:
        self.selected = self.direction
        self.offer_start = None
        self.selected_at = driver_time
        self.ack_until = driver_time+1.5
        self.cue = 'left' if self.selected > 0 else 'right'
      self.neutral = driver_time
      self.direction = 0
      self.sustained = False
      return
    pulse = pressed or abs(torque) >= 60.
    if not self.direction:
      if not pulse or self.neutral is None or driver_time-self.neutral > .15:
        return
      self.direction = 1 if torque > 0. else -1
      self.start = driver_time
    if torque*self.direction <= 0. or driver_time-self.start > .45+1e-6:
      self.reset('gesture')
    elif pulse and driver_time-self.start >= .03-1e-6:
      self.sustained = True
