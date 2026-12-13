"""Temporary within-lane references for the Camry. Positive side means left."""
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class WideLaneEvidence:
  advantage: float  # left probability minus right probability
  left: float
  right: float
  opening: bool
  widths: tuple[float, float, float]
  biases: tuple[float, float, float]  # model path right of the observed midpoint at 5 m, 10 m and lookahead


class WideLaneChoice:
  """Remember a side through a continuous opening, without steering through a split."""
  MAX_APPROACH_M = .30
  WINDOW_S = 3.
  FRAME_COUNT = 13

  def __init__(self):
    self.frames = deque(maxlen=self.FRAME_COUNT)
    self.reset()

  def reset(self):
    self.frames.clear()
    self.first = self.opened = self.previous = self.neutral = None
    self.start = self.ack_until = self.selected_at = None
    self.direction = self.automatic = self.selected = 0
    self.sustained = self.ready = False
    self.cue = None

  @property
  def side(self):
    return self.selected or self.automatic

  def reference(self, geometry, gap):
    """Measure the path from the selected paint, retaining the gap along the whole horizon."""
    side = self.side
    evidence = geometry.wide
    # Limit how far centering can draw us over. If already closer, let
    # the car stay there until it encroaches on the clearance reference.
    cap = max(self.MAX_APPROACH_M, side*geometry.lane_offset)

    def shift(width):
      return side * min(cap, width*.5 - gap)

    target = shift(geometry.lane_width)
    shifted = [bias+shift(width) for bias, width in zip(evidence.biases, evidence.widths)]
    # Use the least remaining error. No approach if any point already
    # reaches or crosses the reference. Never redirect a crossing path.
    bias = min(shifted, key=abs)
    return target, bias, all(b*bias > 0. for b in shifted)

  def observe(self, frame, stamp, evidence):
    if self.frames:
      last_frame, last_stamp, old = self.frames[-1]
      if frame == last_frame:
        return stamp == last_stamp
      if (frame != last_frame+1 or not .01 <= stamp-last_stamp <= .10 or
          abs(evidence.left-old.left) > .15 or abs(evidence.right-old.right) > .15):
        return False
    if self.first is None:
      self.first = stamp
    self.frames.append((frame, stamp, evidence))
    # Prompt early, including while the far boundaries diverge. Steering
    # needs a separate, longer run of parallel boundaries after the opening.
    if self.opened is None and len(self.frames) >= 5 and stamp-self.first >= .20-1e-6:
      self.opened = self.previous
    widths = [row.right-row.left for _, _, row in self.frames]
    self.ready = (len(self.frames) == self.FRAME_COUNT and stamp-self.frames[0][1] >= .55
                  and max(widths)-min(widths) <= .15 and not any(row.opening for _, _, row in self.frames))
    # A short confidence reversal cannot swap sides. Keep the previous
    # reference through a tie, starting at the midpoint on an initial tie.
    if len(self.frames) == self.FRAME_COUNT:
      for side in (1, -1):
        if sum(side * row.advantage >= .05 for _, _, row in self.frames) >= 10:
          self.automatic = side
          break
    return True

  def update(self, geometry, frame, stamp, now, driver_time, torque, pressed, allowed):
    evidence = geometry.wide
    if (not allowed or evidence is None or driver_time is None or not math.isfinite(torque)
        or not 0. <= now - driver_time <= .05 or not 0. <= now - stamp <= .15
        or (self.previous is not None and not .001 <= driver_time - self.previous <= .05)):
      self.reset()
      return
    self.previous = driver_time
    if not self.observe(frame, stamp, evidence):
      self.reset()
      return
    self.cue = None
    if self.opened is None:
      return
    if self.selected or driver_time-self.opened > self.WINDOW_S:
      if pressed:
        self.reset()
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
      self.reset()
    elif pulse and driver_time-self.start >= .03-1e-6:
      self.sustained = True
