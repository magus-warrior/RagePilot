"""Offline Apex comparison for intermittent lane paint. No vehicle registration."""
from dataclasses import replace
from statistics import median

from openpilot.selfdrive.toad_modeld.camry_lane_reference import _preview
from openpilot.selfdrive.toad_modeld.path_recovery import lane_geometry
from openpilot.tools.ragepilot_offline.low_speed_apex import LowSpeedApex


class ApexLaneMemory(LowSpeedApex):
  """Keep good observations across at most two weak camera frames."""

  MIN_LINE_JUMP_M = .03
  STABLE_LINE_TOLERANCE_M = .015

  def __init__(self):
    super().__init__()
    self.gap = 0
    self.anchor_count = 0
    self.anchor = None
    self.verified_width = None

  def _reset(self):
    super()._reset()
    self.gap = 0
    self.anchor = self.verified_width = None

  def _target(self, model, speed, stamp, now, recovery, paired, blocked, measured):
    # Share the single-line clearance estimator's verified width only.
    # Never infer a center using its default width or synthetic probabilities.
    width = recovery.lane_width
    self.verified_width = (width.width if width.verified_at is not None
                           and 0. <= stamp-width.verified_at <= .20 else None)
    if self.frame != model.frameId:
      self.anchor = None
    return super()._target(model, speed, stamp, now, recovery, paired, blocked, measured)

  def _observe(self, model, speed, stamp, floor):
    h = self.frames
    if self.gap and speed >= 10. and self.floor == floor and model.frameId == self.frame and stamp == self.stamp:
      return 'paint_gap'
    if (speed >= 10. and (self.gap or self.active) and self.floor == floor and len(h) == 8
        and self.frame is not None and model.frameId == self.frame+1 and .03 <= stamp-self.stamp <= .07
        and (self.gap or (len(model.laneLineProbs) >= 3 and min(model.laneLineProbs[1], model.laneLineProbs[2]) < floor))
        and stamp-h[-1][0] <= .16 and all(g.confidence >= .90 and g.max_line_std <= .18 for _, g, _ in h)):
      # The lower floor only checks for contradictory shapes during a dip.
      # A weak observation can never enter history or select a lane target.
      g = lane_geometry(model, speed, confidence_floor=.30, lane_only=True)
      last = h[-1][1]
      dt = stamp-h[-1][0]
      expected = last.lane_offset + last.lane_slope*speed*dt
      consistent = (g.valid and g.clear_midpoint and g.max_line_std <= .18
                    and not (g.wide and g.wide.opening) and abs(g.lane_width-last.lane_width) <= .05
                    and abs(g.lane_offset-expected) <= .04 and abs(g.lane_slope-last.lane_slope) <= .004
                    and max(abs(g.lane_curvature), abs(last.lane_curvature))*speed**2 <= .25
                    and _preview(model, speed, g) is not None)
      if consistent and g.confidence < floor and self.gap < 2:
        self.frame, self.stamp = model.frameId, stamp
        self.good, self.gap, self.trusted_at = 0, self.gap+1, None
        return 'paint_gap'
      if self.gap and consistent and g.confidence >= .90:
        self.gap = 0
    if self.gap:
      self._reset()
    return super()._observe(model, speed, stamp, floor)

  def _tracking_rate(self, heading_speed, lateral):
    # Keep all eligibility, width, and arc decisions on the original fits.
    if self.speed < 10. or not self.active or len(self.frames) != 8 or self.seen == self.stamp:
      return super()._tracking_rate(heading_speed, lateral)
    t, current, arc = self.frames[-1]
    earlier = list(self.frames)[:-1]
    width_change = current.lane_width - median(g.lane_width for _, g, _ in earlier)
    if not self.MIN_LINE_JUMP_M <= abs(width_change) <= .12 or t-earlier[0][0] > .38:
      return super()._tracking_rate(heading_speed, lateral)
    expected = median(g.lane_offset + heading_speed*(t-s) for s, g, _ in earlier)
    shift = current.lane_offset-expected
    # Reject the one-edge explanation if both edges moved together.
    if abs(abs(shift)-.5*abs(width_change)) > self.STABLE_LINE_TOLERANCE_M or abs(heading_speed) > .12 or abs(self.arc) > .25:
      return super()._tracking_rate(heading_speed, lateral)
    # The rolling median follows a sustained new width. Bound the temporary
    # adjustment and expose it only to the position observer.
    adjusted = replace(current, lane_offset=current.lane_offset-max(-.04, min(.04, .8*shift)))
    # Test each edge against the expected midpoint and the previously
    # measured width. A right edge jumping out leaves the left as anchor.
    width = self.verified_width
    if (width is not None and current.confidence >= .90 and current.max_line_std <= .18
        and abs(width-median(g.lane_width for _, g, _ in earlier)) <= .015
        and self.MIN_LINE_JUMP_M <= current.lane_width-width <= .12 and not current.wide):
      left, right = current.near_lines
      from_left = left + .04 + width/2.
      from_right = right + .04 - width/2.
      stable, moving = sorted((from_left, from_right), key=lambda value: abs(value-expected))
      if (abs(stable-expected) <= self.STABLE_LINE_TOLERANCE_M and abs(moving-expected) >= self.MIN_LINE_JUMP_M
          and abs(stable-current.lane_offset) <= .06):
        self.anchor = 'left' if stable == from_left else 'right'
        self.anchor_count += 1
        adjusted = replace(current, lane_offset=stable)
    self.frames[-1] = (t, adjusted, arc)
    try:
      return super()._tracking_rate(heading_speed, lateral)
    finally:
      self.frames[-1] = (t, current, arc)
