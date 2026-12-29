"""Let Apex steer from one reliable marking when no lane width is available.

The marking supplies heading, curvature and distance. The target is a
clearance from that marking, never an inferred lane center, and it only
moves the car away from the paint.
"""
from collections import deque
from math import hypot
from statistics import median

from openpilot.selfdrive.toad_modeld.path_recovery import LaneGeometry
from openpilot.selfdrive.toad_modeld.single_line_clearance import EDGE_RESERVE_M, EDGE_STD_MULTIPLIER, HALF_BODY_M, MAX_LANE_WIDTH_M, samples

CAMERA_M = .04


class ClearanceLine:
  WINDOW = 20         # one second of consecutive camera frames
  MIN_GOOD = 16       # noisy frames may be outvoted, never skipped
  ENTER_M = .06       # shortfall needed to take over from the model
  EXIT_M = .15        # surplus clearance that hands back to the model

  def __init__(self):
    self.clear()

  def clear(self, reason=None):
    self.rows = deque(maxlen=self.WINDOW)
    self.frame = self.stamp = self.target = self.fit = None
    self.reason = reason

  def observe(self, model, speed, stamp, floor, target):
    """Add one camera frame. Contradicting geometry clears the window."""
    if model.frameId == self.frame:
      if stamp != self.stamp:
        self.clear('repeated_frame')
      return
    if self.frame is not None and (model.frameId != self.frame+1 or not .01 <= stamp-self.stamp <= .10):
      self.clear('frame_gap')
    self.frame, self.stamp, self.fit = model.frameId, stamp, None
    try:
      row, reason = self._measure(model, speed, floor)
    except (IndexError, TypeError, ValueError, AttributeError, OverflowError):
      row, reason = None, 'invalid_geometry'
    if row is None or (self.rows and abs(row[1]-self.rows[-1][1]) > .10):
      self.clear(reason or 'line_step')
      self.frame, self.stamp = model.frameId, stamp
      return
    self.reason = None
    self.rows.append(row + (stamp,))
    self.fit = row
    # The line-to-edge span does not depend on the car's position. Its
    # median and median uncertainty discard single-frame edge noise.
    span, spread, paint = (median(r[i] for r in self.rows) for i in (2, 3, 5))
    room = span - EDGE_RESERVE_M - EDGE_STD_MULTIPLIER*spread - HALF_BODY_M
    self.target = min(target, room, paint/2.)

  def _measure(self, model, speed, floor):
    probs, stds = model.laneLineProbs, model.laneLineStds
    if not all(0. <= probs[i] <= 1. and 0. <= stds[i] < float('inf') for i in (1, 2)):
      return None, 'confidence'
    side = 1 if probs[1] > probs[2] else 2
    other = 3-side
    # A weaker current fit still supplies its own measurement, but counts
    # against the window. Five of twenty end tracking.
    if probs[side] < .60 or stds[side] > .25:
      return None, 'line_evidence'
    if min(probs[1], probs[2]) >= max(.5, floor):
      return None, 'pair'
    sign = 1. if side == 1 else -1.
    ds = (0., 5., 10., max(12., min(30., .8*speed)))
    line, weak = (samples(model.laneLines[i], ds) for i in (side, other))
    path = [0.] + samples(model.position, ds[1:])
    gaps = [sign*(y-paint-CAMERA_M) for y, paint in zip(path, line)]
    if min(gaps) < HALF_BODY_M+.05 or max(gaps) > 2.1 or max(gaps)-min(gaps) > .20:
      return None, 'gap_range'
    # The opposite marking can veto or limit the move even when faint.
    widths = [sign*(b-a) for a, b in zip(line, weak)]
    if min(widths) < 2.7 or max(widths) > MAX_LANE_WIDTH_M or max(widths)-min(widths) > .35:
      return None, 'changing_width'
    far, spread = samples(model.roadEdges[other-1], ds), model.roadEdgeStds[other-1]
    near_spread = model.roadEdgeStds[side-1]
    if not (0. <= spread < 1.545 and 0. <= near_spread < float('inf')):
      return None, 'edge_uncertainty'
    # Measured obstruction, as opposed to uncertainty, clears at once.
    if min(sign*(edge-paint) for edge, paint in zip(far, line)) < gaps[0] + HALF_BODY_M + EDGE_RESERVE_M + spread:
      return None, 'edge_margin'
    if near_spread <= .35 and any(sign*(edge-paint) > .15 for edge, paint in zip(samples(model.roadEdges[side-1], ds), line)):
      return None, 'near_edge'

    source = model.laneLines[side]
    span = min(25., max(10., .8*speed))
    near = samples(source, [0., 2.5, 5., 7.5, 10.])
    ahead = samples(source, [span*i/4. for i in range(5)])
    def quadratic(values, length):
      return sum(w*y for w, y in zip((2., -1., -2., -1., 2.), values))/(.875*length**2)
    q = quadratic(near, 10.)
    slope = sum((i*2.5-5.)*y for i, y in enumerate(near))/62.5 - 10.*q
    position = sum(near)/5. - 5.*slope - 37.5*q + CAMERA_M
    curve = 2.*q/hypot(1., slope)**3
    arc = 2.*quadratic(ahead, span)/hypot(1., slope)**3
    preview = samples(source, [0., .5*min(32., max(15., 1.25*speed)), min(32., max(15., 1.25*speed))])
    bend = 4.*(preview[0]-2.*preview[1]+preview[2])/min(32., max(15., 1.25*speed))**2
    if not (abs(slope) <= .025 and max(abs(curve), abs(bend)) <= .004 and max(abs(curve), abs(bend), abs(arc))*speed**2 <= .85):
      return None, 'line_fit'
    precise = probs[side] >= max(.75, floor) and stds[side] <= .16
    edge = min(sign*(e-p) for e, p in zip(far, line))
    return (precise, -sign*position, edge, spread, side, min(widths), slope, curve, arc, bend, probs[side], stds[side]), None

  def frames(self, active):
    """Return eight lane-shaped measurements for Apex tracking, or None."""
    if self.fit is None or len(self.rows) < self.WINDOW or sum(r[0] for r in self.rows) < self.MIN_GOOD:
      self.reason = self.reason or 'confirming'
      return None
    if len({r[4] for r in self.rows}) != 1:
      self.reason = 'side'
      return None
    recent = list(self.rows)[-8:]
    short = self.target - median(r[1] for r in recent[-5:])
    if short < (-self.EXIT_M if active else self.ENTER_M):
      self.reason = 'clearance_ok' if self.target >= 1.4 else 'room'
      return None
    # Rebuild all eight from one target, so a changing target cannot look
    # like lateral motion. Position error only points away from the paint.
    # At the target Apex keeps following the marking's heading and bend.
    sign = 1. if recent[-1][4] == 1 else -1.
    return [(r[12], LaneGeometry(lane_offset=sign*max(0., min(.45, self.target-r[1])), lane_width=2.*self.target,
                                 confidence=r[10], max_line_std=r[11], lane_slope=r[6], lane_curvature=r[7],
                                 road_curvature=r[8], condition='single'), r[9]) for r in recent]
