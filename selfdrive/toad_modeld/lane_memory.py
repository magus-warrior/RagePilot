"""Keep one running picture of the lane and weigh every measurement into it.

Each camera frame both markings vote for the lane center in proportion to
their probability and precision. A marking that fades counts for less. The
remembered lane width lets the other marking carry the center alone. A
marking that jumps from the predicted lane loses its vote for that frame.
"""
from collections import deque
from math import hypot, isfinite
from statistics import median

from openpilot.selfdrive.toad_modeld.path_recovery import LaneGeometry
from openpilot.selfdrive.toad_modeld.single_line_clearance import EDGE_RESERVE_M, EDGE_STD_MULTIPLIER, HALF_BODY_M, samples

CAMERA_M = .04


def ramp(x, a, b):
  """0 at a, 1 at b. a may be larger than b."""
  return min(1., max(0., (x-a)/(b-a)))


def _quadratic(values, length):
  return sum(w*y for w, y in zip((2., -1., -2., -1., 2.), values))/(.875*length**2)


class LaneMemory:
  START = 5           # consecutive agreeing camera frames before steering
  COAST_S = .60       # longest prediction without a usable marking
  WIDTH_S = 3.        # time constant of the remembered width
  KEEP_S = 30.        # how long a measured width stays usable

  def __init__(self, *, confidence_floor=.60):
    self.confidence_floor = confidence_floor
    self.width = self.width_at = None
    self.width_frames = 0
    self.forget()

  def forget(self):
    """Drop the position. The lane width outlasts an interruption."""
    self.frame = self.stamp = self.seen_at = None
    self.trust = self.balance = 0.
    self.side = 0
    self.reason = 'starting'
    self.pair = None
    self.left_out = None
    self.settled = deque(maxlen=20)
    self.edge_stds = deque(maxlen=5)
    self.recent = deque(maxlen=8)

  def update(self, model, speed, stamp, predicted, typical):
    """Add one camera frame. predicted is the tracked (offset, slope), or None before tracking."""
    if model.frameId == self.frame and stamp == self.stamp:
      return
    if self.frame is not None and not (0 < model.frameId-self.frame <= 3 and .01 <= stamp-self.stamp <= .16):
      self.forget()
    self.frame, self.stamp = model.frameId, stamp
    try:
      fit = self._measure(model, speed, stamp, predicted, typical)
    except (IndexError, TypeError, ValueError, AttributeError, OverflowError):
      fit, self.reason = None, 'invalid_geometry'
    if fit is None:
      self.trust, self.pair = 0., None
      if predicted is None or not self.recent or stamp-self.seen_at > self.COAST_S:
        self.recent.clear()
        return
      # Carry the last shape at the predicted position. The motion
      # estimate continues from the wheel until a marking returns.
      _, last, bend = self.recent[-1]
      fit = LaneGeometry(**{**last.__dict__, 'lane_offset': predicted[0], 'lane_slope': predicted[1], 'condition': 'coast'}), bend
    else:
      if predicted is None and self.recent and abs(fit[0].lane_offset-self.recent[-1][1].lane_offset) > .10:
        self.recent.clear()
      self.seen_at = stamp
    self.recent.append((stamp, *fit))

  def follow_steady(self, moved, width):
    """Stop listening to a marking that is leaving the lane."""
    self.left_out = moved
    self.width = width
    self.settled.clear()

  def _returned(self, measured, opening):
    # The marking came back, or the lane settled at a new width for a second.
    self.settled.append(measured if opening <= .12 and measured <= 3.9 else float('inf'))
    recent = list(self.settled)[-3:]
    back = len(recent) == 3 and max(abs(w-self.width) for w in recent) <= .07
    steady = len(self.settled) == self.settled.maxlen and max(self.settled)-min(self.settled) <= .08
    return back or steady

  @property
  def ready(self):
    return len(self.recent) >= self.START

  def _measure(self, model, speed, stamp, predicted, typical):
    probs, stds = [[float(v[i]) for i in (1, 2)] for v in (model.laneLineProbs, model.laneLineStds)]
    if not all(0. <= p <= 1. and 0. <= s < float('inf') for p, s in zip(probs, stds)):
      self.reason = 'invalid_geometry'
      return None
    if self.confidence_floor > .60 and max(probs) < self.confidence_floor:
      self.recent.clear()
      self.reason = 'confidence'
      return None
    near = (0., 2.5, 5., 7.5, 10.)
    span = min(25., max(10., .8*speed))
    reach = min(32., max(15., 1.25*speed))
    ds = (*near, *(span*i/4. for i in range(5)), 0., .5*reach, reach)
    lines = [[y+CAMERA_M for y in samples(model.laneLines[i], ds)] for i in (1, 2)]
    votes = [p*ramp(p, .25, .50)*ramp(s, .35, .15) for p, s in zip(probs, stds)]
    widths = [r-l for l, r in zip(*lines)]
    # Neither line is this lane's boundary when the gap is not a lane.
    fits = ramp(max(widths[:5]), 4.4, 4.0)*ramp(min(widths[:5]), 2.4, 2.7)
    measured = median(widths[:5])

    # A gap that opens ahead means one marking leaves the lane. The other
    # one continues with the road, so keep it and drop the first.
    opening = max(widths)-min(widths)
    if opening > .15 and min(votes) > .05:
      far = min(reach, float(model.position.x[-1]))
      path = samples(model.position, (0., far))
      drift = [abs((line[-1]-line[0])*far/reach-(path[1]-path[0])) for line in lines]
      votes[drift.index(max(drift))] *= ramp(opening, .35, .15)
      if min(drift) > .50:
        self.reason = 'both_diverge'
        return None

    # At the minimum, keep continuous weighting as paint fades. A higher
    # setting excludes each weaker vote, even when the other line is strong.
    if self.confidence_floor > .60:
      votes = [vote if p >= self.confidence_floor else 0. for p, vote in zip(probs, votes)]

    if self.left_out is not None:
      moved = self.left_out
      # A fading steady line says nothing about whether the other
      # boundary has returned. Require fresh paired evidence for that.
      if min(votes) < .30:
        self.settled.clear()
      if min(votes) >= .30 and self._returned(measured, opening):
        self.left_out = None
      else:
        votes[moved] = 0.
        self.width_at = stamp

    known = self.width is not None and stamp-self.width_at <= self.KEEP_S
    width = self.width if known else typical
    # Two visible, parallel markings a lane apart outrank the memory. It
    # must never reject them for disagreeing with an older width.
    agree = min(votes) >= .30 and opening <= .15 and 2.6 <= measured <= 4.0
    if predicted is not None and not agree:
      # Judge a lone marking against the lane already being tracked.
      center = predicted[0]
      for i, sign in enumerate((1., -1.)):
        implied = lines[i][0]+sign*width/2.
        slack = .05 if known else .20
        votes[i] *= ramp(abs(implied-center), .32+slack, .14+slack)
    self.balance = min(votes)/max(votes) if max(votes) > 0. else 0.
    self.pair = (measured, .5*(lines[0][0]+lines[1][0])) if min(votes) >= .30 and fits > .5 else None

    # Learn the width only from two markings that hold their own.
    if self.pair is not None and opening <= .12 and 2.7 <= measured <= 3.9:
      self.width_frames += 1
      if not known:
        self.width = measured
      share = max(.05/self.WIDTH_S, 1./self.width_frames if self.width_frames <= 20 else 0.)
      self.width += share*min(.15, max(-.15, measured-self.width))
      self.width_at = stamp
    elif not known:
      self.width_frames = 0

    self.trust = votes[0]+votes[1]-votes[0]*votes[1]
    if self.balance > .3:
      self.trust *= fits
    if self.trust < .15:
      self.reason = 'faint_lines'
      return None
    side = 0 if votes[0] >= votes[1] else 1
    self.side = 0 if self.balance >= .3 else side+1
    # With two even votes the center is the measured midpoint. As one
    # fades, the remembered width takes over without a step.
    span_width = self.balance*measured+(1.-self.balance)*width
    half = .5*span_width
    if self.balance < .3:
      half = min(half, self._room(model, lines[side], side, ds, known))
      if half < HALF_BODY_M+.20:
        # The far side is measurably closed. End the lane at once.
        self.recent.clear()
        self.reason = 'no_room'
        return None
    total = sum(votes)
    center = [(votes[0]*(l+half)+votes[1]*(r-half))/total for l, r in zip(*lines)]
    q = _quadratic(center[:5], 10.)
    slope = sum((d-5.)*y for d, y in zip(near, center[:5]))/62.5 - 10.*q
    offset = sum(center[:5])/5. - 5.*slope - 37.5*q
    curve = 2.*q/hypot(1., slope)**3
    arc = 2.*_quadratic(center[5:10], span)/hypot(1., slope)**3
    bend = 4.*(center[10]-2.*center[11]+center[12])/reach**2
    if self.side and not known:
      # Without a measured width only move away from the paint.
      sign = 1. if side == 0 else -1.
      offset = sign*max(0., sign*offset)
    if not (all(map(isfinite, (offset, slope, curve, arc, bend))) and abs(offset) < .60 and abs(slope) <= .04):
      self.reason = 'off_lane'
      return None
    if max(abs(curve), abs(arc), abs(bend))*speed**2 > 1.0 or max(abs(arc), abs(bend)) > .006:
      self.reason = 'turn'
      return None
    self.reason = None
    return LaneGeometry(valid=True, lane_offset=offset, lane_width=measured if self.pair else span_width, confidence=min(1., self.trust),
                        max_line_std=min(stds) if self.side else max(stds), lane_slope=slope, lane_curvature=curve, road_curvature=arc,
                        min_width_m=min(widths[:10]), max_width_m=max(widths[:10]), condition='single' if self.side else 'consistent'), bend

  def _room(self, model, line, side, ds, known):
    """Half width that still leaves the body reserve at a measured far edge."""
    other = 1-side
    if len(getattr(model, 'roadEdges', ())) < 2 or len(getattr(model, 'roadEdgeStds', ())) < 2:
      return 2.1 if known else 0.
    std = float(model.roadEdgeStds[other])
    # A measured lane width outranks an uncertain edge. Without one, the
    # full uncertainty counts against the room.
    if known and not 0. <= std <= 1.:
      return 2.1
    if not 0. <= std < float('inf'):
      return 0.
    sign = 1. if side == 0 else -1.
    edge = [y+CAMERA_M for y in samples(model.roadEdges[other], ds[:5])]
    # The uncertainty of an edge jumps between frames, so one noisy frame
    # cannot decide. A moved edge or a clearly seen one counts at once.
    if self.edge_stds and self.edge_stds[-1][0] != side:
      self.edge_stds.clear()
    self.edge_stds.append((side, std))
    if std > .35:
      std = min(std, median(v for _, v in self.edge_stds))
    return min(sign*(e-y) for e, y in zip(edge, line)) - HALF_BODY_M - EDGE_RESERVE_M - EDGE_STD_MULTIPLIER*(min(std, .35) if known else std)
