"""Estimate midpoint offset, drift, neutral acceleration and camera heading error."""
from collections import deque
from math import isfinite
from statistics import median

import numpy as np

from openpilot.selfdrive.toad_modeld.camry_lane_reference import _bound


class ApexObserver:
  # Offset and rate point left. Lateral acceleration points right.
  DELAY = .25
  NEUTRAL = 2.  # m/s², above the firmest bend that either lane check accepts
  WHEEL_LAG = .30  # seconds, curvature demand to measured wheel acceleration
  AHEAD = .13      # seconds past DELAY until the wheel delivers a request: .08 to the motor, then WHEEL_LAG
  TURN_S = 1.      # interval over which the change in lane direction is measured
  TURN_SHARE = .5  # part of the turn missing from the bend fit that is added back
  TURN_MAX = .10   # m/s²
  TURN_STEADY = .10  # m/s², fitted bend change that starts to fade it, gone at twice this
  H = np.array([[1., 0., 0., 0.], [0., 1., 0., 1.]])
  Q = np.diag([0., .018**2, .004**2, .002**2])
  IDENTITY = np.eye(4)

  def __init__(self):
    self.preview = None
    self.arcs = deque(maxlen=40)
    self.commands = deque(maxlen=80)
    self.state = np.zeros(4)
    self.covariance = np.eye(4)
    self.under = self.lead = 0.
    self.tick = self.stamp = None
    self.paired = False
    self.turned = self.missing = 0.
    self.headings = deque()

  def clear_history(self):
    # A new acquisition can remember the bounded road bias for the same
    # interval as v67, but cannot replay commands from the preceding run.
    self.preview = None
    self.arcs.clear()
    self.commands.clear()
    self.headings.clear()
    self.missing = 0.
    self.paired = False
    self.stamp = None

  def _fit(self, at):
    # The road fit describes a point ahead of the car. Read only previously
    # observed curvature, interpolated at the time that point passes under us.
    t0, k0 = self.arcs[0]
    if at <= t0:
      return k0
    for t1, k1 in self.arcs:
      if at <= t1:
        return k0 + (k1-k0)*(at-t0)/(t1-t0)
      t0, k0 = t1, k1
    return k0

  def _correct(self, dt, speed, frame, trusted):
    # Propagate covariance once per distinct camera frame. An uncertain
    # observation may support continued tracking without measuring the state.
    transition = np.array([[1., dt, .5*dt*dt, 0.], [0., 1., dt, 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]])
    cov = transition @ self.covariance @ transition.T + (dt/.05)*self.Q
    if trusted:
      y, rate, _, heading_error = self.state
      residual = np.array([_bound(frame.lane_offset-y, .10), _bound(frame.lane_slope*speed-rate-heading_error, .30)])
      noise = np.diag([.04**2, (.003*max(speed, 10.))**2])
      if frame.condition == 'single':
        # Where the other marking faded, one line and a remembered width
        # measure half as precisely. In a split the steady one leads.
        noise *= 4.
      projected = self.H @ cov
      gain = np.linalg.solve(projected @ self.H.T + noise, projected).T
      self.state += gain @ residual
      self.state[3] = _bound(self.state[3], .10)
      cov = (self.IDENTITY - gain @ self.H) @ cov
    self.covariance = .5*(cov+cov.T)

  def _missing_turn(self, stamp, speed, slope, under):
    """Road turn that the bend fit leaves out, from the lane direction under the car.

    The fit can read a shallow bend as nearly straight at every distance.
    The lane direction at the car still changes by the road's turn less the
    car's own. Compare that with the estimate over the same interval, so
    measuring it over a second adds no lag to the bend itself.
    """
    rows = self.headings
    if not self.paired or rows and not .01 <= stamp-rows[-1][0] <= .11:
      rows.clear()
    self.missing = 0.
    if not self.paired:
      return
    rows.append((stamp, slope*speed + self.turned, under))
    while stamp-rows[0][0] > self.TURN_S:
      rows.popleft()
    if stamp-rows[0][0] < .8*self.TURN_S or len(rows) < 12:
      return
    middle = sum(t for t, _, _ in rows)/len(rows)
    left_out = sum((t-middle)*h for t, h, _ in rows)/sum((t-middle)**2 for t, _, _ in rows)
    # While a bend builds or unwinds, the last second describes another road.
    bends = [bend for _, _, bend in rows] + [self.arcs[-1][1]*speed**2]
    steady = max(0., min(1., 2.-(max(bends)-min(bends))/self.TURN_STEADY))
    self.missing = steady*_bound(self.TURN_SHARE*left_out, self.TURN_MAX)

  def update(self, now, stamp, speed, wheel, offset, heading_speed, frames, *, trusted, restart, remember, push_limit, reference_shift=0.):
    if not self.arcs or self.arcs[-1][0] != stamp:
      if self.arcs and not 0. < stamp-self.arcs[-1][0] <= .15:
        self.arcs.clear()
      self.arcs.append((stamp, median(g.road_curvature for _, g, _ in list(frames)[-3:])))
    self.lead = .5*min(25., max(10., .8*speed))/speed
    under = self._fit(now-self.lead)*speed**2
    g = frames[-1][1]
    self.paired = trusted and g.condition == 'consistent' and g.max_line_std <= .15 and g.confidence >= .85
    elapsed = now-self.tick if self.tick is not None else None
    finite = all(map(isfinite, self.state))
    if restart or self.stamp is None or elapsed is None or not (.005 <= elapsed <= .30 and finite and isfinite(wheel)):
      keep = self.state[2]-self.under if elapsed is not None and 0. < elapsed <= remember and finite else 0.
      self.state[:] = offset, heading_speed, under+_bound(keep, push_limit), 0.
      # At acquisition the tangent and neutral are weakly identifiable.
      # Limit how much initial rate error can be assigned to either bias.
      self.covariance = np.diag([.03**2, .08**2, .05**2, .025**2])
      self.headings.clear()
      self.missing = 0.
    else:
      # After initialization a constant error in the arc fit cancels.
      self.state[2] = _bound(self.state[2] + under-self.under, self.NEUTRAL)
      turn = _bound(self.state[2]-wheel, .5)
      self.turned += elapsed*(wheel-self.state[2])
      self.state[0] += elapsed*self.state[1] + .5*turn*elapsed**2
      self.state[1] += elapsed*turn
      if self.stamp != stamp:
        # Translate position once for an independently verified target
        # shift. Preserve velocity and road bias before innovation.
        error = g.lane_offset - self.state[0]
        if trusted and reference_shift*error > 0.:
          self.state[0] += _bound(reference_shift, abs(error))
        self._correct(min(.15, max(.02, stamp-self.stamp)), speed, g, trusted)
        self._missing_turn(stamp, speed, g.lane_slope, under)
    # Use the far bend only with a full road fit on a continuous,
    # accurate pair. A missing measurement cannot extend the prediction.
    self.preview = None
    if trusted and speed > 25. and len(frames) >= 3:
      recent = list(frames)[-3:]
      if (all(g.condition == 'consistent' and g.max_line_std <= .15 and g.confidence >= .90 for _, g, _ in recent)
          and all(.01 <= b[0]-a[0] <= .075 for a, b in zip(recent, recent[1:]))):
        self.preview = median(b for _, _, b in recent)*speed**2
    self.tick, self.stamp, self.under = now, stamp, under
    return tuple(map(float, self.state))

  def predict(self, now, speed, previous, wheel, centering=0.):
    """Project past demands. A signed centering share bounds unobserved return motion."""
    commands = self.commands
    if commands and not 0. < now-commands[-1][0] <= .05:
      commands.clear()
    start = now-self.DELAY
    commands.append((now, previous*speed**2))
    while len(commands) > 1 and commands[1][0] <= start:
      commands.popleft()
    y, rate, neutral, _ = self.state
    neutral += self.missing
    change = (self._fit(now+self.DELAY-self.lead)-self._fit(now-self.lead))*speed**2
    at, demand = start, wheel
    responding = wheel
    latest = previous*speed**2
    # Only a steady arc identifies a difference between the delayed
    # command and wheel. As the fitted road acceleration changes by
    # .04 m/s² over the delay, fade that estimate to zero. Otherwise
    # wheel lag during an unwind can put the old turn back in the goal.
    delivered = 0.
    # Increase preview authority as the road fit grows from 20 to 25 m.
    support = max(0., min(1., (.8*speed-20.)/5.))
    if self.preview is not None and commands[0][0] <= start and neutral*wheel > 0. and neutral*(neutral+change) > 0.:
      steady = min(support, (abs(neutral)-.25)/.30, (.24-abs(wheel-neutral))/.12, (.04-abs(change))/.04)
      delivered = max(0., steady)*_bound(wheel-commands[0][1], .10)
    for stamp, value in commands:
      if stamp > at:
        dt = stamp-at
        fraction = (at+.5*dt-start)/self.DELAY
        road = neutral + fraction*change
        turn = road - demand - delivered
        if centering:
          # Forecast from the measured wheel toward the latest request.
          # Only discount an unobserved return toward center, preserving
          # the road term and the forecast when the wheel is already there.
          step = (latest-responding)*dt/self.WHEEL_LAG
          expected = responding + .5*step
          responding += step
          if centering*turn < 0. and abs(turn) > abs(road):
            shortfall = demand+delivered-expected
            if centering*shortfall > 0.:
              turn += abs(centering)*_bound(shortfall, abs(turn)-abs(road))
        turn = _bound(turn, .5)
        y += dt*rate + .5*turn*dt*dt
        rate += dt*turn
        at = stamp
      demand = value
    if self.paired:
      # The wheel answers later than the projected delay. Ask now for the
      # bend that will be under the car when it does.
      then = now+self.DELAY-self.lead
      change += (self._fit(then+self.AHEAD)-self._fit(then))*speed**2
    goal = neutral + change - delivered
    # When the approaching arc is already relaxing, unwind toward
    # the farther fit. Never turn across zero or exceed the measured
    # change during the steering delay.
    if self.preview is not None and goal*neutral > 0. and neutral*change < 0. and change*(self.preview-goal) > 0.:
      share = min(support, max(0., (abs(change)-.08)/.10))
      goal += share*_bound(self.preview-goal, min(abs(change), abs(goal)))
    return float(y), float(rate), float(goal)
