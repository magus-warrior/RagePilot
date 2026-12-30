"""Estimate midpoint offset, drift, neutral acceleration and camera heading error."""
from collections import deque
from math import isfinite
from statistics import median

import numpy as np

from openpilot.selfdrive.toad_modeld.camry_lane_reference import _bound


class ApexObserver:
  # Offset and rate point left. Lateral acceleration points right.
  DELAY = .25
  H = np.array([[1., 0., 0., 0.], [0., 1., 0., 1.]])
  Q = np.diag([0., .018**2, .004**2, .002**2])
  IDENTITY = np.eye(4)

  def __init__(self):
    self.arcs = deque(maxlen=40)
    self.commands = deque(maxlen=80)
    self.state = np.zeros(4)
    self.covariance = np.eye(4)
    self.under = self.lead = 0.
    self.tick = self.stamp = None

  def clear_history(self):
    # A new acquisition can remember the bounded road bias for the same
    # interval as v67, but cannot replay commands from the preceding run.
    self.arcs.clear()
    self.commands.clear()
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

  def update(self, now, stamp, speed, wheel, offset, heading_speed, frames, *, trusted, restart, remember, push_limit):
    if not self.arcs or self.arcs[-1][0] != stamp:
      if self.arcs and not 0. < stamp-self.arcs[-1][0] <= .15:
        self.arcs.clear()
      self.arcs.append((stamp, median(g.road_curvature for _, g, _ in list(frames)[-3:])))
    self.lead = .5*min(25., max(10., .8*speed))/speed
    under = self._fit(now-self.lead)*speed**2
    elapsed = now-self.tick if self.tick is not None else None
    finite = all(map(isfinite, self.state))
    if restart or self.stamp is None or elapsed is None or not (.005 <= elapsed <= .30 and finite and isfinite(wheel)):
      keep = self.state[2]-self.under if elapsed is not None and 0. < elapsed <= remember and finite else 0.
      self.state[:] = offset, heading_speed, under+_bound(keep, push_limit), 0.
      # At acquisition the tangent and neutral are weakly identifiable.
      # Limit how much initial rate error can be assigned to either bias.
      self.covariance = np.diag([.03**2, .08**2, .05**2, .025**2])
    else:
      # After initialization a constant error in the arc fit cancels.
      self.state[2] = _bound(self.state[2] + under-self.under, 1.)
      turn = _bound(self.state[2]-wheel, .5)
      self.state[0] += elapsed*self.state[1] + .5*turn*elapsed**2
      self.state[1] += elapsed*turn
      if self.stamp != stamp:
        self._correct(min(.15, max(.02, stamp-self.stamp)), speed, frames[-1][1], trusted)
    self.tick, self.stamp, self.under = now, stamp, under
    return tuple(map(float, self.state))

  def predict(self, now, speed, previous, wheel):
    """Project the response to requests that have already left the planner."""
    commands = self.commands
    if commands and not 0. < now-commands[-1][0] <= .05:
      commands.clear()
    start = now-self.DELAY
    commands.append((now, previous*speed**2))
    while len(commands) > 1 and commands[1][0] <= start:
      commands.popleft()
    y, rate, neutral, _ = self.state
    change = (self._fit(now+self.DELAY-self.lead)-self._fit(now-self.lead))*speed**2
    at, demand = start, wheel
    for stamp, value in commands:
      if stamp > at:
        dt = stamp-at
        fraction = (at+.5*dt-start)/self.DELAY
        turn = _bound(neutral + fraction*change - demand, .5)
        y += dt*rate + .5*turn*dt*dt
        rate += dt*turn
        at = stamp
      demand = value
    return float(y), float(rate), float(neutral + change)
