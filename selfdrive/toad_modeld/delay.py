"""Bounded optional use of a fresh, confident learned steering delay."""
import math
import json
import time
from pathlib import Path

from openpilot.selfdrive.frogpilot.toadpilot import TOADPILOT_FINGERPRINT


class DelaySelector:
  def __init__(self, fallback):
    self.fallback = float(fallback)
    self.current = self.fallback

  @classmethod
  def for_model(cls, car_params):
    delay = car_params.steerActuatorDelay
    # The FrogPilot Camry torque port and the delay publisher both add 0.2 s
    # before any model smoothing or camera-frame timing is accounted for.
    if (car_params.carName == 'toyota' and car_params.carFingerprint == TOADPILOT_FINGERPRINT and
        car_params.steerControlType != 'angle' and car_params.lateralTuning.which() == 'torque'):
      delay += 0.2
    return cls(delay)

  def update(self, enabled, estimate, valid, age, dt=0.05):
    if not enabled:
      self.current = self.fallback
      return self.current
    target = self.fallback
    if (valid and math.isfinite(age) and 0 <= age <= 1.0 and estimate is not None and
        str(estimate.status) == 'estimated' and estimate.version == 1 and
        estimate.validBlocks >= 5 and estimate.calPerc == 100 and
        math.isfinite(estimate.lateralDelay) and 0.15 <= estimate.lateralDelay <= 0.65 and
        math.isfinite(estimate.lateralDelayEstimateStd) and 0 <= estimate.lateralDelayEstimateStd <= 0.1):
      target = float(estimate.lateralDelay)
    # At 20 Hz, at most 0.1 seconds of horizon change per second.
    step = 0.1 * dt if math.isfinite(dt) and 0 < dt <= 0.05 else 0.0
    self.current += max(-step, min(step, target - self.current))
    return self.current


def read_status(path=Path('/dev/shm/toadpilot_lateral_delay.json')):
  try:
    data = json.loads(path.read_text())
    if (not isinstance(data, dict) or data.get('valid') is not True or
        data.get('status') not in ('unestimated', 'estimated', 'invalid') or
        type(data.get('progress')) is not int or not 0 <= data['progress'] <= 100 or
        type(data.get('delay')) not in (int, float) or not math.isfinite(data['delay']) or
        not 0 <= data['delay'] <= 1 or
        type(data.get('updated')) not in (int, float) or not 0 <= time.time() - data['updated'] <= 3):
      return {}
    return data
  except (OSError, ValueError, TypeError):
    return {}
