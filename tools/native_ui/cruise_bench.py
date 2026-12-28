"""Wall-power experiment. Synthetic Camry messages only. No vehicle I/O."""
from types import SimpleNamespace
import math

from cereal import car
from openpilot.common.conversions import Conversions as CV
from openpilot.selfdrive.controls.lib.drive_helpers import VCruiseHelper, V_CRUISE_MIN, V_CRUISE_MAX


class CamryBench:
  def __init__(self, stock_mph=60, max_mph=50):
    self.helper = VCruiseHelper(car.CarParams.new_message(carName='toyota', pcmCruise=True,
                                                         openpilotLongitudinalControl=True))
    self.cs = car.CarState.new_message(canValid=True, vEgo=20.)
    self.cs.cruiseState.enabled = self.cs.cruiseState.available = True
    self.cs.cruiseState.speed = self.cs.cruiseState.speedCluster = stock_mph * CV.MPH_TO_MS
    self.options = SimpleNamespace(speed_limit_controller=True, custom_cruise_increase=1,
                                   custom_cruise_increase_long=5, set_speed_offset=0)
    self.sign = (round((max_mph - 5) * CV.MPH_TO_KPH, 1), round(max_mph * CV.MPH_TO_KPH, 1))
    self.manual = None
    self.source = "car"
    self.pending = None
    self.tick()

  def tick(self):
    cs, h = self.cs, self.helper
    stock = cs.cruiseState.speed
    active = (cs.canValid and cs.cruiseState.available and cs.cruiseState.enabled and
              math.isfinite(stock) and stock > 0 and not cs.standstill and not cs.cruiseState.standstill)
    changed = stock != getattr(self, 'stock', None)
    if not active or cs.buttonEvents or cs.brakePressed or cs.gasPressed or changed:
      self.pending = None
    wheel = any(e.pressed and str(e.type) in ('accelCruise', 'decelCruise') for e in cs.buttonEvents)
    if not cs.cruiseState.enabled or not cs.cruiseState.available:
      self.manual, self.source = None, "car"
    elif self.options.speed_limit_controller:
      self.manual, self.source = None, "controller"
    elif wheel or changed or self.manual is None:
      self.manual, self.source = None, "car"
    self.stock = stock
    h.update_v_cruise(cs, active, False, False, self.options, self.sign)
    if self.manual is not None and not self.options.speed_limit_controller:
      # Experimental independent MAX only in this synthetic harness.
      h.v_cruise_kph = h.v_cruise_cluster_kph = self.manual
    return active and not (cs.gasPressed or cs.brakePressed or cs.buttonEvents)

  def request(self, speed, unit, now):
    self.pending = None
    if type(speed) is not int or unit not in ('mph', 'km/h') or not self.tick():
      return 'rejected'
    target = round(speed * (CV.MPH_TO_KPH if unit == 'mph' else 1.), 1)
    if not V_CRUISE_MIN <= target <= V_CRUISE_MAX:
      return 'rejected'
    phase = 'disable' if self.options.speed_limit_controller else 'set'
    self.pending = phase, target, self.helper.v_cruise_kph, now + 8.
    return phase

  def answer(self, yes, now):
    self.tick()
    pending, self.pending = self.pending, None
    if not pending or yes is not True:
      return 'cancelled'
    phase, target, previous, expires = pending
    if now >= expires or self.helper.v_cruise_kph != previous or (phase == 'disable') != self.options.speed_limit_controller:
      return 'cancelled'
    if phase == 'disable':
      self.manual, self.source = previous, "hold"
      self.options.speed_limit_controller = False
      self.tick()
      self.pending = 'set', target, previous, now + 8.
      return 'set'
    self.manual, self.source = target, "voice"
    self.tick()
    return 'applied' if self.helper.v_cruise_kph == target else 'failed'
