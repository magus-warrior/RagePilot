"""Aggressive closes an opened gap on a steady radar lead at the profile's pace."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import COMFORT_BRAKE, N
from openpilot.selfdrive.frogpilot.tests.test_camry_freeway_following import freeway_case
from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import plan


def radar_lead(**changes):
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=7, dRel=45., yRel=0., vLead=14., vRel=-1.5,
                         aLeadK=0., modelProb=1.)
  for key, value in changes.items():
    setattr(lead, key, value)
  return lead


def reduction(lead, ego=15.5, lead_speed=14., brake=5.):
  return long_mpc.closing_surplus_reduction(lead, np.full(N+1, ego), np.full(N+1, lead_speed), brake)


def test_matched_speed_gap_is_unchanged():
  np.testing.assert_array_equal(reduction(radar_lead(vRel=0.), ego=20., lead_speed=20.), 0.)
  # A lead pulling away never shortens the reference.
  np.testing.assert_array_equal(reduction(radar_lead(vRel=2.), ego=20., lead_speed=22.), 0.)


def test_closing_speed_is_valued_at_the_closing_brake():
  ego, lead_speed = 15.5, 14.
  stock = (ego**2 - lead_speed**2) / (2. * COMFORT_BRAKE)
  np.testing.assert_allclose(reduction(radar_lead()), stock - (ego**2 - lead_speed**2) / (2. * 5.))
  # 6.6 s of closing speed in the stock reference at these speeds, 3.3 s here.
  assert stock / (ego - lead_speed) == pytest.approx(5.9)
  assert (stock - reduction(radar_lead())[0]) / (ego - lead_speed) == pytest.approx(2.95)


@pytest.mark.parametrize('changes', [dict(aLeadK=-.6), dict(aLeadK=-3.), dict(radar=False), dict(status=False), dict(radarTrackId=-1),
                                     dict(modelProb=.9), dict(yRel=1.2), dict(dRel=0.), dict(vRel=float('nan'))])
def test_braking_or_unverified_lead_keeps_the_stock_reference(changes):
  np.testing.assert_array_equal(reduction(radar_lead(**changes)), 0.)


def test_stock_reference_returns_for_a_braking_lead_and_a_fast_approach():
  full = reduction(radar_lead())[0]
  assert 0. < reduction(radar_lead(aLeadK=-.45))[0] < full
  assert reduction(radar_lead(), ego=21., lead_speed=14.)[0] == 0.      # 7 m/s of closing
  partial = reduction(radar_lead(), ego=19.5, lead_speed=14.)[0]       # 5.5 m/s of closing
  whole = (19.5**2 - 14.**2) * (1. / (2. * COMFORT_BRAKE) - 1. / 10.)
  assert partial == pytest.approx(.5 * whole)
  np.testing.assert_array_equal(reduction(radar_lead(), brake=COMFORT_BRAKE), 0.)


def test_closing_brake_eases_to_the_vehicle_limit_at_freeway_speed():
  assert long_mpc.closing_brake_at(10.) == 5.
  assert long_mpc.closing_brake_at(15.) == 5.
  assert long_mpc.closing_brake_at(21.) == pytest.approx(4.25)
  assert long_mpc.closing_brake_at(27.) == 3.5
  assert long_mpc.closing_brake_at(35.) == 3.5


def closing_case(tmp_path, monkeypatch, personality='aggressive'):
  """28 m/s, 1 m/s of closing speed on a steady lead 14 m beyond the profile gap."""
  p, sm, flags = freeway_case(tmp_path)
  sm['controlsState'].personality = personality
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 48., 27., -1., 0.
  sm['radarState'].mdMonoTime = 950_000_000
  return p, sm, flags


def brakes_seen(monkeypatch):
  seen = []
  original = lp.LongitudinalMpc.update
  def record(self, *args, **kwargs):
    seen.append(kwargs.get('closing_brake', 0.))
    return original(self, *args, **kwargs)
  monkeypatch.setattr(lp.LongitudinalMpc, 'update', record)
  return seen


def test_aggressive_planner_requests_more_when_closing_an_opened_gap(tmp_path, monkeypatch):
  results = {}
  for name, enabled in (('stock', False), ('closing', True)):
    with monkeypatch.context() as m:
      if not enabled:
        m.setattr(lp, 'closing_brake_at', lambda speed: COMFORT_BRAKE)
      p, sm, flags = closing_case(tmp_path, m)
      for index in range(40):
        sm['radarState'].mdMonoTime = 950_000_000 + index*50_000_000
        plan(p, sm, flags, m, index)
      results[name] = p.a_desired
  # The same range and closing speed: the stock reference is already easing off.
  assert results['closing'] > results['stock'] + .05


@pytest.mark.parametrize('personality', ['standard', 'relaxed'])
def test_other_profiles_never_use_the_closing_law(tmp_path, monkeypatch, personality):
  seen = brakes_seen(monkeypatch)
  monkeypatch.setattr(long_mpc, 'closing_surplus_reduction', lambda *args: pytest.fail('closing law used'))
  p, sm, flags = closing_case(tmp_path, monkeypatch, personality)
  for index in range(3):
    plan(p, sm, flags, monkeypatch, index)
  assert seen == [0., 0., 0.]


@pytest.mark.parametrize('case', ['active', 'model_brake', 'model_firm', 'model_stop', 'gas', 'brake', 'override', 'blinker',
                                  'radar_error', 'experimental', 'lane_change'])
def test_handover_to_the_stock_reference(tmp_path, monkeypatch, case):
  seen = brakes_seen(monkeypatch)
  p, sm, flags = closing_case(tmp_path, monkeypatch)
  cs, model = sm['carState'], sm['modelV2']
  if case == 'model_brake': model.action.desiredAcceleration = -1.5
  if case == 'model_firm': model.action.desiredAcceleration = -1.25
  if case == 'model_stop': model.action.shouldStop = True
  if case == 'gas': cs.gasPressed = True
  if case == 'brake': cs.brakePressed = True
  if case == 'override': cs.steeringPressed = True
  if case == 'blinker': cs.leftBlinker = True
  if case == 'radar_error': sm['radarState'].radarErrors = ['fault']
  if case == 'experimental': sm['controlsState'].experimentalMode = True
  if case == 'lane_change': model.meta.laneChangeState = 'laneChangeStarting'
  plan(p, sm, flags, monkeypatch, 0)
  expected = long_mpc.closing_brake_at(28.)
  if case == 'active':
    assert seen == [pytest.approx(expected)] and expected > COMFORT_BRAKE
  elif case == 'model_firm':
    assert seen == [pytest.approx((COMFORT_BRAKE + expected) / 2.)]
  elif case == 'model_brake':
    assert seen == [COMFORT_BRAKE]     # no reduction at the stock value
  else:
    assert seen == [0.]
