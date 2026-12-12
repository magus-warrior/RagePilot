from types import SimpleNamespace as NS
import pytest

from openpilot.selfdrive.frogpilot.centering_shadow import CenteringShadow
from openpilot.selfdrive.frogpilot.driver_choice import DriverChoice, nav_cue, wide_lane


def scene(side=1):
  def line(y):
    return NS(x=[0., 5., 10., 15., 30.], y=[y]*5)
  return NS(laneLines=[None, line(-1.8+.25*side), line(1.8+.25*side)], laneLineProbs=[0., .96, .96],
            laneLineStds=[0., .1, .1], position=line(0.), meta=NS(laneChangeState='off', turnDirection='none'))


def tick(c, m, i, **updates):
  m.frameId = i
  return c.update(m, **dict(dict(now=1+i*.05, model_time=1+i*.05, speed=15., curvature=0., model_valid=True,
                                 active=True, override=False, blinker=False, limited=False), **updates))


def test_mirrored_preview_and_single_line_expiry():
  a, b = CenteringShadow(), CenteringShadow()
  l, r = scene(), scene(-1)
  for i in range(50):
    if i == 24:
      l.laneLineProbs[2] = r.laneLineProbs[1] = .1
    x, y = tick(a, l, i), tick(b, r, i)
    assert x['shift_right_m'] == -y['shift_right_m']
    if i in (22, 25):
      assert x['shift_right_m'] > 0
  assert x['shift_right_m'] == 0


@pytest.mark.parametrize('change', [dict(blinker=True), dict(override=True), dict(limited=True), dict(model_valid=False),
                                   dict(active=False), dict(curvature=.005), dict(speed=float('nan'))])
def test_cancel(change):
  s, m = CenteringShadow(), scene()
  for i in range(20):
    tick(s, m, i)
  assert tick(s, m, 20, **change)['shift_right_m'] == 0


@pytest.mark.parametrize('cue,torque,expected', [
  (('exit', 'right'), -1, 'take'), (('exit', 'right'), 1, 'stay'), (('fork', 'left'), 1, 'take'),
  (('width', 'center'), 1, 'left'), (('width', 'center'), -1, 'right'), (('width', 'center'), 0, 'center'),
  (('exit', 'right'), 0, 'stay')])
def test_choice(cue, torque, expected):
  d = DriverChoice()
  for i in range(75):
    x = d.update(i*.05, cue, bool(torque and 12 <= i < 16), torque)
  assert x['preference'] == expected
  assert d.update(3.75, None, False, 0.) is None


def test_hold_and_conflict():
  for reverse in [True, False]:
    d = DriverChoice()
    for i in range(25):
      x = d.update(i*.05, ('fork','right'), i >= 9, -1 if reverse and i > 10 else 1)
    assert x['preference'] == 'cancelled'


def test_cues():
  m = scene()
  m.laneLines[2].y = [2.05, 2.18, 2.34, 2.48, 2.48]
  assert wide_lane(m)
  m.laneLineProbs[1] = .1
  assert not wide_lane(m)
  n = NS(maneuverType='off ramp', maneuverModifier='slight right', maneuverDistance=120.)
  assert nav_cue(n, 20.) == ('exit', 'right')
  n.maneuverModifier = 'straight'
  assert nav_cue(n, 20.) is None


@pytest.mark.parametrize('kind,modifier,valid,widen,expected', [
  ('off ramp','right',True,True,'exit'), ('fork','left',True,True,'fork'),
  ('fork','straight',True,True,None), ('off ramp','right',False,False,None),
  ('','',False,True,'width'), ('','',False,False,None)])
def test_scenario(kind, modifier, valid, widen, expected):
  class Reader(dict):
    pass
  d, m = DriverChoice(), scene()
  if widen:
    m.laneLines[2].y = [2.05, 2.18, 2.34, 2.48, 2.48]
  s = Reader(modelV2=m, carControl=NS(latActive=True), frogpilotCarState=None,
             navInstruction=NS(maneuverType=kind, maneuverModifier=modifier, maneuverDistance=150.))
  s.alive = {k: True for k in s}
  s.valid = dict(s.alive, navInstruction=valid)
  cs = NS(canValid=True, vEgo=20., leftBlinker=False, rightBlinker=False, brakePressed=False)
  for i in range(76):
    now = 10+i*.05
    s.logMonoTime = {k: int((now-.01)*1e9) for k in s}
    cs.steeringPressed = 12 <= i < 16
    cs.steeringTorque = -1 if cs.steeringPressed else 0
    result = d.observe(s, cs, now)
  assert (result and result['kind']) == expected
  if expected:
    assert result['preference'] == {'exit':'take', 'fork':'stay', 'width':'right'}[expected]
