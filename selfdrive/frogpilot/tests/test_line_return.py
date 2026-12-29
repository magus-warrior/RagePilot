from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.frogpilot.tests.test_camry_lane_reference import setup, tick, record, lane
from openpilot.selfdrive.frogpilot.tests.test_wide_lane import measured_lane, scene, step


def road(i, gap, side=1, far=2.55, p=.96, q=.24, k=.0025, drift=0.):
  def line(y):
    xs = list(range(21))
    return NS(x=xs, y=[y-.04+.5*k*x*x-side*drift*x for x in xs])
  left, right = (gap, far) if side==1 else (far, gap)
  return NS(frameId=i//5, laneLines=[None, line(-left), line(right)], laneLineStds=[.1]*3,
            laneLineProbs=[0., p, q] if side==1 else [0., q, p], roadEdges=[line(-left-.7), line(right+.7)],
            roadEdgeStds=[.15, .15], position=line(.04), meta=NS(laneChangeState='off', turnDirection='none'),
            action=NS(desiredCurvature=k))


def drive(mp, c, cs, i, m, **kwargs):
  c.curvature=m.action.desiredCurvature
  c.desired_curvature=tick(mp,c,cs,i,m,**kwargs)
  record(c,i)
  return c.desired_curvature-m.action.desiredCurvature


def gap(i):
  return min(1.86,1.70+max(0,i//5-24)*.02)


@pytest.mark.parametrize('side',[-1,1])
@pytest.mark.parametrize('k',[0.,.0037,-.0037])
@pytest.mark.parametrize('weak',[.02,.28])
def test_establish_then_return_on_both_bends(monkeypatch,side,k,weak):
  c,cs=setup()
  cs.vEgo=9.
  values=[]
  for i in range(330):
    m=road(i,gap(i),side,k=k,q=weak)
    values.append(-side*drive(monkeypatch,c,cs,i,m)*81.)
    assert not c.camry_lane.active and not c.starpilot_path_recovery.feedback.midpoint_active
  assert 175<=next(i for i,x in enumerate(values) if x>0.)<=190
  assert .025<max(values)<=.060001
  assert not any(values[-20:]) and c.camry_lane.line_return.spent
  for i in range(330,410):
    assert not drive(monkeypatch,c,cs,i,road(i,1.98,side,k=k,q=weak))


@pytest.mark.parametrize('case',['highway','normal','brief','missing_narrow','both','weak','faded','dip','minor','peel','jump','edge','bend','stale','no_map'])
def test_normal_lane_and_false_positives(monkeypatch,case):
  c,cs=setup()
  cs.vEgo=27. if case=='highway' else 10.
  if case=='no_map':c.no_junction_until=0.
  for i in range(250):
    m=road(i,min(gap(i),1.78) if case=='minor' else gap(i))
    if case=='normal':m=road(i,gap(i),far=1.8)
    if case=='missing_narrow':m=road(i,gap(i),far=1.8,q=.01)
    if case=='brief' and i<165:m=road(i,1.7,far=1.8)
    if case=='both':m.laneLineProbs[2]=.97
    if case=='weak':m.laneLineProbs[1]=.46
    if case=='faded':m.laneLineProbs[2]=.56
    if case=='dip' and not 130<=i<170:m.laneLineProbs[2]=.90
    if case=='peel':m.laneLines[1].y[-6]-=.32
    if case=='jump':m=road(i,1.7 if i<135 else 1.94)
    if case=='edge':m.roadEdgeStds[0]=.8
    if case=='bend':m.action.desiredCurvature=-.003
    drive(monkeypatch,c,cs,i,m,stale=case=='stale')
    assert not c.camry_lane.line_return.ticks


@pytest.mark.parametrize('warning', ['leftBlindspot', 'rightBlindspot'])
@pytest.mark.parametrize('onset', [0, 210])
def test_blind_spot_does_not_change_return(monkeypatch, warning, onset):
  def requests(busy):
    c, cs = setup()
    cs.vEgo = 11.
    values = []
    for i in range(250):
      setattr(cs, warning, busy and i >= onset)
      values.append(drive(monkeypatch, c, cs, i, road(i, gap(i))))
    return values
  clear = requests(False)
  assert clear[210] < 0.
  assert requests(True) == clear


@pytest.mark.parametrize('cause',['pressure','pedal','gas','unknown','indicator','lane_change','turn','fault',
                                  'near','stale','miss','split','jump','repeated','age','invalid','converging','two_lines'])
def test_no_residual_return(monkeypatch,cause):
  c,cs=setup()
  cs.vEgo=11.
  for i in range(210):
    value=drive(monkeypatch,c,cs,i,road(i,gap(i)))
  assert value<0.
  m=road(210,1.86)
  flag={'pressure':'steeringPressed','pedal':'brakePressed','gas':'gasPressed','indicator':'leftBlinker',
        'fault':'steerFaultPermanent'}.get(cause)
  if flag:setattr(cs,flag,True)
  if cause=='unknown':m.laneLineProbs[1]=.60
  if cause=='lane_change':m.meta.laneChangeState='preLaneChange'
  if cause=='turn':m.meta.turnDirection='left'
  if cause=='near':m=road(210,1.83,far=1.82)
  if cause=='split':c.no_junction_until=0.
  if cause=='jump':m.frameId+=2
  if cause=='repeated':m.frameId-=1
  if cause=='age':cs.vEgo=15.
  if cause=='invalid':m.laneLines[1].y[2]=float('nan')
  if cause=='converging':m=road(210,1.81,drift=-.019)
  if cause=='two_lines':m=lane(42,width=3.4,offset=0.)
  assert not drive(monkeypatch,c,cs,210,m,stale=cause=='stale',returned=24 if cause=='miss' else 0)
  assert not c.camry_lane.line_return.trim
  if cause=='two_lines':
    for i in range(211,270):
      assert drive(monkeypatch,c,cs,i,lane(i//5,width=3.4,offset=0.)) == pytest.approx(0., abs=1e-15)
      assert not c.camry_lane.line_return.trim and not c.camry_lane.line_return.frames
    assert c.camry_lane.active and c.camry_lane.runs==1


@pytest.mark.parametrize('side',[-1,1])
@pytest.mark.parametrize('case',['ok','expired','one','unconfirmed','weak_geometry','signal','split','highway','narrow'])
def test_weak_pair_can_only_finish_a_recent_offer(monkeypatch,side,case):
  r=measured_lane()
  for i in range(310):
    m=scene(0)
    if case=='unconfirmed' or 50<=i<(130 if case=='expired' else 90):
      m.laneLineProbs[1:3]=[.50,.52 if case!='one' else .98]
      if case=='weak_geometry':m.laneLineStds[1]=.31
      if case=='narrow':m=scene(0,width=3.4)
    out=step(r,m,i,75.*side if 55<=i<70 else 0.,lane_first=True,speed=24. if case=='highway' else 10.,
             clearance_allowed=case!='split' or i!=60,blinker=case=='signal' and i==60)
    if i<150:
      assert not out and not r.wide_target
    if case=='ok' and i==78:
      assert r.wide.prompt_only and not r.wide.ready and r.wide.side==side
    if case!='ok':assert not out
  if case=='ok':
    assert r.wide.side==side and side*out<0.
  else:
    assert not r.wide.side


def test_return_does_not_load_integrator_or_rearm_on_noise(monkeypatch):
  c, cs = setup()
  cs.vEgo = 11.
  for i in range(210):
    drive(monkeypatch, c, cs, i, road(i, gap(i)))
  follow = c.camry_lane.line_return
  assert follow.trim > 0. and follow.goal == pytest.approx(1.76)
  pid = NS(i=.012)
  assert c.camry_lane.finish(.03, 0., None, c.starpilot_path_recovery, pid, .011) == .03
  assert pid.i == .011
  for i in range(210, 235):
    assert drive(monkeypatch, c, cs, i, road(i, 1.79)) < 0.
  for i in range(235, 375):
    assert not drive(monkeypatch, c, cs, i, road(i, 1.75 if i<255 else 1.82))
    assert follow.spent
  assert not follow.trim


@pytest.mark.parametrize('defect', ['short','missing','edge','invalid','far_edge','near_angle','conflicting_model','too_fast'])
def test_unsupported_wide_geometry(monkeypatch, defect):
  c, cs = setup()
  cs.vEgo = 11.
  for i in range(212):
    m = road(i, gap(i))
    if defect == 'short': m.laneLines[1].x.pop()
    if defect == 'missing': m.roadEdges.clear()
    if defect == 'edge': m.roadEdges[0].y[10] += .23
    if defect == 'invalid': m.laneLineStds[1] = float('nan')
    if defect == 'far_edge': m.roadEdgeStds[1] = .89
    if defect == 'near_angle': m.laneLines[1].y[5] += .065
    if defect == 'conflicting_model': m.action.desiredCurvature = -.003
    if defect == 'too_fast': cs.vEgo = 15.
    assert not drive(monkeypatch, c, cs, i, m)
  assert not c.camry_lane.line_return.ticks
