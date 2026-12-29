"""Confidence dips on an established pair follow the measured lines, not the probability alone."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


def run(monkeypatch, side, edit, frames=20, driver=False, stale=False):
  """Thirty clean camera frames, then edit(model, frames into the dip). Returns the exit in frames, or None."""
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 18.
  for i in range(5*(30+frames)):
    frame = i//5
    m = lane(frame, .04, width=3.25)
    if frame >= 30:
      m.laneLineProbs[3-side] = .88
      edit(m, frame-30)
      cs.steeringPressed = driver
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, stale=frame >= 30 and stale)
    record(c, i)
    ref = c.camry_lane
    if i == 149:
      assert ref.active and ref.weight == 1.
      trusted = ref.trusted_at
    if i >= 150 and not ref.active:
      return frame-30, ref
    if frame >= 31 and m.laneLineProbs[side] < .80:
      assert ref.trusted_at == trusted, 'a dip must never renew trust'
  assert ref.runs == 1
  return None, ref


def move(m, side, near, far=None):
  """Move one line outward."""
  edge, sign = m.laneLines[side], 1 if side == 2 else -1
  edge.y = [y+sign*(near if far is None else near+(far-near)*min(1., x/25.)) for x, y in zip(edge.x, edge.y)]


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('low, std, other', [(.79, .05, .88), (.749, .05, .88), (.62, .05, .88), (.70, .14, .88),
                                             (.72, .05, .76), (.70, .30, .95)])
def test_shallow_dip_keeps_the_pair(monkeypatch, side, low, std, other):
  def dip(m, n):
    if n < 10:
      m.laneLineProbs[side], m.laneLineProbs[3-side], m.laneLineStds[side] = low, other, std
    else:
      m.laneLineProbs[1] = m.laneLineProbs[2] = .95
  ended, ref = run(monkeypatch, side, dip)
  assert ended is None and ref.weight == 1. and ref.hysteresis is None


@pytest.mark.parametrize('side', [1, 2])
def test_dip_has_a_time_limit(monkeypatch, side):
  def dip(m, n):
    m.laneLineProbs[side] = .70
  ended, ref = run(monkeypatch, side, dip, frames=30)
  assert ended is not None and 17 <= ended <= 21


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('case', ['both_weak', 'both_uncertain', 'jump', 'preview', 'driver', 'feedback'])
def test_contradicted_dip_releases(monkeypatch, side, case):
  def dip(m, n):
    m.laneLineProbs[side] = .70
    if case == 'both_weak':
      m.laneLineProbs[1] = m.laneLineProbs[2] = .68
    elif case == 'both_uncertain':
      m.laneLineStds[1] = m.laneLineStds[2] = .20
    elif case == 'jump':
      move(m, side, .12)
    elif case == 'preview':
      move(m, side, 0., .09)
  ended, _ = run(monkeypatch, side, dip, driver=case == 'driver', stale=case == 'feedback')
  assert ended is not None and ended <= 1


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('spread', [0., .01])
def test_split_during_a_dip_releases(monkeypatch, side, spread):
  # One line moves out 2 cm per frame. The trusted width stays fixed
  # through the dip, so the moving line cannot become its own baseline.
  def split(m, n):
    m.laneLineProbs[side] = .70
    move(m, side, .02*(n+1), .02*(n+1)+spread*(n+1))
  ended, _ = run(monkeypatch, side, split)
  assert ended is not None and ended <= 6
