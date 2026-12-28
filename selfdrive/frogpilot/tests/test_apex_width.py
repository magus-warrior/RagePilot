import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import LaneMidpointController
from openpilot.selfdrive.frogpilot.tests import test_camry_lane_reference as camry


def run_widths(monkeypatch, widths, side=0., veto=None, weights=None):
  c, cs = camry.setup()
  c.camry_lane = lane = LaneMidpointController()
  cs.vEgo = 30.
  reasons = []
  for i in range(len(widths)*5):
    frame = i//5
    width = widths[frame]
    model = camry.lane(frame, .04 + side*(width-3.4)/2, width=width)
    last = frame == len(widths)-1
    cs.steeringPressed = last and veto == 'driver'
    if last and veto == 'confidence':
      model.laneLineProbs[1] = .3
    camry.tick(monkeypatch, c, cs, i, model, stale=last and veto == 'feedback')
    camry.record(c, i)
    reasons.append(lane.reason)
    if weights is not None:
      weights.append(lane.weight)
  return reasons


def test_parallel_paint_jitter(monkeypatch):
  widths = [3.4]*30 + [3.3, 3.4, 3.5, 3.4]*4 + [3.4]*10
  reasons = run_widths(monkeypatch, widths)
  assert set(reasons[145:]) == {'lane'}


@pytest.mark.parametrize('side', [-1, 1])
def test_brief_opening_that_returns_keeps_tracking(monkeypatch, side):
  widths, weights = [3.4]*30 + [3.47, 3.54, 3.54, 3.54, 3.47, 3.4, 3.4], []
  reasons = run_widths(monkeypatch, widths, side, weights=weights)
  assert set(reasons[145:]) <= {'lane', 'paint_gap'}
  assert reasons[-1] == 'lane' and min(weights[145:]) == 1.


@pytest.mark.parametrize('side', [-1, 1])
def test_sustained_split(monkeypatch, side):
  reasons = run_widths(monkeypatch, [3.4]*30 + [3.4+.01*i for i in range(1, 23)], side)
  assert reasons[-1] == 'changing_width'


@pytest.mark.parametrize('veto', ['driver', 'confidence', 'feedback'])
def test_jitter_yields_immediately(monkeypatch, veto):
  reasons = run_widths(monkeypatch, [3.4]*30 + [3.3, 3.4, 3.5, 3.4], veto=veto)
  assert reasons[-6] == 'lane'
  assert 'lane' not in reasons[-5:]


@pytest.mark.parametrize('side', [-1, 1])
def test_unstable_midpoint_still_releases(monkeypatch, side):
  reasons = run_widths(monkeypatch, [3.4]*30 + [3.3, 3.4, 3.5], side)
  assert reasons[-1] == 'width'


def test_no_acquisition_on_jitter(monkeypatch):
  reasons = run_widths(monkeypatch, [3.3, 3.4, 3.5, 3.4]*5)
  assert 'lane' not in reasons


def test_width_reentry_uses_existing_eight_frame_window(monkeypatch):
  # Each excursion leaves only a few clear frames before the next veto.
  pulse = [3.3, 3.4, 3.5] + [3.4]*7
  reasons = run_widths(monkeypatch, [3.4]*30 + pulse*3 + [3.4]*10, side=1.)
  assert reasons[159] == 'lane'
  assert reasons[160] == 'width'
  for start in (160, 210, 260):
    assert reasons[start:start+30] == ['width']*30
    assert reasons[start+30] == 'lane'
  assert reasons[-1] == 'lane'


@pytest.mark.parametrize('side', [-1, 1])
def test_brief_narrow_reading_does_not_restart_full_tracking(monkeypatch, side):
  # An isolated dip at the old end of the two-second fork detector.
  widths = [3.41]*35 + [3.35]*4 + [3.41]*12 + [3.45]*12 + [3.50]*22
  weights = []
  reasons = run_widths(monkeypatch, widths, side=side, weights=weights)
  assert set(reasons[150:]) == {'lane'}
  assert min(weights[150:]) == 1.


@pytest.mark.parametrize('side', [-1, 1])
def test_narrow_reading_does_not_hide_sustained_opening(monkeypatch, side):
  widths = [3.41]*35 + [3.35]*4 + [3.41]*12 + [3.41+.005*i for i in range(1, 32)]
  reasons = run_widths(monkeypatch, widths, side=side)
  assert reasons[-1] == 'changing_width'


class Width:
  confidence, max_line_std, min_width_m, max_width_m = .97, .10, 3.4, 3.4

  def __init__(self, width, side=1.):
    self.lane_width, self.lane_offset = width, side*(width-3.4)/2


def watch(widths, side=1.):
  lane, states = LaneMidpointController(), []
  for frame, width in enumerate(widths):
    for _ in range(5):
      lane._watch_width(frame*.05, Width(width, side))
    states.append(lane.opening)
  return states


def ramp(rate, frames, start=3.4):
  return [start+rate*.05*i for i in range(1, frames+1)]


@pytest.mark.parametrize('side', [-1., 1.])
def test_separate_release_and_resume_thresholds(side):
  # Release past 12 cm of growth. Hovering at 10 cm neither releases nor resumes.
  widths = [3.4]*41 + ramp(.3, 14) + [3.42, 3.45]*5
  states = watch(widths, side)
  first = states.index(True)
  assert widths[first]-3.4 >= .12
  assert not states[-1]
  hover = watch([3.4]*41 + ramp(.3, 11) + [3.49, 3.53]*5, side)
  assert hover[-1]
  assert not any(watch([3.4]*41 + [3.47, 3.51]*10, side))


@pytest.mark.parametrize('side', [-1., 1.])
def test_wobble_to_a_width_already_seen_is_not_a_split(side):
  wobble = ([3.4]*10 + ramp(.06, 40) + ramp(-.06, 40, 3.52))*3
  assert not any(watch(wobble, side))
  # Past every remembered width it is a split again.
  assert watch(wobble + [3.4]*41 + ramp(.15, 41), side)[-1]


@pytest.mark.parametrize('side', [-1., 1.])
def test_paint_that_moves_once_and_stops_is_the_new_width(side):
  states = watch([3.4]*41 + [3.45, 3.50] + [3.53]*60 + ramp(.15, 30, 3.53), side)
  assert sum(states[:103]) <= 10 and not any(states[55:103])
  assert states[-1]


def fade(monkeypatch, weak, *, veto=None, line=2, prob=.4, frames=70):
  c, cs = camry.setup()
  c.camry_lane = lane = LaneMidpointController()
  cs.vEgo, rows = 20., []
  for i in range(frames*5):
    frame = i//5
    # The model wants to steer away from the measured midpoint.
    model = camry.lane(frame, .08, width=3.45)
    model.action.desiredCurvature = .0004
    if frame in weak:
      model.laneLineProbs[line] = prob
      if veto == 'edge':
        model.roadEdges, model.roadEdgeStds = [model.position], [.1]
      if veto == 'split':
        paint = model.laneLines[2]
        paint.y = [y+.03*x for x, y in zip(paint.x, paint.y)]
      if veto == 'nan':
        model.laneLineProbs[line] = float('nan')
      cs.steeringPressed = veto == 'driver'
      cs.brakePressed = veto == 'brake'
      cs.leftBlinker = veto == 'signal'
      if veto == 'turn':
        model.meta.turnDirection = 'left'
    c.desired_curvature = camry.tick(monkeypatch, c, cs, i, model, stale=veto == 'stale' and frame in weak)
    camry.record(c, i)
    rows.append((lane.active, lane.holding, lane.weight, c.desired_curvature*cs.vEgo**2, lane.reason, lane.runs))
  return rows


@pytest.mark.parametrize('weak', [1, 2, 3])
@pytest.mark.parametrize('line', [1, 2])
def test_faded_paint_does_not_restart_tracking(monkeypatch, weak, line):
  rows = fade(monkeypatch, range(40, 40+weak), line=line)
  before, gap, after = rows[199], rows[200:200+5*weak], rows[200+5*weak:]
  assert before[0] and before[2] == 1.
  assert all(not active and held and weight == 1. and reason == 'paint_gap' for active, held, weight, _, reason, _ in gap)
  # Only ease toward the model. Never build a correction on missing paint.
  model = .0004*20.**2
  request = [before[3]] + [row[3] for row in gap]
  assert all(abs(b-model) <= abs(a-model) and abs(b-a) <= .0021 for a, b in zip(request, request[1:]))
  assert all(active and weight == 1. and run == before[5] for active, _, weight, _, _, run in after)


def test_lasting_fade_releases_then_resumes_quickly(monkeypatch):
  rows = fade(monkeypatch, range(40, 46), frames=80)
  released = next(i for i in range(200, 400) if not rows[i][1] and not rows[i][0])
  assert released <= 217
  assert not any(row[0] or row[1] for row in rows[released:230])
  resumed = next(i for i in range(230, 400) if rows[i][0])
  full = next(i for i in range(resumed, 400) if rows[i][2] == 1.)
  assert resumed <= 275 and full-resumed <= 40


def test_flickering_paint_cannot_hold_indefinitely(monkeypatch):
  rows = fade(monkeypatch, range(40, 70, 2))
  assert any(not row[0] and not row[1] for row in rows[200:260])


@pytest.mark.parametrize('veto', ['edge', 'split', 'nan', 'driver', 'brake', 'signal', 'turn', 'stale'])
def test_memory_yields_to_every_veto(monkeypatch, veto):
  rows = fade(monkeypatch, [40], veto=veto, prob=.96)
  assert rows[199][0]
  assert not any(row[0] or row[1] for row in rows[200:205])
