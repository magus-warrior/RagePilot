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
def test_split_and_return(monkeypatch, side):
  widths = [3.4]*30 + [3.47, 3.54, 3.54, 3.54, 3.47, 3.4, 3.4]
  reasons = run_widths(monkeypatch, widths, side)
  assert 'changing_width' in reasons
  assert reasons[-1] == 'lane'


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


def test_repeated_opening_requires_clean_camera_window():
  lane = LaneMidpointController()
  for frame in range(30):
    lane.opening = frame in (0, 3, 9)
    for _ in range(5):
      assert lane._width_unsettled(frame*.05, True) == (frame == 0 or 3 <= frame < 17)


def test_width_recovery_interrupted_by_feedback_and_frame_gap():
  lane = LaneMidpointController()
  for frame in range(26):
    lane.opening = frame in (0, 2)
    if frame == 15:
      continue
    blocked = lane._width_unsettled(frame*.05, frame != 8)
    assert blocked == (frame == 0 or 2 <= frame < 8 or 9 <= frame < 23)
  lane._reset()
  assert not lane._width_unsettled(2., True)
