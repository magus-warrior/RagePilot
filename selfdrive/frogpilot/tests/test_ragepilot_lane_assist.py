from collections import deque
from statistics import mean
from types import SimpleNamespace as NS
import random

import pytest

from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.ragepilot_lane_assist import LaneAssist, assist_selected, assist_supported
from openpilot.tools.ragepilot_centering_sim import scene

DT, CAMERA = .01, .04


def drive(selected=True, preferred=.22, speed=27., rate=.6, damping=.9, delay=.25, seconds=120., road=0., seed=1):
  """A model that settles beside the center, steered through a delayed car."""
  rng, assist = random.Random(seed), LaneAssist(selected)
  previous = road/speed**2
  pipe, offset, heading, actual, action = deque([previous]*max(1, round(delay/DT))), preferred, 0., previous, previous
  offsets, outputs = [], []
  for n in range(round(seconds/DT)):
    now = 10. + n*DT
    if n % 5 == 0:
      model = scene(n//5, offset, heading, preferred, 3.5, speed/rate, .015*rng.gauss(0., 1.), curvature=road/speed**2)
      raw = road/speed**2 + rate**2*(offset-preferred)/speed**2 + 2.*damping*rate*heading/speed
      action += .39*(raw-action)
      stamp = now
    wanted = assist.update(model, speed, action, now, stamp, active=True, override=False, paused=False, camera_offset=CAMERA)
    previous, _ = clip_curvature(speed, previous, wanted, True)
    pipe.append(previous)
    actual += DT/.1*(pipe.popleft()-actual)
    heading -= DT*speed*(actual-road/speed**2)
    offset += DT*speed*heading
    offsets.append(offset)
    outputs.append(assist.output)
  return assist, offsets, outputs


def step(assist, n, offset=.2, speed=25., prob=.97, width=3.5, **changes):
  now = 10. + n*DT
  values = dict(active=True, override=False, paused=False, camera_offset=CAMERA) | changes
  model = scene(n//5, offset, 0., offset, width, 40., 0., prob)
  return assist.update(model, speed, 0., now, 10. + n//5*.05, **values)


def settled(selected=True):
  assist = LaneAssist(selected)
  for n in range(600):
    step(assist, n)
  assert assist.output > .005
  return assist


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('speed', [12., 20., 33.])
@pytest.mark.parametrize('rate,damping', [(.4, .7), (.6, .9), (.9, .7)])
@pytest.mark.parametrize('delay', [.15, .5])
def test_brings_different_cars_back_to_center(side, speed, rate, damping, delay):
  # A stiffer model needs more push per metre. Stay within what the cap can hold.
  bias = min(.22, .08/rate**2)
  _, offsets, outputs = drive(preferred=side*bias, speed=speed, rate=rate, damping=damping, delay=delay, seconds=180.)
  end = offsets[-3000:]
  assert abs(mean(end)) < .05
  assert max(map(abs, end)) < .10
  assert max(map(abs, offsets)) < bias + .05
  assert min(o*side for o in offsets) > -.08
  assert max(map(abs, outputs)) <= LaneAssist.LIMIT


@pytest.mark.parametrize('road', [-.5, .5])
def test_centers_on_a_gentle_bend(road):
  _, offsets, _ = drive(road=road)
  assert abs(mean(offsets[-3000:])) < .05


def test_unselected_only_observes():
  assist, offsets, outputs = drive(selected=False)
  assert abs(mean(offsets[-3000:])-.22) < .02
  assert max(outputs) > .02  # still logged
  assert step(settled(False), 600) == 0.


@pytest.mark.parametrize('change', [dict(override=True), dict(active=False)])
def test_driver_and_disengagement_end_it_at_once(change):
  assist = settled()
  assert step(assist, 600, **change) == 0. and assist.output == assist.learned == 0.


@pytest.mark.parametrize('change', [dict(paused=True), dict(prob=.6), dict(width=4.1), dict(width=3.7), dict(speed=9.), dict(speed=36.),
                                    dict(offset=.7)])
def test_lost_evidence_fades_out_and_reconfirms(change):
  assist = settled()
  for n in range(600, 640):
    step(assist, n, **change)
  assert assist.output == 0. and assist.reason != 'tracking'
  for n in range(640, 735):
    step(assist, n)
  assert assist.output == 0.


def test_model_leaving_the_lane_center_wins():
  assist = settled()
  model = scene(120, .2, 0., .2, 3.5, 40., 0.)
  model.position = NS(x=model.position.x, y=[y + min(1., x/12.) for x, y in zip(model.position.x, model.position.y)])
  assist.update(model, 25., 0., 16., 16., active=True, override=False, paused=False, camera_offset=CAMERA)
  assert assist.reason == 'model_departure'


def test_bad_inputs_never_steer():
  for bad in (NS(), scene(1, float('nan'), 0., 0., 3.5, 40., 0.)):
    assist = settled()
    assist.update(bad, 25., 0., 16., 16., active=True, override=False, paused=False, camera_offset=CAMERA)
    assert assist.learned == 0. and assist.reason != 'tracking'
  assist = settled()
  assert step(assist, 700) == 0.  # a gap in control time


def test_selection_and_support():
  for value, expected in ((None, False), (b'', False), (b'solo', False), (b'carrot', False), (b'apex', True)):
    assert assist_selected(NS(get=lambda key, value=value: value)) is expected
  assert not assist_supported(NS(notCar=False, carFingerprint='TOYOTA_CAMRY_TSS2'))
  assert not assist_supported(NS(notCar=True, carFingerprint='BODY'))
  assert assist_supported(NS(notCar=False, carFingerprint='HONDA_CIVIC_BOSCH'))
