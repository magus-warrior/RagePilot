"""An interruption can lose the track, never supply evidence for a wider lane."""
import pytest
from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import (
  record,
  setup_mode,
  tick,
)
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('start', [44, 64, 100])
def test_interrupted_opening_needs_fresh_departure(monkeypatch, moving, start):
  # Interrupt before the detector decides, just before the split settles,
  # or during the dispute. The line pauses 18 cm out and later leaves again.
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  a = c.camry_lane
  mem = a.memory
  split = None
  for f in range(160):
    cs.steeringPressed = start <= f < start + (1 if start == 44 else 3)
    out = min(.28, .04*max(0, f-39)) if f < 70 else .18 + .03*max(0, f-130)
    model = road(f, moving, offset=0., out=out)
    for i in range(5*f, 5*f+5):
      c.desired_curvature = tick(monkeypatch, c, cs, i, model)
      record(c, i)
      if f < start:
        continue
      if cs.steeringPressed:
        assert not a.active and not a.holding and not mem.ready
      assert mem.width == pytest.approx(3.2)
      assert mem.width_at <= 9.995 + .05*39 + 1e-6
      if f <= 130:
        assert mem.ambiguous and mem.left_out is None and not a.active
      elif mem.left_out is not None:
        assert mem.left_out == moving-1
        if split is None:
          split = f
      if a.active:
        assert a.lines.side == 3-moving and abs(a.offset) < .01
  assert split is not None and split <= 136
  assert a.active and a.weight == 1.


@pytest.mark.parametrize('moving', [1, 2])
def test_split_is_not_an_independent_width_measurement(moving):
  mem = LaneMemory()
  for f in range(10):
    mem.update(road(f, moving, offset=0.), 20., f*.05, None, 3.2)
  last_pair = mem.width_at
  mem.follow_steady(moving-1, 3.2)
  for f in range(10, 16):
    mem.update(road(f, moving, offset=0., out=.28), 20., f*.05, None, 3.2)
    assert mem.width_at == last_pair
  # Missing frames must clear the position even without a controller reset.
  mem.update(road(20, moving, offset=0., out=.18), 20., 1., None, 3.2)
  assert mem.ambiguous and mem.left_out is None and not mem.ready
  for f in range(21, 46):
    mem.update(road(f, moving, offset=0., out=.18), 20., f*.05, None, 3.2)
    assert not mem.ready and mem.width_at == last_pair
  # The old width cannot be used to infer a center indefinitely.
  for f in range(650, 655):
    mem.update(road(f, moving, width=3.55, offset=0.), 20., f*.05, None, 3.2)
  assert mem.ready and mem.width == pytest.approx(3.55)



@pytest.mark.parametrize('moving', [1, 2])
def test_repeated_width_crossings_do_not_confirm_a_return(moving):
  mem = LaneMemory()
  def frame(f, out, other=.95):
    m = road(f, moving, offset=0., out=out, other=other)
    for _ in range(5):
      mem.update(m, 20., .05*f, None, 3.2)
  for f in range(10):
    frame(f, 0.)
  mem.follow_steady(moving-1, 3.2)
  measured_at = mem.width_at
  for f, out in enumerate([.28, .121, .119, .121, .119, .071, .069, .071, .069, .069, 0., .069, .15, 0., 0., 0.], 15):
    frame(f, out, other=.05 if f == 25 else .95)
    assert not mem.ready
    if f < 30:
      assert mem.ambiguous and mem.width_at == measured_at
  assert not mem.ambiguous
  frame(31, 0.)
  assert not mem.ready
  frame(32, 0.)
  assert mem.ready and not mem.ambiguous and not mem.side


def test_gap_compares_actual_pairs_when_filtered_width_lags():
  mem = LaneMemory()
  # A wider, centered pair was already being measured before the gap.
  for f in range(60):
    m = road(f, offset=0., width=3.07 if f < 40 else 3.42)
    mem.update(m, 20., .05*f, None, 3.2)
  assert mem.width < 3.30 and mem.ready
  for f in range(75, 80):
    mem.update(road(f, offset=0., width=3.42), 20., .05*f, None, 3.2)
  assert mem.ready and not mem.ambiguous and mem.side == 0


@pytest.mark.parametrize('moving', [1, 2])
def test_opening_during_camera_gap_needs_new_evidence(moving):
  mem = LaneMemory()
  for f in range(12):
    mem.update(road(f, moving, offset=0.), 20., .05*f, None, 3.2)
  measured_at = mem.width_at
  for f in range(16, 48):
    mem.update(road(f, moving, offset=0., out=.18), 20., .05*f, None, 3.2)
    assert mem.ambiguous and mem.width_at == measured_at and not mem.ready


@pytest.mark.parametrize('moving', [1, 2])
def test_a_disputed_width_cannot_live_on_a_single_stripe(moving):
  mem = LaneMemory()
  for f in range(10):
    mem.update(road(f, moving, offset=0.), 20., .05*f, None, 3.2)
  mem.follow_steady(moving-1, 3.2)
  mem.KEEP_S = .30
  for f in range(10, 18):
    mem.update(road(f, moving, offset=0., other=.05), 20., .05*f, None, 3.2)
  assert mem.width_at is None and mem.left_out is None and not mem.ready
  for f in range(18, 25):
    mem.update(road(f, moving, width=3.45, offset=0.), 20., .05*f, None, 3.2)
  assert mem.ready and mem.width == pytest.approx(3.45)
