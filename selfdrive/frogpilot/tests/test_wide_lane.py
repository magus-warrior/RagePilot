from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery


def scene(side=1, width=4.10, opening=0., offset=0., bias=0.):
  xs = [0., 2.5, 5., 7.5, 10., 12., 20., 30.]
  def line(shift, spread=0.):
    return NS(x=xs, y=[offset-.04+shift+spread*min(1., x/12.) for x in xs])
  probs = [.98, .88] if side > 0 else [.88, .98] if side < 0 else [.97, .97]
  return NS(frameId=0, laneLines=[None, line(-width*.5), line(width*.5, opening)], laneLineProbs=[0., *probs],
            laneLineStds=[.1]*3, position=line(bias, opening*.5), roadEdges=[line(-3.), line(3.)],
            roadEdgeStds=[.2, .2], meta=NS(laneChangeState='off', turnDirection='none'))


def step(r, m, tick, torque=0., **changes):
  m.frameId = 15 + tick//5
  now = 10.01+tick*.01
  args = dict(now=now, model_time=9.25+m.frameId*.05, model_valid=True, speed=15., curvature=0., driver_time=now-.005,
              driver_torque=torque, override=abs(torque) > 100., enabled=True, active=True, conditional=True, matched_output=True,
              clearance_allowed=True, blinker=False, confidence_pct=70)
  return r.update(m, **{**args, **changes})


def measured_lane(width=3.09):
  r = ModelPathRecovery()
  for tick in range(-75, 0):
    step(r, scene(width=width), tick)
  assert r.wide.ordinary_width == pytest.approx(width)
  return r


@pytest.mark.parametrize('side', [-1, 1])
def test_selected_reference_uses_each_marking_and_waits_for_a_stable_lane(side):
  r, m = measured_lane(), scene(side)
  out = [step(r, m, i, side*75. if 45 <= i < 60 else 0.) for i in range(300)]
  assert out[:160] == [0.]*160
  assert 0. < -side*out[-1]*15**2 <= .060001
  assert max(abs(a-b) for a, b in zip(out, out[1:]))*15**2 <= .000451
  assert r.status['wide_lane_target_left_m'] == pytest.approx(side*.30)
  assert r.status['wide_lane_min_gap_m'] == pytest.approx(1.545)
  assert r.status['wide_lane_source'] == 'tug'
  assert r.status['wide_lane_request_ticks'] == sum(bool(v) for v in out)
  # Preserve a comfortable gap the car already has on this side.
  r, m = measured_lane(), scene(side, width=4.08, offset=side*.41, bias=-side*.41)
  assert not any(step(r, m, i, side*75. if 45 <= i < 60 else 0.) for i in range(300))
  assert r.status['wide_lane_target_left_m'] == pytest.approx(side*.41)
  # Inside the clearance reference, correct away from the preferred side.
  for offset in (.375, .48):
    r, m = measured_lane(3.4), scene(side, width=4.08, offset=side*offset, bias=-side*offset)
    out = [step(r, m, i, side*75. if 45 <= i < 60 else 0.) for i in range(300)]
    assert side*out[-1] > 0.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('pulse', [68., 125.])
def test_release_selects_over_the_stronger_line_and_holds_until_narrowing(side, pulse):
  r, m = measured_lane(), scene(-side)
  for i in range(400):
    value = step(r, m, i, side*pulse if 80 <= i < 97 else 0.)
    if i == 70:
      assert r.status['wide_lane_cue'] == 'choose'
    if 80 <= i < 97:
      assert not value and r.status['wide_lane_source'] != 'tug'
    if i == 97:
      assert r.status['wide_lane_cue'] == ('left' if side > 0 else 'right')
    if i < 200:
      assert value == 0.
  assert r.status['wide_lane_source'] == 'tug' and r.status['wide_lane_cue'] is None
  assert side*value < 0.
  assert step(r, scene(-side, width=3.5), 400) == 0.
  assert r.status['wide_lane_side'] is None


@pytest.mark.parametrize('side', [-1, 1])
def test_opening_never_prompts_or_carries_a_tug_into_a_stable_lane(side):
  r = measured_lane()
  for i in range(200):
    m = scene(-side, width=min(4.1, 3.25+.005*i), opening=.55)
    assert step(r, m, i, side*72. if 45 <= i < 65 else 0.) == 0.
    assert r.status['wide_lane_opening']
    assert r.status['wide_lane_cue'] is None
    assert r.status['wide_lane_source'] is None
    assert not r.status['wide_lane_target_left_m']
  m = scene(-side)
  for i in range(200, 440):
    value = step(r, m, i, side*72. if 245 <= i < 265 else 0.)
    if i == 240:
      assert r.status['wide_lane_cue'] == 'choose'
    if i < 365:
      assert value == 0.
  assert side*value < 0. and r.status['wide_lane_source'] == 'tug'


@pytest.mark.parametrize('case', ['short', 'held', 'reversed', 'already_pressed', 'late', 'no_neutral', 'stale',
                                   'repeated', 'missing', 'pulse_once', 'weak', 'normal', 'split', 'edge', 'disabled'])
def test_unqualified_gestures_cannot_select(case):
  r, m = measured_lane(), scene(0)
  if case == 'weak': m.laneLineProbs[1] = .69
  if case == 'normal': m = scene(0, width=3.5)
  if case == 'split': m = scene(0, width=4., opening=.95)
  if case == 'edge': m.roadEdges[0].y = [-1.2]*8
  for i in range(410):
    start = 350 if case == 'late' else 0 if case == 'already_pressed' else 50
    duration = {'short': 6, 'held': 55, 'pulse_once': 1, 'already_pressed': 40}.get(case, 18)
    torque = 75. if start <= i < start+duration else 0.
    if case == 'reversed' and i == 62: torque = -70.
    if case == 'no_neutral' and i < start: torque = 45.
    if case == 'pulse_once' and start < i < start+18: torque = 37.
    changes = {}
    if case == 'disabled': changes['conditional'] = False
    if i == 61:
      if case == 'stale': changes['driver_time'] = 1.
      if case == 'repeated': changes['driver_time'] = 10.605
      if case == 'missing': changes['driver_time'] = None
    assert step(r, m, i, torque, **changes) == 0.
    assert r.status['wide_lane_source'] is None


@pytest.mark.parametrize('reason', ['junction', 'lost_line', 'blink', 'lane_change', 'turn', 'override', 'brake',
                                     'curve', 'edge', 'limit', 'model', 'skip', 'slider', 'path', 'bad_feedback', 'jump'])
def test_preference_never_survives_a_veto(reason):
  r, m = measured_lane(), scene(0)
  for i in range(260):
    value = step(r, m, i, 74. if 45 <= i < 60 else 0.)
  assert value < 0.
  changes = dict(junction=dict(clearance_allowed=False), blink=dict(blinker=True), override=dict(override=True),
                 brake=dict(active=False), curve=dict(curvature=.002), limit=dict(limited=True, matched_output=False),
                 model=dict(model_valid=False), slider=dict(confidence_pct=90), bad_feedback=dict(matched_output=False)).get(reason, {})
  if reason == 'lost_line': m.laneLineProbs[1] = .69
  if reason == 'lane_change': m.meta.laneChangeState = 'preLaneChange'
  if reason == 'turn': m.meta.turnDirection = 'right'
  if reason == 'edge': m.roadEdges[0].y = [-1.3]*8
  if reason == 'path':
    m.position.y[2] -= .1
    m.position.y[4] += .1
  if reason == 'jump': m = scene(0, offset=.2, bias=-.2)
  assert step(r, m, 265 if reason == 'skip' else 260, **changes) == changes.get('curvature', 0.)
  assert r.status['wide_lane_side'] is None and not r.status['wide_lane_target_left_m']


@pytest.mark.parametrize('dominant', [-1, 0, 1])
def test_confidence_alone_never_selects_a_side(dominant):
  r = measured_lane()
  for i in range(420):
    m = scene(dominant if i < 200 else -dominant)
    assert step(r, m, i) == 0.
    if i == 50:
      assert r.status['wide_lane_cue'] == 'choose'
    assert r.status['wide_lane_side'] is None and r.status['wide_lane_target_left_m'] == 0.
  assert r.status['wide_lane_cue'] is None and r.status['wide_lane_request_ticks'] == 0


@pytest.mark.parametrize('condition', ['ordinary', 'diverging', 'weak', 'drift', 'distant_only', 'too_wide', 'junction'])
def test_only_stable_wide_markings_offer_a_choice(condition):
  r = measured_lane()
  for i in range(150):
    width = {'ordinary': 3.55, 'too_wide': 4.25, 'distant_only': 3.52, 'drift': 4.01 + .06*((i//5)%4)}.get(condition, 4.10)
    m = scene(width=width, opening=.30 if condition in ('diverging', 'distant_only') else 0.)
    if condition == 'weak':
      m.laneLineProbs[1] = .27
    step(r, m, i, 74. if 35 <= i < 55 else 0., clearance_allowed=condition != 'junction')
    assert not r.status['wide_lane_ready']
    assert r.status['wide_lane_cue'] is None and r.status['wide_lane_side'] is None


@pytest.mark.parametrize('side', [-1, 1])
def test_dominant_single_line_only_enforces_clearance_after_opening(side):
  r = ModelPathRecovery()
  # Teach a normal lane width first so the widening veto is active.
  for i in range(130):
    step(r, scene(width=3.10, offset=.05, bias=-.05), i)
  assert r.lane_width.width == pytest.approx(3.10)

  def single(width, distance):
    offset = side*(width*.5-distance)
    m = scene(side, width, offset=offset, bias=-offset+.04)
    m.laneLineProbs[2 if side > 0 else 1] = .25
    return m

  for i in range(130, 230):
    assert step(r, single(3.8, 1.30), i) == 0.
    assert r.status['wide_lane_cue'] is None
  for i in range(230, 320):
    trim = step(r, single(3.8, 1.30), i)
    assert 0. < side*trim*15**2 <= .060001
    assert r.status['visible_line_target_m'] == pytest.approx(1.55)
  assert not step(r, single(3.8, 1.30), 320, matched_output=False)
  assert not any(step(r, single(3.8, 1.30), i) for i in range(321, 421))
  assert not any(step(r, single(3.85, 1.58), i) for i in range(425, 625))
  # Contrary input, changing width and insufficient edge reserve all veto.
  for i in range(625, 825):
    assert not step(r, single(3.71+(i%100)*.004, 1.30), i)
  for i in range(825, 1025):
    m = single(3.84, 1.30)
    m.roadEdgeStds[int(side > 0)] = 1.2
    assert not step(r, m, i)
  assert r.lane_width.width == pytest.approx(3.10)


@pytest.mark.parametrize('side', [-1, 1])
def test_learned_gap_does_not_shrink_while_hanging_to_a_side(side):
  r = ModelPathRecovery()
  normal = scene(width=3.5)
  wide = scene(width=4.16)
  for i in range(125):
    assert step(r, normal, i) == 0.
  assert r.lane_width.width == pytest.approx(3.5)
  for i in range(125, 1350):
    step(r, wide, i, side*72. if 185 <= i < 205 else 0.)
    if i >= 210:
      assert r.status['wide_lane_side'] == ('left' if side > 0 else 'right')
      assert r.status['wide_lane_min_gap_m'] == pytest.approx(1.75)
      assert r.status['wide_lane_target_left_m'] == pytest.approx(side*.30)
  assert r.lane_width.width == pytest.approx(3.09)
  # No renewed approach when already on the selected reference.
  for i in range(1350, 1370):
    offset = side*.07*(1+(i-1350)//5)
    step(r, scene(width=4.16, offset=offset, bias=-offset), i)
  settled = scene(width=4.16, offset=.29*side, bias=-.29*side)
  for i in range(1370, 1500):
    assert step(r, settled, i) == 0.
    assert r.status['wide_lane_target_left_m'] == pytest.approx(side*.30)
  assert not step(r, wide, 1500, blinker=True)
  assert r.status['wide_lane_side'] is None
  # A fresh choice needs a new ordinary lane after the signal.
  for i in range(1501, 1600):
    step(r, wide, i, -side*72. if 1565 <= i < 1585 else 0.)
    assert r.status['wide_lane_cue'] is None and r.status['wide_lane_side'] is None
  for i in range(1600, 1740):
    step(r, scene(width=3.09), i)
  for i in range(1740, 1900):
    step(r, wide, i, -side*72. if 1800 <= i < 1820 else 0.)
  assert r.status['wide_lane_min_gap_m'] == pytest.approx(1.545)
  assert r.status['wide_lane_target_left_m'] == pytest.approx(-side*.30)


@pytest.mark.parametrize('index', [1, 2, 3, 4, 5])
def test_wide_lane_checks_width_at_every_distance_over_time(index):
  r = measured_lane()
  for i in range(180):
    m = scene(width=4.10)
    # Each frame individually passes. Only the near width stays steady.
    change = .09 if i//5 % 2 == 0 else -.09
    m.laneLines[1].y[index] -= change/2
    m.laneLines[2].y[index] += change/2
    assert step(r, m, i, 72. if 55 <= i < 70 else 0.) == 0.
    assert r.geometry.wide is not None
    assert r.status['wide_lane_cue'] is None
    assert r.status['wide_lane_side'] is None


def test_far_width_instability_clears_a_live_choice_and_requires_another_tug():
  r = measured_lane()
  m = scene(width=4.1, opening=.09)
  for i in range(250):
    value = step(r, m, i, 72. if 45 <= i < 60 else 0.)
  assert value < 0.
  m = scene(width=4.10, opening=-.09)
  for i in range(250, 500):
    assert not step(r, m, i)
    assert r.status['wide_lane_side'] is None
    if i == 260:
      m = scene(width=4.10)
    if i == 305:
      assert r.status['wide_lane_cue'] == 'choose'


@pytest.mark.parametrize('loss', ['feedback', 'weak', 'width'])
def test_interrupted_prompt_cannot_renew_its_deadline(loss):
  r, m = measured_lane(), scene()
  prompted = []
  for i in range(650):
    hit = i % 70 < 5
    current = scene(width=3.55) if loss == 'width' and hit else m
    current.laneLineProbs[1] = .55 if hit and loss == 'weak' else .98
    assert not step(r, current, i, 72. if 455 <= i < 475 else 0., matched_output=not (hit and loss == 'feedback'))
    if r.status['wide_lane_cue'] == 'choose':
      prompted.append(i)
    assert r.status['wide_lane_side'] is None
  assert prompted and max(prompted)-min(prompted) <= 300
  for i in range(650, 740):
    step(r, scene(width=3.4), i)
  for i in range(740, 810):
    step(r, m, i)
  assert r.status['wide_lane_cue'] == 'choose'


@pytest.mark.parametrize('normal,new,expected', [(3.59, 3.8, False), (3.68, 3.82, False), (3.44, 3.8, False), (3.1, 3.99, False), (3.5, 4.09, False),
                                                 (3.5, 4.10, False), (3.3, 4.01, False), (3.39, 4.04, False),
                                                 (3.5, 4.15, True), (3.4, 4.05, True)])
def test_choice_requires_meaningful_widening_from_measured_lane(normal, new, expected):
  r = ModelPathRecovery()
  for i in range(130):
    step(r, scene(width=normal), i)
  for i in range(130, 200):
    step(r, scene(width=new), i)
  assert (r.status['wide_lane_cue'] == 'choose') == expected


@pytest.mark.parametrize('veto', [dict(blinker=True), dict(active=False), dict(clearance_allowed=False),
                                  dict(model_valid=False), dict(override=True)])
def test_maneuver_cannot_rearm_expired_choice(veto):
  r, m = measured_lane(), scene()
  for i in range(365):
    step(r, m, i)
  for i in range(365, 470):
    step(r, scene(width=3.35), i, **veto)
  for i in range(470, 600):
    step(r, m, i, 75. if 550 <= i < 565 else 0.)
    assert r.status['wide_lane_cue'] is None and r.status['wide_lane_side'] is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('ordinary,wide,frames', [(3.5, 4.15, 13), (3.5, 4.15, 19), (3.55, 4.2, 24)])
def test_wide_reference_honors_the_ordinary_width_used_to_detect_the_transition(side, ordinary, wide, frames):
  r, normal, expanded = measured_lane(), scene(width=ordinary), scene(width=wide)
  for tick in range(frames*5):
    step(r, normal, tick)
  for tick in range(230):
    step(r, expanded, frames*5+tick, side*75. if 45 <= tick < 60 else 0.)
  assert r.status['wide_lane_side'] == ('left' if side > 0 else 'right')
  assert r.status['wide_lane_min_gap_m'] == pytest.approx(ordinary*.5)
  assert r.status['wide_lane_target_left_m'] == pytest.approx(side*.30)


@pytest.mark.parametrize('case', ['missing', 'expired', 'lane_change', 'junction', 'brake', 'distant', 'near', 'slight'])
def test_wide_lane_needs_recent_same_lane_measurement_at_all_distances(case):
  r = ModelPathRecovery() if case == 'missing' else measured_lane(3.50)
  if case == 'expired':
    for tick in range(1005):
      step(r, scene(width=3.8), tick)
  if case in ('lane_change', 'junction', 'brake'):
    m = scene(width=3.5)
    if case == 'lane_change':
      m.meta.laneChangeState = 'laneChangeStarting'
    step(r, m, 0, active=case != 'brake', clearance_allowed=case != 'junction')
  m = scene(width=3.8 if case == 'slight' else 4.12)
  if case in ('distant', 'near'):
    m.laneLines[2].y[4 if case == 'distant' else 0] -= .06
  start = 1005 if case == 'expired' else 5
  for tick in range(start, start+240):
    step(r, m, tick, 75. if 45 <= tick-start < 60 else 0.)
    assert not r.status['wide_lane_ready'] and r.status['wide_lane_cue'] is None
    assert not r.status['wide_lane_side'] and not r.status['wide_lane_request_ticks']


@pytest.mark.parametrize('side', [-1, 1])
def test_slight_width_change_keeps_ordinary_centering(side):
  r = measured_lane(3.5)
  m = scene(width=3.8, offset=.22*side, bias=-.20*side)
  for tick in range(180):
    value = step(r, m, tick, 75.*side if 45 <= tick < 60 else 0.)
    assert r.status['wide_lane_cue'] is None and r.status['wide_lane_target_left_m'] == 0.
  assert side*value > 0. and r.status['two_line_request_ticks'] > 0


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('start,end,frames,offer', [
  (3.1, 4.1, 100, True), (3.1, 4.1, 170, True), (3.5, 4.15, 60, True), (3.5, 4.15, 180, True),
  (3.5, 4.09, 60, False), (3.5, 4.15, 240, False), (3.1, 3.99, 100, False)])
def test_gradual_widening_keeps_the_pre_transition_lane_and_deadline(side, start, end, frames, offer):
  r = measured_lane(start)
  prompted = None
  for i in range(frames*5+260):
    width = start + (end-start)*min(1., (i//5)/frames)
    pulse = prompted is not None and 10 <= i-prompted < 27
    request = step(r, scene(side, width), i, 75.*side if pulse else 0.)
    if r.status['wide_lane_cue'] == 'choose' and prompted is None:
      prompted = i
      assert r.status['wide_lane_baseline_m'] == pytest.approx(start)
      assert r.status['wide_lane_frames'] >= 8 and r.status['wide_lane_blocked_by'] is None
      assert width >= max(4.05, start+.65)-1e-6
    if prompted is None or not r.wide.ready:
      assert not request
  assert (prompted is not None) == offer
  if offer:
    assert r.wide.side == side and request*side < 0.
    assert r.wide.minimum_gap >= start/2.-1e-6
  else:
    assert not r.wide.side and not r.status['wide_lane_request_ticks']


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('pct', [60, 70, 90])
@pytest.mark.parametrize('drop', ['none', 'before', 'after', 'uncertain', 'signal', 'junction'])
def test_wide_choice_uses_both_selected_probabilities_and_requires_fresh_evidence(side, pct, drop):
  r = ModelPathRecovery()
  for tick in range(320):
    normal = tick < 85
    m = scene(side, 3.3 if normal else 4.1)
    m.laneLineProbs[1:3] = [pct/100.]*2
    if (normal and drop == 'before') or (not normal and drop == 'after'):
      m.laneLineProbs[1 if side == 1 else 2] -= .001
    if not normal and drop == 'uncertain':
      m.laneLineStds[2] = .251
    result = step(r, m, tick, 75.*side if 135 <= tick < 150 else 0., confidence_pct=pct,
                  blinker=drop == 'signal' and tick == 83, clearance_allowed=drop != 'junction' or tick != 83)
    if tick == 125:
      assert (r.wide.cue == 'choose') == (drop == 'none')
      assert r.wide.side == 0 and not result
      if drop in ('before', 'signal', 'junction'):
        assert r.status['wide_lane_blocked_by'] == 'baseline_missing'
        assert (r.status['wide_lane_baseline_cleared_mono'] is not None) == (drop != 'before')
    if drop != 'none':
      assert r.status['wide_lane_cue'] is None and not result and not r.wide.side
  if drop == 'none':
    assert r.wide.side == side and 0. < -side*result*225 <= .060001
    m.laneLineProbs[2] -= .001
    assert step(r, m, 320, confidence_pct=pct) == 0. and not r.wide.side


def test_wide_prompt_expires_without_a_gesture_even_while_markings_stay_steady():
  r = measured_lane()
  for i in range(350):
    assert step(r, scene(), i, 0.) == 0.
  assert not r.status['wide_lane_ready'] and not r.wide.side
  assert r.status['wide_lane_blocked_by'] == 'window_expired'


def test_noisy_widening_does_not_replace_the_ordinary_lane_with_a_section_of_the_ramp():
  r = measured_lane(3.1)
  # These 13 widths alone look stable. They are part of a sustained rise
  # from the preceding frames, including one noisy step over 15 cm.
  noisy = [3.684, 3.552, 3.644, 3.642, 3.598, 3.575, 3.645, 3.584, 3.656, 3.592, 3.583, 3.653, 3.695]
  for i in range(850):
    frame = i//5
    width = 3.1 + min(1., frame/160.)
    if frame == 77:
      width = 3.505
    elif 78 <= frame <= 90:
      width = noisy[frame-78]
    assert not step(r, scene(width=width), i)
  assert r.status['wide_lane_baseline_m'] == pytest.approx(3.1)
  assert r.status['wide_lane_cue'] == 'choose' and not r.wide.side


def test_new_stable_ordinary_width_replaces_the_previous_reference_before_a_small_widening():
  r = measured_lane(3.50)
  for i in range(135):
    assert not step(r, scene(width=3.56 if i < 65 else 4.10), i)
    assert r.wide.cue is None
  assert r.status['wide_lane_baseline_m'] == pytest.approx(3.56)
  assert r.status['wide_lane_blocked_by'] == 'widening'


@pytest.mark.parametrize('side', [-1, 1])
def test_confirmed_prompt_survives_width_noise_but_restarts_steering_evidence(side):
  r = measured_lane(3.39)
  for tick in range(105):
    width = 3.94 if 45 <= tick < 100 else 4.08
    value = step(r, scene(0, width), tick, 75. * side if 50 <= tick < 64 else 0.)
    assert value == 0.
    if 45 <= tick < 100:
      assert r.status['wide_lane_prompt_only']
      assert not r.wide.ready and not r.wide.frames
      assert r.status['wide_lane_target_left_m'] == 0.
    if tick == 48:
      assert r.wide.cue == 'choose'
  assert r.wide.side == side and len(r.wide.frames) == 1
  for tick in range(105, 160):
    assert step(r, scene(0, 4.03), tick) == 0.
    assert not r.wide.ready
  step(r, scene(0, 4.03), 160)
  assert r.wide.ready
  step(r, scene(0, 3.94), 165)
  assert not r.wide.side and not r.wide.ready


@pytest.mark.parametrize('case', ['expired', 'no_offer', 'opening', 'clearance', 'weak', 'narrow', 'skipped'])
def test_width_recheck_cannot_create_or_extend_permission(case):
  r = measured_lane(3.39)
  for tick in range(45):
    step(r, scene(0, 3.94 if case == 'no_offer' else 4.08), tick)
  if case != 'no_offer':
    assert r.wide.cue == 'choose'
  for tick in range(45, 115 if case == 'expired' else 51):
    if case == 'skipped' and tick < 50:
      continue
    m = scene(1 if case == 'weak' else 0, 3.82 if case == 'narrow' else 3.94,
              opening=.20 if case == 'opening' else 0.)
    assert step(r, m, tick, clearance_allowed=case != 'clearance') == 0.
  assert r.wide.cue is None and not r.wide.side and not r.wide.ready and not r.wide.prompt_only


@pytest.mark.parametrize('delta,learned', [(-.04, True), (.04, False), (-.08, False)])
def test_relearn_settled_narrowing_after_clearance_reset(delta, learned):
  r = ModelPathRecovery()
  # Feed the retained samples directly to isolate the two-window check.
  widths = [3.41 + .012*(i-6) for i in range(13)]
  widths += [3.41 + delta + (.026 if i % 3 == 0 else -.026 if i % 3 == 1 else 0.) for i in range(13)]
  r.wide.ordinary.extend((i, i*.05, width) for i, width in enumerate(widths[:-1]))
  r.wide.observe_ordinary(NS(valid=True, wide=None, condition="consistent", lane_width=widths[-1]), 25, 1.25, 1.26)
  assert (r.wide.ordinary_stamp is not None) == learned
  if learned:
    assert 3.37 <= r.wide.ordinary_width <= 3.41


def test_brief_widening_never_opens_and_confirmed_lane_has_separate_exit_threshold():
  r = measured_lane(3.39)
  for tick in range(180):
    width = 4.04 if tick % 35 < 5 else 4.08
    assert not step(r, scene(width=width), tick)
    assert r.wide.cue is None and not r.wide.side
  for tick in range(180, 230):
    step(r, scene(width=4.08), tick)
  assert r.wide.cue == 'choose'
  opened = r.wide.opened
  for tick in range(230, 275):
    step(r, scene(width=4.02), tick)
    assert r.wide.cue == 'choose' and r.wide.opened == opened
  assert not step(r, scene(width=3.7), 275) and r.wide.cue is None
