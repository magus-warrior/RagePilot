from dataclasses import replace
import math

import pytest

from openpilot.selfdrive.toad_modeld.path_recovery import Observation, PathRecovery

from types import SimpleNamespace as NS
from openpilot.selfdrive.toad_modeld.artifact import MODELS
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery, lane_geometry, recovery_enabled


def observation(t=0., **kwargs):
  return replace(Observation(now=t, model_time=t, frame=round(t*20), speed=4.,
                            curvature=0., lane_offset=.33, path_bias=-.29,
                            lane_width=3.3, confidence=.95), **kwargs)


def run(seconds=8, **kwargs):
  recovery = PathRecovery()
  outputs = [recovery.update(observation(i*.05, **kwargs))[0] for i in range(round(seconds*20))]
  return recovery, outputs


def test_persistent_left_bias_requests_right_and_right_bias_is_mirrored():
  _, left = run()
  _, right = run(lane_offset=-.33, path_bias=.29)
  assert left[-1] > 0
  assert right == pytest.approx([-v for v in left])
  assert left[:20] == [0.] * 20
  assert left[20] > 0.  # The first correction requires one full second of valid model frames.


@pytest.mark.parametrize('lane_offset,path_bias', [(-.05,.10),(.05,-.1),(.075,-.25),(.33,.2),(-.33,-.2)])
def test_good_centering_and_already_recovering_paths_receive_no_trim(lane_offset, path_bias):
  _, outputs = run(lane_offset=lane_offset, path_bias=path_bias)
  assert outputs == [0.] * len(outputs)


@pytest.mark.parametrize('changes', [dict(override=True),dict(active=False),dict(lane_change=True),
  dict(blinker=True),dict(geometry_valid=False),dict(confidence=.89),dict(lane_width=5.),
  dict(lane_offset=.6),dict(path_bias=.6),dict(speed=.4),dict(speed=36.),dict(curvature=.02),
  dict(lane_offset=math.nan),dict(path_bias=math.inf),dict(model_time=0.)])
def test_releases_immediately_when_an_input_is_unsafe(changes):
  recovery, outputs = run()
  assert outputs[-1] > 0
  trim, reason = recovery.update(observation(8., **changes))
  assert trim == 0 and reason == 'gated'


def test_duplicate_frames_do_not_confirm_persistence():
  recovery = PathRecovery()
  for i in range(200):
    # Advancing receipt time does not turn one model frame into new evidence.
    trim, _ = recovery.update(observation(i*.001, frame=1, model_time=0.))
    assert trim == 0


def test_direction_reversal_requires_fresh_confirmation():
  recovery, outputs = run()
  assert outputs[-1] > 0
  trim, reason = recovery.update(observation(8.,lane_offset=-.33,path_bias=.29))
  assert trim == 0 and reason == 'confirming'


@pytest.mark.parametrize('speed', [.5, 1., 4., 10., 20., 35.])
def test_correction_limits_and_slew_are_bounded_at_all_supported_speeds(speed):
  _, outputs = run(speed=speed)
  assert max(abs(v) for v in outputs) <= PathRecovery.MAX_CURVATURE+1e-12
  assert max(abs(v)*speed**2 for v in outputs) <= PathRecovery.MAX_LAT_ACCEL+1e-12
  assert max(abs(b-a)/.05 for a,b in zip(outputs,outputs[1:])) <= PathRecovery.CURVATURE_RATE+1e-12
  assert max(abs(b-a)*speed**2/.05 for a,b in zip(outputs,outputs[1:])) <= PathRecovery.LAT_ACCEL_RATE+1e-12


def test_new_trim_moves_the_active_torque_controller_toward_right_steering():
  from openpilot.selfdrive.toad_modeld.starpilot_response import SteeringResponse
  base, trimmed = SteeringResponse(), SteeringResponse()
  recovery = PathRecovery()
  args=dict(active=True, speed=4., desired_curvature=0., measured_curvature=0.,
            roll=0., delay=.22, factor=2.37, offset=0., friction=.13, deadzone=0.,
            steer_max=1., limited=False, override=False)
  for i in range(800):
    trim,_=recovery.update(observation(i*.01, frame=i//5))
    base_output,_=base.update(**args)
    new_output,_=trimmed.update(**{**args,'desired_curvature':trim})
  assert new_output < base_output  # Negative Toyota torque steers right.


def test_time_gap_clears_old_bias_evidence():
  recovery, outputs = run()
  assert outputs[-1] > 0
  assert recovery.update(observation(9.))[0] == 0
  assert recovery.update(observation(9.05))[0] == 0


def test_repeated_frame_with_advanced_time_cannot_confirm_bias():
  recovery = PathRecovery()
  for i in range(100):
    assert recovery.update(observation(i*.05,frame=1))[0] == 0


def test_model_and_controller_update_rates_give_the_same_ramp():
  outputs = []
  for dt in [.01, .05]:
    recovery = PathRecovery()
    for i in range(round(3./dt)+1):
      t=i*dt
      frame=int(math.floor((t+1e-8)/.05))
      trim,_=recovery.update(observation(t,frame=frame,model_time=min(t,frame*.05)))
    outputs.append(trim)
  assert outputs[0] > 0
  assert outputs[0] == pytest.approx(outputs[1],abs=2e-5)


def model(offset=.33, path_bias=-.29, slope=0.):
  # Lane origin includes the same 4 cm camera correction as the existing model
  # coordinate convention; sloped lanes verify the near-field fit.
  xs=[0.,2.5,5.,7.5,10.,12.,20.,30.,45.]
  center=offset-.04
  line=lambda shift:NS(x=xs,y=[center+slope*x+shift for x in xs])
  return NS(frameId=0,laneLines=[line(-5.),line(-1.65),line(1.65),line(5.)],
            laneLineProbs=[.5,.96,.96,.5],laneLineStds=[.1,.1,.1,.1],
            position=line(path_bias),meta=NS(laneChangeState='off',turnDirection='none'))


def test_model_geometry_fit_removes_lane_heading_and_preserves_offset_sign():
  for offset in [-.33,.33]:
    geometry=lane_geometry(model(offset=offset,path_bias=-offset,slope=.02),4.)
    assert geometry.valid
    assert geometry.lane_offset==pytest.approx(offset)
    assert geometry.path_bias==pytest.approx(-offset)
    assert geometry.lane_slope == pytest.approx(.02)


@pytest.mark.parametrize('direction', [-1., 1.])
def test_trim_eases_as_vehicle_heading_converges_toward_center(direction):
  args = dict(speed=15., lane_offset=direction * .25, path_bias=-direction * .24)
  _, parallel = run(**args)
  _, converging = run(**args, lane_slope=-direction * .005)
  _, already_aimed_at_center = run(**args, lane_slope=-direction * .01)
  assert 0. < direction * converging[-1] < direction * parallel[-1]
  assert already_aimed_at_center[-1] == 0.


@pytest.mark.parametrize('kind', ['low_probability', 'high_uncertainty', 'nan', 'short_path', 'nonmonotonic',
                                  'missing', 'lane_widening', 'lane_outside_road'])
def test_geometry_rejects_unreliable_lane_data(kind):
  m=model()
  if kind=='low_probability':m.laneLineProbs[1]=.89
  elif kind=='high_uncertainty':m.laneLineStds[2]=.36
  elif kind=='nan':m.laneLines[1].y[0]=math.nan
  elif kind=='short_path':m.position=NS(x=[0.,1.],y=[0.,0.])
  elif kind=='nonmonotonic':m.laneLines[1].x=[0.]*9
  elif kind=='missing':m=NS()
  elif kind == 'lane_widening':
    line = m.laneLines[2]
    line.y = [y + min(.5, .04 * x) for x, y in zip(line.x, line.y)]
  elif kind == 'lane_outside_road':
    m.roadEdges = [m.laneLines[0], NS(x=m.laneLines[2].x, y=[y - .4 for y in m.laneLines[2].y])]
    m.roadEdgeStds = [.1, .1]
  assert not lane_geometry(m,4.).valid


def enabled_inputs():
  cp=NS(carName='toyota',carFingerprint='TOYOTA_CAMRY_TSS2',lateralTuning=NS(which=lambda:'torque'))
  controller=NS(use_nnff=False,use_nnff_lite=False)
  toggles=NS(ragepilot_enabled=True,ragepilot_starpilot_response=True,
             car_model='TOYOTA_CAMRY_TSS2',model='toad-pop-v2',model_version='v11',
             ragepilot_profile='observe',ragepilot_lane_centering_assist=False)
  return cp,controller,toggles


def test_baseline_switch_disables_recovery(monkeypatch):
  import openpilot.selfdrive.toad_modeld.path_recovery as recovery_module
  monkeypatch.setattr(recovery_module, 'PATH_RECOVERY_ENABLED', False)
  assert not recovery_enabled(*enabled_inputs())


@pytest.mark.parametrize('model_id', [*MODELS, 'dark-souls', 'north-dakota', 'national-public-radio', 'wd-40'])
def test_camry_recovery_uses_the_same_enable_rules_for_every_model(model_id):
  cp, controller, toggles = enabled_inputs()
  toggles.model = model_id
  toggles.model_version = MODELS[model_id]['version'] if model_id in MODELS else ''
  assert recovery_enabled(cp, controller, toggles)


@pytest.mark.parametrize('kind', ['other_car', 'pid', 'nnff', 'nnff_lite', 'disabled', 'response_off'])
def test_recovery_requires_the_supported_steering_configuration(kind):
  cp,controller,toggles=enabled_inputs()
  if kind=='other_car':cp.carFingerprint='TOYOTA_CAMRY'
  elif kind=='pid':cp.lateralTuning.which=lambda:'pid'
  elif kind=='nnff':controller.use_nnff=True
  elif kind=='nnff_lite':controller.use_nnff_lite=True
  elif kind=='disabled':toggles.ragepilot_enabled=False
  elif kind=='response_off':toggles.ragepilot_starpilot_response=False
  assert not recovery_enabled(cp,controller,toggles)


def exercise_wrapper(**overrides):
  recovery=ModelPathRecovery()
  m=model()
  args=dict(speed=4.,curvature=0.,model_valid=True,enabled=True,active=True,
            override=False,blinker=False)
  args.update(overrides)
  for i in range(401):
    t=10.+i*.01
    m.frameId=i//5
    result=recovery.update(m,now=t,model_time=10.+(i//5)*.05,**args)
  return recovery,m,result,args


def test_wrapper_uses_real_model_geometry_and_yields_to_the_driver():
  recovery,m,result,args=exercise_wrapper()
  assert result>0 and recovery.status['path_recovery_active']
  result=recovery.update(m,now=14.01,model_time=14.,**{**args,'override':True})
  assert result==0 and not recovery.status['path_recovery_active']


@pytest.mark.parametrize('blocker', [None, 'slow', 'brake', 'steer_limited', 'steer_at_limit', 'invalid_output', 'returning'])
@pytest.mark.parametrize('model_id', [*MODELS, 'dark-souls', 'north-dakota', 'national-public-radio'])
def test_camry_control_requests_center_correction_only_with_steering_authority(monkeypatch, blocker, model_id):
  from openpilot.selfdrive.controls import controlsd

  ctrl = controlsd.Controls.__new__(controlsd.Controls)
  ctrl.CP, ctrl.LaC, ctrl.frogpilot_toggles = enabled_inputs()
  ctrl.frogpilot_toggles.model = model_id
  ctrl.frogpilot_toggles.model_version = MODELS[model_id]['version'] if model_id in MODELS else ''
  ctrl.starpilot_path_recovery = ModelPathRecovery()
  ctrl.steer_limited = blocker == 'steer_limited'
  ctrl.LaC.return_limit = .1 if blocker == 'returning' else None

  class State(dict):
    logMonoTime = {}

    def all_checks(self, service_list):
      return 'carOutput' not in service_list or blocker != 'invalid_output'

  output_steer = .9 if blocker == 'steer_at_limit' else 0.
  ctrl.sm = State(carOutput=NS(actuatorsOutput=camry_packet(round(output_steer * 1500))))
  cs = NS(vEgo=4.9 if blocker == 'slow' else 6., canValid=True, steeringPressed=False,
          leftBlinker=False, rightBlinker=False, brakePressed=blocker == 'brake')
  scene = model()
  scene.action = NS(desiredCurvature=0.)
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: now))
  for i in range(61):
    now = 30. + i * .05
    ctrl.camry_driver_time = now-.005
    ctrl.sm.logMonoTime['modelV2'] = round((now - .01) * 1e9)
    ctrl.sm.logMonoTime['carOutput'] = round((now - .005) * 1e9)
    scene.frameId = i
    curvature = ctrl._camry_path_curvature(cs, scene, lateral_active=True)
  if blocker is None:
    assert curvature > 0.  # A path left of center receives a rightward correction.
    assert curvature * cs.vEgo**2 <= PathRecovery.MAX_LAT_ACCEL
  else:
    assert curvature == 0.


@pytest.mark.parametrize('kind',['stale','invalid','turn','lane_change','blinker','limited','disabled'])
def test_wrapper_drops_trim_when_its_runtime_gates_change(kind):
  recovery,m,result,args=exercise_wrapper()
  assert result>0
  model_time=14.
  if kind=='stale':model_time=13.
  elif kind=='invalid':args['model_valid']=False
  elif kind=='turn':m.meta.turnDirection='right'
  elif kind=='lane_change':m.meta.laneChangeState='laneChangeStarting'
  elif kind=='blinker':args['blinker']=True
  elif kind=='limited':args['limited']=True
  elif kind=='disabled':args['enabled']=False
  assert recovery.update(m,now=14.01,model_time=model_time,**args)==0


def test_downstream_curvature_limiter_remains_authoritative():
  from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, MAX_LATERAL_JERK
  from openpilot.common.realtime import DT_CTRL
  recovery,m,_,args=exercise_wrapper()
  requested=recovery.update(m,now=14.01,model_time=14.,**args)
  applied,_=clip_curvature(30.,0.,requested,True,0.)
  assert applied <= MAX_LATERAL_JERK/30.**2*DT_CTRL


def test_geometry_accepts_the_actual_cereal_model_schema():
  from cereal import messaging
  sample=model()
  message=messaging.new_message('modelV2')
  m=message.modelV2
  m.frameId=sample.frameId
  m.laneLineProbs=sample.laneLineProbs
  m.laneLineStds=sample.laneLineStds
  m.init('laneLines',4)
  for i in range(4):
    m.laneLines[i].x=sample.laneLines[i].x
    m.laneLines[i].y=sample.laneLines[i].y
  m.position.x=sample.position.x
  m.position.y=sample.position.y
  assert lane_geometry(m.as_reader(),4.).lane_offset==pytest.approx(.33)


def test_each_lane_probability_must_be_finite_and_in_range():
  m=model()
  m.laneLineProbs[2]=1.01
  assert not lane_geometry(m,4.).valid


def test_controlsd_dedicated_car_state_socket_is_not_a_submaster_subscription():
  from cereal import messaging
  from openpilot.selfdrive.toad_modeld.path_recovery import recovery_inputs_valid
  sm=messaging.SubMaster(['modelV2','liveParameters'])
  for service in sm.data:
    sm.alive[service]=sm.valid[service]=sm.freq_ok[service]=True
  # Reproduce the integration error caught after restart, with real SubMaster.
  with pytest.raises(KeyError,match='carState'):
    sm.all_checks(['modelV2','carState','liveParameters'])
  assert recovery_inputs_valid(sm,NS(canValid=True))
  assert not recovery_inputs_valid(sm,NS(canValid=False))
  sm.alive['modelV2']=False
  assert not recovery_inputs_valid(sm,NS(canValid=True))


@pytest.mark.parametrize('speed', [.5, 4., 20., 35.])
def test_confirmed_recovery_survives_path_threshold_jitter_and_fades_within_limits(speed):
  recovery, outputs = run(speed=speed)
  previous = outputs[-1]
  assert previous > 0 and recovery.confirmed
  for i in range(40):
    t = 8. + i*.05
    bias = -.08 if i % 2 == 0 else -.12
    trim, _ = recovery.update(observation(t, speed=speed, path_bias=bias))
    assert recovery.confirmed
    assert trim > 0
    assert abs(trim-previous) <= min(recovery.CURVATURE_RATE,
                                   recovery.LAT_ACCEL_RATE/speed**2)*.05+1e-12
    previous = trim
  # A sustained weak bias must taper out, rather than hold stale torque or
  # produce a negative target after subtracting the original 10 cm dead band.
  for i in range(180):
    trim, state = recovery.update(observation(10.+i*.05, speed=speed, path_bias=-.08))
    assert 0 <= trim <= previous+1e-12
    assert previous-trim <= min(recovery.CURVATURE_RATE,
                               recovery.LAT_ACCEL_RATE/speed**2)*.05+1e-12
    previous = trim
  assert trim == 0 and state == 'waiting_for_path_bias'
  assert recovery.confirmed
  trim, state = recovery.update(observation(19., speed=speed, path_bias=-.16))
  assert trim > 0 and state == 'recovering'


@pytest.mark.parametrize('changes', [dict(path_bias=-.03), dict(path_bias=.08),
                                      dict(lane_offset=.05), dict(lane_offset=-.20, path_bias=.20)])
def test_hysteresis_never_keeps_old_trim_after_path_recovery_centering_or_reversal(changes):
  recovery, _ = run()
  trim, _ = recovery.update(observation(8., **changes))
  assert trim == 0 and not recovery.confirmed


def test_confirmed_correction_tapers_inside_entry_band():
  recovery, original = run(speed=15.)
  for i in range(40):
    trim, _ = recovery.update(observation(8. + i * .05, speed=15., lane_offset=.075))
  assert 0. < trim < original[-1]
  assert recovery.confirmed


def test_weak_path_bias_cannot_start_a_new_recovery():
  recovery, outputs = run(path_bias=-.08)
  assert outputs == [0.]*len(outputs)
  assert not recovery.confirmed


def test_wrapper_publishes_recovery_version_and_confirmation():
  recovery, _, _, _ = exercise_wrapper()
  assert recovery.status['path_recovery_version'] == PathRecovery.VERSION == 67
  assert recovery.status['path_recovery_confirmed'] is True


@pytest.mark.parametrize('side', [-1., 1.])
def test_near_field_tangent_and_offset_on_a_bend(side):
  curve = side * .003
  scene = model(offset=-side*.30, path_bias=side*.30, slope=.012)
  for line in [*scene.laneLines, scene.position]:
    line.y = [y + .5*curve*x*x for x, y in zip(line.x, line.y)]
  geom = lane_geometry(scene, 18.)
  assert geom.valid
  assert geom.lane_slope == pytest.approx(.012)
  assert geom.lane_curvature == pytest.approx(curve / (1. + .012**2)**1.5)
  assert geom.lane_offset == pytest.approx(-side*.30)
  assert geom.path_bias == pytest.approx(side*.30)


@pytest.mark.parametrize('side', [-1., 1.])
def test_inside_bend_can_only_unwind_a_moderate_model_turn(side):
  args = dict(speed=18., curvature=side*.0032, lane_curvature=side*.0032, lane_offset=-side*.35, path_bias=side*.29)
  _, trims = run(**args)
  assert trims[:20] == [0.]*20
  assert 0. < -side*trims[-1] <= PathRecovery.MAX_LAT_ACCEL / 18.**2
  assert 0. < side*(args['curvature']+trims[-1]) < abs(args['curvature'])
  for changes in (dict(curvature=-args['curvature']), dict(speed=25.), dict(curvature=side*.006),
                  dict(override=True), dict(lane_change=True), dict(lane_curvature=0.), dict(lane_curvature=-side*.0032)):
    assert all(v == 0. for v in run(**(args | changes))[1])


@pytest.mark.parametrize("reason", ["frame_gap", "repeated_frame", "weak_lines", "width_jump",
                                    "changing_width", "path_crossing", "driver", "maneuver"])
def test_conditional_release_requires_new_confirmation(reason):
  recovery, m, trim, args = exercise_wrapper(conditional=True, speed=20.)
  assert trim > 0 and recovery.status['conditional_centering']
  t = 14.18 if reason == 'frame_gap' else 14.05
  m.frameId += int(reason != 'repeated_frame')
  if reason == 'weak_lines':
    m.laneLineProbs[1] = .89
  elif reason == 'width_jump':
    m.laneLines[2].y = [y+.3 for y in m.laneLines[2].y]
  elif reason == 'changing_width':
    m.laneLines[2].y[4] += .3
  elif reason == 'path_crossing':
    m.position.y[2] += .4
  changes = dict(override=reason == 'driver', blinker=reason == 'maneuver')
  assert recovery.update(m, now=t, model_time=t, **{**args, **changes}) == 0.
  assert recovery.status['centering_condition'] == reason
  assert not recovery.status['path_recovery_confirmed']
  m = model()
  for i in range(1, 26):
    m.frameId = 81 + i
    value = recovery.update(m, now=t+i*.05, model_time=t+i*.05, **args)
    if i <= 20:
      assert value == 0.
  assert value > 0.


@pytest.mark.parametrize("speed", [6., 20., 33.])
def test_conditional_centering_is_symmetric_and_preserves_baseline_limits(speed):
  results = []
  for sign in (-1., 1.):
    stock, guarded = ModelPathRecovery(), ModelPathRecovery()
    m = model(offset=sign*.33, path_bias=-sign*.29)
    values = []
    for i in range(120):
      m.frameId = i
      args = dict(speed=speed, curvature=0., now=i*.05, model_time=i*.05, model_valid=True,
                  enabled=True, active=True, override=False, blinker=False)
      baseline = stock.update(m, **args)
      value = guarded.update(m, conditional=True, **args)
      assert value == pytest.approx(baseline)
      values.append(value)
    assert sign*values[-1] > 0
    results.append(values)
  assert results[0] == pytest.approx([-x for x in results[1]])


@pytest.mark.parametrize("side", [-1., 1.])
def test_brief_feedback_lag_preserves_lane_evidence_without_steering_on_limited_ticks(side):
  m = model(offset=side*.33, path_bias=-side*.29)
  recovery = ModelPathRecovery()
  changes = []
  for i in range(240):
    m.frameId = i//5
    limited = i % 23 in (1, 2)
    value = recovery.update(m, now=10.+i*.01, model_time=10.+m.frameId*.05, speed=9., curvature=0.,
                            model_valid=True, enabled=True, active=True, override=False, blinker=False,
                            limited=limited, matched_output=True, conditional=True)
    if limited or i < 100:
      assert value == 0.
    assert 0. <= value*side <= PathRecovery.MAX_LAT_ACCEL / 81.
    if value and changes:
      assert abs(value-changes[-1]) <= PathRecovery.CURVATURE_RATE*.01 + 1e-12
    changes.append(value)
  assert any(changes[105:])


@pytest.mark.parametrize("failure", ["clipped", "prolonged", "stale", "driver", "weak", "blinker"])
def test_feedback_loss_discards_old_evidence(failure):
  recovery, m, trim, args = exercise_wrapper(conditional=True, speed=9.)
  assert trim > 0
  for i in range(1, 16):
    m.frameId = 81+(i-1)//5
    if failure == "weak":
      m.laneLineProbs[1] = .7
    changes = dict(limited=True, matched_output=failure != "clipped", model_valid=failure != "stale",
                   override=failure == "driver", blinker=failure == "blinker")
    assert recovery.update(m, now=14.+i*.01, model_time=14.01+(i-1)//5*.05, **{**args, **changes}) == 0.
    if i == 1 and failure != 'prolonged':
      assert recovery.recovery.evidence_time is None
  m = model()
  m.frameId = 84
  assert recovery.update(m, now=14.2, model_time=14.2, **args) == 0.
  assert not recovery.status['path_recovery_confirmed']


def test_same_packet_match_requires_fresh_finite_unclipped_toyota_output():
  from openpilot.selfdrive.toad_modeld.path_recovery import matched_camry_output
  out = NS(steer=.12, steerOutputCan=180., toadPilotHighTorqueTargetCan=180., toadPilotSteerRequest=True)
  assert matched_camry_output(out, .01)
  assert matched_camry_output(NS(**{**vars(out), 'steerOutputCan': 165.}), .01)
  for age in (-.01, .031, float('nan')):
    assert not matched_camry_output(out, age)
  for bad in [dict(steer=.8), dict(steerOutputCan=164.), dict(toadPilotSteerRequest=False),
              dict(toadPilotHighTorqueTargetCan=float('nan')), dict(steer=float('nan'))]:
    assert not matched_camry_output(NS(**{**vars(out), **bad}), .01)
  assert not matched_camry_output(NS(), .01)


@pytest.mark.parametrize("side", [-1., 1.])
def test_consistent_lane_offset_survives_prediction_jitter_but_releases_at_center(side):
  recovery = ModelPathRecovery()
  for i in range(85):
    bias = .08 if i % 2 else .14
    m = model(offset=.31*side, path_bias=-bias*side)
    m.frameId = i
    args = dict(speed=14., curvature=0., model_valid=True, enabled=True, active=True, override=False,
                blinker=False, conditional=True)
    trim = recovery.update(m, now=10.+i*.05, model_time=10.+i*.05, **args)
    assert 0. <= trim*side <= PathRecovery.MAX_LAT_ACCEL / 14.**2
    if i < 20:
      assert trim == 0.
    else:
      assert trim*side > 0.
  m = model(offset=.31*side, path_bias=-.02*side)
  m.frameId = 85
  assert recovery.update(m, now=14.25, model_time=14.25, **args) == 0.
  assert not recovery.recovery.confirmed


@pytest.mark.parametrize("side", [-1., 1.])
def test_conditional_residual_is_bounded_and_does_not_fight_a_converging_heading(side):
  def response(path, slope=0.):
    r = PathRecovery()
    for i in range(90):
      trim, _ = r.update(observation(i*.05, speed=15., lane_offset=.32*side, path_bias=path*side,
                                      lane_slope=slope*side, track_lane=True))
    return trim*side
  assert 0. < response(-.08) < response(-.25)
  assert response(-.08, -.02) == response(.08) == 0.


def camry_packet(can):
  return NS(steer=can/1500., toadPilotHighTorqueTargetCan=can, steerOutputCan=can, toadPilotSteerRequest=True)


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("case", ["aligned", "wrong_request", "clipped", "invalid", "stale", "fault",
                                  "bad_scale", "late_command", "missing_request", "lost_authority", "prior_clip"])
def test_feedback_alignment_needs_two_exact_timed_returns_and_a_resolved_request(sign, case):
  feedback = ModelPathRecovery().feedback
  feedback.check(camry_packet(sign*135), 10.005, 10.009, True, False)
  feedback.record(10., sign*.1, True)
  feedback.record(10.01, sign*.11, True)
  prior = camry_packet(sign*150)
  if case == "prior_clip":
    prior.toadPilotHighTorqueTargetCan += 1
  feedback.check(prior, 10.015, 10.019, True, False)
  feedback.record(10.029 if case == "late_command" else 10.02, sign*(.14 if case == "wrong_request" else .116),
                  case != "lost_authority")
  out = camry_packet(sign*165)
  if case == "clipped":
    out.toadPilotHighTorqueTargetCan += 1
  if case == "bad_scale":
    out.steer += .002
  if case == "missing_request":
    out.toadPilotSteerRequest = False
  if case == "fault":
    out.steer = math.nan
  blocked, _, aligned = feedback.check(out, 10.025, 10.06 if case == "stale" else 10.029, case != "invalid", True)
  assert aligned == (case == "aligned")
  assert blocked != aligned


def test_repeated_output_holds_only_evidence_and_expired_output_clears_it():
  feedback = ModelPathRecovery().feedback
  out = camry_packet(120)
  assert feedback.check(out, 10., 10.005, True, False) == (False, False, False)
  assert feedback.check(out, 10., 10.015, True, False) == (True, True, False)
  assert feedback.check(out, 10., 10.031, True, False) == (True, False, False)
  out.toadPilotHighTorqueTargetCan += 20
  assert feedback.check(out, 10.04, 10.045, True, False) == (True, False, False)


def test_invalid_scaled_return_and_sustained_mismatch_cannot_enable_alignment():
  feedback = ModelPathRecovery().feedback
  out = camry_packet(120)
  out.steer = .01
  assert feedback.check(out, 10., 10.005, True, False) == (True, False, False)
  for i in range(30):
    t = 20. + i*.01
    cmd = 100 + 9*i
    blocked, _, aligned = feedback.check(camry_packet(cmd-18), t-.005, t-.001, True, i >= 3)
    feedback.record(t, cmd/1500., True)
    if i == 4:
      assert aligned and not blocked
    if i >= 14:
      assert blocked and not aligned


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('veto', ['junction', 'gear', 'left_bsm', 'right_bsm', 'calibration', 'location', 'fault', 'lat_inactive'])
def test_camry_single_line_control_and_immediate_veto(monkeypatch, sign, veto):
  from openpilot.selfdrive.controls import controlsd

  class State(dict):
    def all_checks(self, service_list):
      return True

  ctrl = controlsd.Controls.__new__(controlsd.Controls)
  ctrl.CP, ctrl.LaC, ctrl.frogpilot_toggles = enabled_inputs()
  ctrl.starpilot_path_recovery = ModelPathRecovery()
  ctrl.no_junction_until = 100.
  ctrl.steer_limited = False
  ctrl.sm = State(carOutput=NS(actuatorsOutput=camry_packet(0)), liveCalibration=NS(calStatus='calibrated'),
                  liveLocationKalman=NS(inputsOK=True, sensorsOK=True, posenetOK=True, deviceStable=True))
  cs = NS(vEgo=14., canValid=True, steeringPressed=False, gearShifter='drive', leftBlindspot=False, rightBlindspot=False,
          leftBlinker=False, rightBlinker=False, brakePressed=False)
  m = model()
  xs = [0., 5., 10., 15., 20., 30.]

  def line(y):
    return NS(x=xs, y=[y] * len(xs))

  m.action = NS(desiredCurvature=0.)
  m.laneLines = [None, line(-1.585 + sign*.21), line(1.505 + sign*.21)]
  m.laneLineProbs = [0., .96, .1] if sign > 0 else [0., .1, .96]
  m.laneLineStds = [.15]*3
  m.position = line(0.)
  m.roadEdges = [line(-3.), line(3.)]
  m.roadEdgeStds = [.2, .2]
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: now))
  for i in range(171):
    now = 30. + i * .01
    ctrl.camry_driver_time = now-.005
    m.frameId = i // 5
    ctrl.sm.logMonoTime = dict(modelV2=round((29.995 + m.frameId*.05)*1e9), carOutput=round((now-.005)*1e9),
                               liveCalibration=round((now-.2)*1e9), liveLocationKalman=round((now-.02)*1e9))
    if i == 170:
      if veto == 'junction': ctrl.no_junction_until = now
      if veto == 'gear': cs.gearShifter = 'reverse'
      if veto == 'left_bsm': cs.leftBlindspot = True
      if veto == 'right_bsm': cs.rightBlindspot = True
      if veto == 'calibration': ctrl.sm['liveCalibration'].calStatus = 'uncalibrated'
      if veto == 'location': ctrl.sm.logMonoTime['liveLocationKalman'] = 0
      if veto == 'fault': cs.steerFaultTemporary = True
    request = ctrl._camry_path_curvature(cs, m, lateral_active=i != 170 or veto != 'lat_inactive')
    if i == 169:
      assert sign*request > 0.
      assert ctrl.starpilot_path_recovery.status['path_recovery_active']
  if veto in ('left_bsm', 'right_bsm'):
    # The blind-spot sensor only gates lane changes.
    assert sign*request > 0. and ctrl.starpilot_path_recovery.status['path_recovery_active']
    return
  assert request == 0.
  assert not ctrl.starpilot_path_recovery.status['path_recovery_active']


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('speed', [6., 15., 30.])
def test_early_conditional_response_needs_thirteen_frames_and_keeps_existing_limits(side, speed):
  m = model(offset=.27*side, path_bias=-.22*side)
  r = ModelPathRecovery()
  previous = 0.
  for tick in range(300):
    m.frameId = tick // 5
    trim = r.update(m, speed=speed, curvature=0., now=tick*.01+.005, model_time=m.frameId*.05, model_valid=True,
                    enabled=True, active=True, override=False, blinker=False, conditional=True,
                    matched_output=True, clearance_allowed=True, confidence_pct=70)
    if tick < 60:
      assert trim == 0.
    else:
      assert 0. < trim*side <= PathRecovery.MAX_LAT_ACCEL / speed**2 + 1e-12
    assert abs(trim - previous) <= min(PathRecovery.CURVATURE_RATE, PathRecovery.LAT_ACCEL_RATE/speed**2)*.01 + 1e-12
    previous = trim


@pytest.mark.parametrize('interruption', ['wide', 'lower_confidence', 'missing_feedback', 'unclear_junction',
                                          'skipped_frame', 'smaller_offset', 'weaker_path', 'approaching_center'])
def test_early_confirmation_does_not_generalize_to_ordinary_or_ambiguous_evidence(interruption):
  r = ModelPathRecovery()
  m = model(offset=.14 if interruption == 'smaller_offset' else .27,
            path_bias=-.09 if interruption == 'weaker_path' else -.22,
            slope=-.02 if interruption == 'approaching_center' else 0.)
  if interruption == 'wide':
    for i, shift in [(1, -.3), (2, .3)]:
      m.laneLines[i].y = [y+shift for y in m.laneLines[i].y]
  for frame in range(21):
    m.frameId = frame + int(interruption == 'skipped_frame' and frame >= 10)
    m.laneLineProbs[1] = .84 if interruption == 'lower_confidence' and frame == 10 else .95
    value = r.update(m, now=frame*.05, model_time=frame*.05, speed=15., curvature=0., model_valid=True,
                     enabled=True, active=True, override=False, blinker=False, conditional=True, confidence_pct=70,
                     matched_output=interruption != 'missing_feedback', clearance_allowed=interruption != 'unclear_junction')
    if frame < 20 or interruption == 'approaching_center':
      assert value == 0.
    else:
      assert value > 0.


@pytest.mark.parametrize('reason', ['steering', 'limit', 'blink', 'widening', 'weaker_line', 'junction', 'path_crossing'])
def test_early_trim_ends_immediately_on_conflict(reason):
  m = model()
  r = ModelPathRecovery()
  options = dict(speed=15., curvature=0., enabled=True, active=True, model_valid=True, override=False,
                 blinker=False, conditional=True, clearance_allowed=True, matched_output=True, confidence_pct=70)
  for i in range(15):
    m.frameId = i
    assert (r.update(m, now=i*.05, model_time=i*.05, **options) > 0.) == (i >= 12)
  if reason == 'steering': options['override'] = True
  if reason == 'blink': options['blinker'] = True
  if reason == 'limit': options['limited'] = True
  if reason == 'junction': options['clearance_allowed'] = False
  if reason == 'weaker_line': m.laneLineProbs[2] = .84
  if reason == 'widening': m.laneLines[2].y[4] += .4
  if reason == 'path_crossing': m.position.y[2] += .5
  m.frameId += 1
  assert r.update(m, now=.75, model_time=.75, **options) == 0.
  assert not r.recovery.confirmed


def test_gradual_widening_does_not_get_early_confirmation():
  r = PathRecovery()
  for frame in range(20):
    obs = observation(frame*.05, lane_width=3.+frame*.024, speed=15., early_allowed=True, track_lane=True)
    assert r.update(obs)[0] == 0.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['junction', 'blindspot', 'inactive', 'brake', 'gear', 'missing_car_state', 'signal'])
def test_camry_wide_choice_requires_live_vehicle_and_clear_junction(monkeypatch, side, veto):
  from openpilot.selfdrive.controls import controlsd

  class State(dict):
    def all_checks(self, service_list):
      return True

  ctrl = controlsd.Controls.__new__(controlsd.Controls)
  ctrl.CP, ctrl.LaC, ctrl.frogpilot_toggles = enabled_inputs()
  ctrl.starpilot_path_recovery = ModelPathRecovery()
  ctrl.no_junction_until = 100.
  ctrl.steer_limited = False
  ctrl.lane_confidence_pct = 70
  ctrl.sm = State(carOutput=NS(actuatorsOutput=camry_packet(0)), liveCalibration=NS(calStatus='calibrated'),
                  liveLocationKalman=NS(inputsOK=True, sensorsOK=True, posenetOK=True, deviceStable=True))
  cs = NS(vEgo=16., canValid=True, steeringPressed=False, gearShifter='drive', leftBlindspot=False, rightBlindspot=False,
          leftBlinker=False, rightBlinker=False, brakePressed=False)
  m = model(offset=0., path_bias=0.)
  m.action = NS(desiredCurvature=0.)
  ordinary = model(offset=0., path_bias=0.)
  ordinary.action = m.action
  for i in (1, 2):
    m.laneLines[i].y = [y+(.40 if i == 2 else -.40) for y in m.laneLines[i].y]
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: now))
  for tick in range(-75, 261):
    now = 30. + tick*.01
    ordinary.frameId = m.frameId = 20 + tick//5
    ctrl.sm.logMonoTime = dict(modelV2=round((28.995+m.frameId*.05)*1e9), carOutput=round((now-.005)*1e9),
                               liveCalibration=round((now-.2)*1e9), liveLocationKalman=round((now-.02)*1e9))
    ctrl.camry_driver_time = now-.006
    cs.steeringTorque = side*75. if 55 <= tick < 70 else 0.
    if tick == 260:
      if veto == 'junction': ctrl.no_junction_until = now
      if veto == 'blindspot': cs.leftBlindspot = True
      if veto == 'brake': cs.brakePressed = True
      if veto == 'gear': cs.gearShifter = 'reverse'
      if veto == 'missing_car_state': ctrl.camry_driver_time = None
      if veto == 'signal': cs.rightBlinker = True
    request = ctrl._camry_path_curvature(cs, ordinary if tick < 0 else m, lateral_active=tick < 260 or veto != 'inactive')
    if tick == 259:
      assert side*request < 0.
      assert ctrl.starpilot_path_recovery.status['wide_lane_source'] == 'tug'
  if veto == 'blindspot':
    # The blind-spot sensor only gates lane changes.
    assert side*request < 0. and ctrl.starpilot_path_recovery.status['wide_lane_side'] is not None
    return
  assert not request and ctrl.starpilot_path_recovery.status['wide_lane_side'] is None


def strong_step(r, m, tick, **changes):
  m.frameId = tick//5
  now = 10.005 + tick*.01
  args = dict(speed=15., curvature=0., now=now, model_time=10.+m.frameId*.05, model_valid=True,
              enabled=True, active=True, override=False, blinker=False, conditional=True, confidence_pct=70,
              driver_time=now-.003, matched_output=True, clearance_allowed=True)
  return r.update(m, **{**args, **changes})


@pytest.mark.parametrize('speed', [5., 15., 25., 35.])
def test_strong_corridor_starts_after_eight_fresh_frames_both_directions(speed):
  results = []
  for side in (-1, 1):
    r, m = ModelPathRecovery(), model(offset=side*.24, path_bias=-side*.18)
    out = [strong_step(r, m, i, speed=speed) for i in range(400)]
    assert out[:35] == [0.]*35
    assert all(0 < y*side <= min(.0015, .12/speed**2)+1e-12 for y in out[35:])
    assert max(abs(x-y) for x, y in zip(out, out[1:])) <= .01*min(.0003, .045/speed**2)+1e-12
    assert 24 <= r.status['strong_lane_early_ticks'] <= 30
    results.append(out)
  assert results[0] == pytest.approx([-y for y in results[1]])


@pytest.mark.parametrize('case', ['std', 'at5', 'at10', 'width', 'narrow', 'driver_time', 'missing', 'stale',
                                   'unclear', 'weak', 'slider', 'limit', 'driver', 'blink', 'turn', 'curve', 'center',
                                   'width_drift', 'jump', 'recovering', 'edge', 'off', 'invalid', 'opposite'])
def test_strong_corridor_refuses_shortcuts(case):
  r = ModelPathRecovery()
  for i in range(60):
    m = model(offset=.24, path_bias=-.18)
    args = {}
    if case == 'std': m.laneLineStds[2] = .26
    if case == 'at5': m.position.y[2] += .10
    if case == 'at10': m.position.y[4] += .10
    if case == 'width': m.laneLines[2].y[4] += .17
    if case == 'narrow':
      m.laneLines[1].y = [v+.32 for v in m.laneLines[1].y]
      m.laneLines[2].y = [v-.32 for v in m.laneLines[2].y]
    if case == 'driver_time': args['driver_time'] = 9.
    if case == 'missing': args['driver_time'] = None
    if case == 'stale': args['now'] = 11.+i*.01
    if case == 'unclear': args['clearance_allowed'] = False
    if case == 'weak': m.laneLineProbs[1] = .84
    if case == 'slider':
      args['confidence_pct'] = 90
      m.laneLineProbs[1] = .89
    if case == 'limit': args.update(limited=True, matched_output=False)
    if case == 'driver': args['override'] = True
    if case == 'blink': args['blinker'] = True
    if case == 'turn': m.meta.turnDirection = 'left'
    if case == 'curve': args['curvature'] = .0017
    if case == 'center': m = model(offset=.08, path_bias=-.06)
    if case == 'width_drift':
      m.laneLines[2].y = [y+.024*(i//5) for y in m.laneLines[2].y]
    if case == 'jump' and i >= 25: m = model(offset=.34, path_bias=-.26)
    if case == 'recovering' and i >= 25: m = model(offset=.17, path_bias=-.14)
    if case == 'edge':
      m.roadEdges, m.roadEdgeStds = [m.position], [.1]
    if case == 'off': args['active'] = False
    if case == 'invalid': args['model_valid'] = False
    if case == 'opposite': m.position.y[2] += .4
    assert strong_step(r, m, i, **args) == args.get('curvature', 0.)
  assert r.status['strong_lane_early_ticks'] == 0


@pytest.mark.parametrize('case', ['driver','brake','turn','blink','geometry','junction','output','stale','switch','reversed'])
def test_strong_response_cancels_immediately_and_forgets_evidence(case):
  r, m = ModelPathRecovery(), model()
  for i in range(50):
    trim = strong_step(r, m, i)
  assert trim > 0.
  args = dict(driver=dict(override=True), brake=dict(active=False), blink=dict(blinker=True),
              junction=dict(clearance_allowed=False), output=dict(limited=True, matched_output=False),
              stale=dict(driver_time=8.), switch=dict(confidence_pct=90)).get(case, {})
  if case == 'turn': m.meta.turnDirection = 'left'
  if case == 'geometry': m.laneLines[1].y[2] -= .4
  if case == 'reversed': m = model(offset=-.33, path_bias=.29)
  assert strong_step(r, m, 50, **args) == 0.
  assert not r.recovery.confirmed
  assert not any(strong_step(r, model(), i) for i in range(51,85))


@pytest.mark.parametrize('case', ['skip', 'repeat', 'stalled', 'duplicate_clock'])
def test_strong_camera_timing(case):
  r, m = ModelPathRecovery(), model()
  for i in range(50):
    if case == 'skip':
      value = strong_step(r,m,i+5*int(i>=25))
    elif case == 'repeat':
      value = strong_step(r,m,i%5)
    elif case == 'stalled':
      value = strong_step(r,m,i,model_time=10.+i//5*.05-.08*int(i<25))
    else:
      value = strong_step(r,m,i,model_time=10.+i//5*.05-.05*int(i>=25))
    assert not value


@pytest.mark.parametrize('case', ['short', 'prolonged', 'large', 'stale', 'invalid', 'fault', 'repeated', 'bad_scale'])
def test_feedback_break_never_keeps_a_command_and_requires_verified_recovery(case):
  r, m = ModelPathRecovery(), model()
  for i in range(78):
    now = 10.005+i*.01
    broken = 45 <= i < (53 if case == 'prolonged' else 47)
    packet = camry_packet(100)
    stamp = now-.004
    if broken:
      packet.toadPilotHighTorqueTargetCan = 180 if case == 'large' else 125
      if case == 'stale': stamp -= .06
      if case == 'repeated': stamp = 10.441
      if case == 'invalid': packet.toadPilotSteerRequest = False
      if case == 'bad_scale': packet.steer = .3
    limit, pair, _ = r.feedback.check(packet, stamp, now, not (broken and case == 'fault'), False)
    value = strong_step(r, m, i, matched_output=pair, limited=limit)
    if i == 44: assert value > 0.
    if broken:
      assert limit and not pair and not value and not r.recovery.confirmed
    if 45 <= i < 60: assert value == 0.
    if i == 60 and case == 'short':
      assert 0 < value <= .01*PathRecovery.LAT_ACCEL_RATE/15**2+1e-12
    if case != 'short' and i >= 45:
      assert value == 0.


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('case', ['stable', 'diverge', 'wide_near', 'wide_far', 'weak', 'conflict', 'feedback'])
def test_stable_corridor_tolerates_only_small_far_width_variation(sign, case):
  r = ModelPathRecovery()
  values = []
  for tick in range(58):
    m = model(offset=sign*.25, path_bias=-sign*.18)
    for index, side in [(1, -1), (2, 1)]:
      near = 3.63 if case == 'wide_near' else 3.53
      far = 3.72 if case == 'diverge' else near + (.06 if tick//5 % 2 else .02)
      if case == 'wide_far':
        far = 3.63
      m.laneLines[index].y = [y + .5*side*(near-3.3+(far-near)*min(1., x/12.))
                              for x, y in zip(m.laneLines[index].x, m.laneLines[index].y)]
    if case == 'weak':
      m.laneLineProbs[1] = .84
    if case == 'conflict':
      m.position.y[4] += sign*.30
    values.append(strong_step(r, m, tick, matched_output=case != 'feedback', limited=case == 'feedback'))
  assert not any(values[:35])
  if case == 'stable':
    assert all(0. < sign*v <= .12/15.**2 for v in values[35:])
  else:
    assert not any(values)


def lane_with_dip(side, far=.095):
  m = model(offset=.24*side, path_bias=-.18*side)
  m.position.y[5] = .24*side - .04 - far*side
  return m


@pytest.mark.parametrize('side', [-1, 1])
def test_isolated_far_dip_requires_new_confirmation(side):
  r = ModelPathRecovery()
  m = model(offset=.24*side, path_bias=-.18*side)
  dip = lane_with_dip(side, far=.099)
  for i in range(40):
    value = strong_step(r, m, i)
  assert value*side > 0.
  for i in range(40, 80):
    assert strong_step(r, dip if i < 45 else m, i) == 0.
    assert not r.status['path_recovery_confirmed']
    assert r.status['retained_lane_ticks'] == 0
  assert side*strong_step(r, m, 80) == pytest.approx(.01 * PathRecovery.LAT_ACCEL_RATE / 15**2)
  assert r.status['strong_lane_frames'] == 8


@pytest.mark.parametrize('case', ['too_soon', 'repeated', 'second_dip', 'near', 'middle', 'weak', 'std', 'too_small',
                                  'reversed', 'missing_frame', 'jump', 'closing', 'width', 'unpaired', 'feedback_gap',
                                  'driver', 'braking', 'signal', 'junction', 'stale', 'uncalibrated', 'lost_before_dip'])
def test_far_dip_cannot_extend_unstable_or_ambiguous_lane_evidence(case):
  r = ModelPathRecovery()
  start = 35 if case == 'too_soon' else 40
  for i in range(start+35):
    tick = i + (5 if i >= start+5 and case == 'missing_frame' else 0)
    m = model(offset=.24, path_bias=-.18)
    options = {}
    if start <= i < start+5:
      m = lane_with_dip(1, {'too_small': .089, 'reversed': -.095}.get(case, .095))
      if case in ('near', 'middle'): m.position.y[2 if case == 'near' else 4] = m.position.y[5]
      if case == 'weak': m.laneLineProbs[1] = .84
      if case == 'std': m.laneLineStds[2] = .26
      if case == 'unpaired': options.update(matched_output=False, limited=True)
    if i == start-4 and case == 'lost_before_dip':
      r.feedback.can_keep_observation = True
      options.update(matched_output=False, limited=True)
    if start+5 <= i < start+10:
      if case == 'repeated': m = lane_with_dip(1)
      if case == 'jump': m = model(offset=.33, path_bias=-.21)
      if case == 'closing': m = model(offset=.17, path_bias=-.16)
      if case == 'width':
        for j, shift in ((1, -.10), (2, .10)):
          m.laneLines[j].y = [v+shift for v in m.laneLines[j].y]
      if case == 'feedback_gap':
        r.feedback.can_keep_observation = True
        options.update(matched_output=False, limited=True)
      if case == 'driver': options['override'] = True
      if case == 'braking': options['active'] = False
      if case == 'signal': options['blinker'] = True
      if case == 'junction': options['clearance_allowed'] = False
      if case == 'stale': options['driver_time'] = 9.
      if case == 'uncalibrated': options['model_valid'] = False
    if case == 'second_dip' and start+10 <= i < start+15:
      m = lane_with_dip(1)
    value = strong_step(r, m, tick, **options)
    if i >= start:
      assert not value
      assert r.status['retained_lane_ticks'] == 0


def test_changed_width_needs_fresh_confirmation_after_dip():
  r = ModelPathRecovery()
  for i in range(95):
    m = model(offset=.24, path_bias=-.18)
    if 40 <= i < 45:
      m = lane_with_dip(1)
    if i >= 45:
      # The new frames agree with each other. Their width eventually
      # drifts out of the original range, invalidating only the old lane.
      shift = .05 if i < 65 else .09
      for j, dy in ((1, -shift), (2, shift)):
        m.laneLines[j].y = [y+dy for y in m.laneLines[j].y]
    value = strong_step(r, m, i)
    if i >= 80:
      assert value > 0.
    if 40 <= i < 80:
      assert value == 0.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['short', 'long', 'large', 'weak', 'driver', 'junction', 'fault', 'blink', 'no_driver_time'])
def test_ordinary_lane_evidence_survives_only_short_verified_gaps(side, case):
  r, m = ModelPathRecovery(), model(offset=.32*side, path_bias=-.29*side)
  for i in range(135):
    gap = i % 10 in (1, 2) or (case == 'long' and 91 <= i < 98)
    packet = camry_packet(100)
    if gap:
      packet.toadPilotHighTorqueTargetCan = 170 if case == 'large' else 125
    now = 10.005+i*.01
    limited, paired, _ = r.feedback.check(packet, now-.004, now, not (gap and case == 'fault'), False)
    m.laneLineProbs[1] = .83 if case == 'weak' else .98
    kwargs = dict(limited=limited, matched_output=paired, speed=27., override=gap and case == 'driver',
                  clearance_allowed=not (gap and case == 'junction'), blinker=gap and case == 'blink')
    if gap and case == 'no_driver_time':
      kwargs['driver_time'] = None
    value = strong_step(r, m, i, **kwargs)
    if gap or not paired or case != 'short' or i < 100:
      assert value == 0.
    if i == 100 and case == 'short':
      assert side*value == pytest.approx(.01*PathRecovery.LAT_ACCEL_RATE/27.**2)
    if i == 115 and case == 'short':
      assert side*value == pytest.approx(.01*PathRecovery.LAT_ACCEL_RATE/27.**2)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['matched_first', 'alternating', 'five_unpaired_intervals', 'ten_total_intervals', 'clipped'])
def test_mixed_feedback_pause_has_two_independent_deadlines(side, case):
  r, m = ModelPathRecovery(), model(offset=.30*side, path_bias=-.24*side)
  for i in range(120):
    value = strong_step(r, m, i)
  assert value*side > 0.
  start = r.recovery.evidence_time

  # The first 60 ms are limited with matching feedback. A short mismatch
  # at 60 ms cannot inherit the time already spent with good feedback.
  stop = {'ten_total_intervals': 10, 'five_unpaired_intervals': 8}.get(case, 8)
  for j in range(stop+1):
    if case == 'five_unpaired_intervals':
      unpaired = j >= 3
    elif case in ('alternating', 'ten_total_intervals'):
      unpaired = j % 3 != 0
    else:
      unpaired = j >= 6
    r.feedback.can_keep_observation = case != 'clipped' or not unpaired
    assert strong_step(r, m, 120+j, limited=True, matched_output=not unpaired) == 0.
    assert not r.recovery.confirmed and not r.recovery.trim
    if (case == 'clipped' and j >= 6) or (case in ('five_unpaired_intervals', 'ten_total_intervals') and j == stop):
      assert r.recovery.evidence_time is None
    else:
      assert r.recovery.evidence_time == start

  if case in ('matched_first', 'alternating'):
    assert strong_step(r, m, 129) == 0.  # Wait for a new camera frame.
    assert strong_step(r, m, 130)*side == pytest.approx(.01*PathRecovery.LAT_ACCEL_RATE/15.**2)
    assert r.pause_start is None and r.tracking_gap_start is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('gap_tick', [49, 50, 53, 57])
def test_clear_lane_measurements_survive_brief_feedback_loss_without_carrying_steering(side, gap_tick):
  r = ModelPathRecovery()
  # The lane is consistent for 13 frames, but the offset moved too much
  # for the eight-frame shortcut. Interrupt feedback for one control tick.
  for i in range(76):
    offset = .20 if i < 35 else .30
    m = model(offset=side*offset, path_bias=-side*.20)
    r.feedback.can_keep_observation = True
    gap = i == gap_tick
    trim = strong_step(r, m, i, limited=gap, matched_output=not gap)
    if gap:
      assert r.status['path_recovery_state'] == 'paused'
      assert r.recovery.trim == 0.
    first = max(60, ((gap_tick + 11 + 4)//5)*5)
    if i < first:
      assert trim == 0.
    if i == first:
      assert side*trim == pytest.approx(.01*PathRecovery.LAT_ACCEL_RATE/15.**2)


@pytest.mark.parametrize('reason', ['expired', 'large', 'driver', 'junction', 'weak', 'crossing', 'blinker', 'brake'])
def test_no_early_resume_after_invalid_feedback_or_corridor(reason):
  r, m = ModelPathRecovery(), model()
  for i in range(70):
    gap = 51 <= i < (58 if reason == 'expired' else 53)
    r.feedback.can_keep_observation = reason != 'large'
    args = dict(limited=gap, matched_output=not gap, clearance_allowed=not (gap and reason == 'junction'),
                override=gap and reason == 'driver', blinker=gap and reason == 'blinker', active=not (gap and reason == 'brake'))
    frame = model(path_bias=.25) if reason == 'crossing' and 50 <= i < 55 else m
    frame.laneLineProbs[1] = .60 if reason == 'weak' and 50 <= i < 55 else .96
    value = strong_step(r, frame, i, **args)
    if i >= 51:
      assert value == 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_recent_steady_lane_survives_one_obsolete_measurement(side):
  r = ModelPathRecovery()
  # Nine frames. Only the first and last are too far apart. The last
  # eight still agree within 7 cm, including the two newest frames.
  for i in range(41):
    offset = (.20, .23, .24, .25, .26, .265, .27, .28, .30)[i//5]
    m = model(offset=side*offset, path_bias=-side*.20)
    value = strong_step(r, m, i)
    if i < 35:
      assert value == 0.
    else:
      assert 0. < side*value <= (i-34)*.01*PathRecovery.LAT_ACCEL_RATE/15**2+1.e-12
  assert r.strong_lane.frames == 8
  assert strong_step(r, model(offset=side*.39, path_bias=-side*.21), 45) == 0.
  assert r.strong_lane.frames == 1


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('gap', ['brief', 'long', 'driver', 'conflict', 'wrong_side'])
def test_moderate_bend_requires_a_full_second_and_fresh_feedback(side, gap):
  r = ModelPathRecovery()
  k = side*.00312
  m = model(offset=(-side if gap != 'wrong_side' else side)*.26, path_bias=side*.35)
  for line in [*m.laneLines, m.position]:
    line.y = [y+.5*k*x*x for x,y in zip(line.x, line.y)]
  for tick in range(121):
    lost = 76 <= tick < (83 if gap == 'long' else 78)
    r.feedback.can_keep_observation = True
    v = strong_step(r, m, tick, speed=16.75, curvature=k, limited=lost, matched_output=not lost,
                    override=lost and gap == 'driver', clearance_allowed=not (lost and gap == 'conflict'))
    if lost or tick < 100 or gap != 'brief':
      assert v == k
    else:
      assert 0. < v*side < abs(k)
      assert abs(v-k)*16.75**2 <= (tick-99)*.01*PathRecovery.LAT_ACCEL_RATE+1.e-12


@pytest.mark.parametrize('offset,bias,speed,reason', [
  (-.55,.40,16.75,'lane_offset'), (.44,-.51,30.,'path_bias'), (-.24,.25,35.1,'speed')])
def test_centering_reports_exact_gate_in_consistent_lane(offset, bias, speed, reason):
  r = ModelPathRecovery()
  assert strong_step(r, model(offset=offset, path_bias=bias), 0, speed=speed) == 0.
  assert r.status['centering_condition'] == 'consistent'
  assert r.status['path_recovery_gate'] == reason
  strong_step(r, model(), 5)
  assert r.status['path_recovery_gate'] is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['brief', 'low', 'double', 'prior', 'jump', 'spread', 'driver', 'junction',
                                   'large', 'skipped', 'exit', 'limit', 'blind', 'timing', 'unpaired', 'long'])
def test_moderate_bend_checks_adjacent_frames_before_resuming(side, case):
  r = ModelPathRecovery()
  for i in range(126):
    tick = i + (5 if case == 'skipped' and i >= 105 else 0)
    dip = 100 <= i < 105
    gap = 100 <= i < (107 if case == 'long' else 102)
    after = 105 <= i < 110
    k = side * (.0012 if after and case == 'exit' else .00312)
    offset = .22 + .01 * (i // 5)
    if case == 'jump' and dip:
      offset -= .10
    m = model(offset=-side*offset, path_bias=side*.35)
    for line in [*m.laneLines, m.position]:
      line.y = [y + .5*k*x*x for x, y in zip(line.x, line.y)]
    if dip or (case == 'prior' and 95 <= i < 100) or (case == 'double' and after):
      m.laneLineProbs[1] = .69 if case == 'low' else .79
    if case == 'spread' and dip:
      m.laneLines[2].y[4] += .17
    r.feedback.can_keep_observation = case != 'large'
    args = dict(speed=16.75, curvature=k, limited=gap or (case == 'limit' and after),
                matched_output=not (gap or (case == 'unpaired' and after)),
                override=case == 'driver' and dip,
                clearance_allowed=not ((dip and case == 'junction') or (after and case == 'blind')))
    if after and case == 'timing':
      args['driver_time'] = 9.
    result = strong_step(r, m, tick, **args)
    if i < 105 or case != 'brief':
      assert result == k
    else:
      assert 0. < result*side < abs(k)
      assert abs(result-k)*16.75**2 <= (i-104)*.01*PathRecovery.LAT_ACCEL_RATE+1.e-12


def test_timer_reset_survives_a_restart_between_status_updates():
  r = ModelPathRecovery()
  for tick in range(70):
    lost = tick == 47
    strong_step(r, model(), tick, limited=lost, matched_output=not lost)
  assert r.status['path_recovery_state'] == 'confirming'
  assert r.status['path_recovery_gate'] is None
  assert r.status['centering_last_reset'] == dict(count=1, reason='steering_feedback', measured_s=.45,
                                                   mono=10.475, paired=False, limited=True)
  strong_step(r, model(), 70, override=True)
  assert r.status['centering_last_reset']['count'] == 2
  assert r.status['centering_last_reset']['reason'] == 'driver'


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['none', 'weak', 'limited', 'inexact', 'blind', 'override', 'stale'])
def test_large_offset_measurement_requires_three_strong_frames_and_exact_return(side, veto):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  r, m = ModelPathRecovery(), model(offset=.33*side, path_bias=-.28*side)
  for i in range(35):
    m.laneLineProbs[1] = (.79 if veto == 'weak' else .82) if i < 25 else .94
    assert not paired_step(r, m, i)
  extra = {'stale': dict(model_time=10.), 'blind': dict(clearance_allowed=False),
           'override': dict(override=True), 'limited': dict(blocked=True), 'inexact': dict(error=1)}
  trim = paired_step(r, m, 35, **extra.get(veto, {}))
  if veto == 'none':
    assert 0. < side*trim*15**2 <= .000451
  else:
    assert trim == 0.


def test_late_return_can_start_only_one_ramp_per_confirmed_camera_frame():
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  r, m = ModelPathRecovery(), model(offset=.33, path_bias=-.28)
  for i in range(36):
    assert not paired_step(r, m, i, blocked=i == 35)
  assert paired_step(r, m, 36) > 0.
  assert not paired_step(r, m, 37, blocked=True)
  assert not paired_step(r, m, 38)
  assert not paired_step(r, m, 39)
  assert paired_step(r, m, 40) > 0.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['drift', 'toward_center', 'flat', 'path_recovering', 'jump', 'sudden_width', 'weak',
                                  'blind', 'brake', 'signal', 'override', 'stale', 'invalid', 'blocked', 'inexact',
                                  'late', 'slow', 'fast', 'path_limit', 'no_heading', 'no_growth'])
def test_camry_approaching_line_needs_corroborated_motion_and_current_clearance(side, case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  r = ModelPathRecovery()
  for i in range(36):
    frame = i // 5
    offset = .115 + .015 * frame
    slope = .006
    path = -.36
    if case == 'flat': offset = .14
    if case == 'no_growth': offset = .14 + .006 * frame
    if case == 'no_heading': slope = 0.
    if case == 'toward_center': slope = -.006
    if case == 'path_recovering': path = -.15
    if case == 'jump' and frame >= 5: offset += .09
    if case == 'path_limit' and frame == 7: path = -.51
    m = model(offset=offset*side, path_bias=path*side, slope=slope*side)
    if case == 'sudden_width' and frame == 4:
      m.laneLines[2].y = [y + .2 for y in m.laneLines[2].y]
    if case == 'weak' and frame == 4: m.laneLineProbs[1] = .82
    kwargs = dict(speed={'fast': 36., 'slow': 18.}.get(case, 30.))
    if i == 20:
      if case == 'blind': kwargs['clearance_allowed'] = False
      if case == 'brake': kwargs['active'] = False
      if case == 'signal': kwargs['blinker'] = True
      if case == 'override': kwargs['override'] = True
      if case == 'invalid': kwargs['valid'] = False
      if case == 'stale': kwargs['model_time'] = 9.
    if i == 35:
      if case == 'blocked': kwargs['blocked'] = True
      if case == 'inexact': kwargs['error'] = 1
      if case == 'late': kwargs['model_time'] = 10.342
    trim = paired_step(r, m, i, **kwargs)
    if i < 35 or case != 'drift':
      assert trim == 0.
    else:
      assert side*trim*30**2 == pytest.approx(.00045)
      assert r.status['centering_approach_ticks'] == 1
      assert paired_step(r, m, 36, speed=30., blocked=True) == 0.
      assert not r.recovery.trim


@pytest.mark.parametrize('side', [-1., 1.])
def test_camry_outward_motion_keeps_complete_measurement_window(side):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  r = ModelPathRecovery()
  for i in range(41):
    frame = i//5
    m = model(offset=side*(.12+.013*frame), path_bias=-side*.37, slope=side*.006)
    value = paired_step(r, m, i, speed=30., model_time=10.+frame*.049)
    if i < 40:
      assert value == 0.
    else:
      assert 0. < side*value*30**2 <= .000451


@pytest.mark.parametrize('side', [-1., 1.])
def test_centering_request_interruption_survives_between_heartbeats(side):
  import json
  from openpilot.selfdrive.frogpilot.diagnostics import recovery_snapshot
  r, m = ModelPathRecovery(), model(offset=.24*side, path_bias=-.18*side)
  values = [strong_step(r, m, i, speed=27.) for i in range(90)]
  active = [i for i, v in enumerate(values) if v]
  assert active and r.status['centering_run_ticks'] == len(active)
  assert r.status['centering_last_run'] is None
  assert strong_step(r, m, 90, speed=27., limited=True) == 0.
  assert r.status['centering_run_ticks'] == 0
  ended = r.status['centering_last_run']
  assert ended['reason'] == 'limited_feedback' and ended['limited'] and ended['paired']
  assert ended['ticks'] == len(active) and ended['count'] == 1
  assert ended['start'] == pytest.approx(10.005+.01*active[0])
  assert ended['last'] == pytest.approx(10.895)
  assert ended['peak_mps2'] == pytest.approx(max(values, key=abs)*27**2, abs=.000006)
  for i in range(91, 110):
    strong_step(r, m, i, speed=27.)
  assert r.status['centering_last_run'] == ended
  status = dict(r.status, published_at_unix=50.)
  params = {'ToadPilotSteeringStatus': json.dumps(status)}
  assert recovery_snapshot(params, 50.1)['last_run'] == ended
  assert recovery_snapshot(params, 52.) is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['none', 'speed', 'brake', 'gas', 'standstill', 'gear', 'blind', 'driver', 'fault',
                                  'turn', 'signal', 'maneuver', 'stale', 'localizer', 'inactive', 'missing', 'wide',
                                  'weak', 'opposite', 'jump', 'feedback', 'skip', 'returning', 'unpaired'])
def test_camry_crawl_requires_continuous_two_line_evidence(monkeypatch, side, veto):
  from openpilot.selfdrive.controls import controlsd

  class State(dict):
    def all_checks(self, service_list):
      return True

  ctrl = controlsd.Controls.__new__(controlsd.Controls)
  ctrl.CP, ctrl.LaC, ctrl.frogpilot_toggles = enabled_inputs()
  ctrl.starpilot_path_recovery = ModelPathRecovery()
  ctrl.no_junction_until = 0.
  ctrl.steer_limited = False
  ctrl.lane_confidence_pct = 70
  ctrl.sm = State(carOutput=NS(actuatorsOutput=camry_packet(150)), liveCalibration=NS(calStatus='calibrated'),
                  liveLocationKalman=NS(inputsOK=True, sensorsOK=True, posenetOK=True, deviceStable=True))
  cs = NS(vEgo=3.5, canValid=True, steeringPressed=False, steeringTorque=0., gearShifter='drive', leftBlindspot=False,
          rightBlindspot=False, leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False,
          standstill=False, steerFaultTemporary=False)
  m = model(offset=.28*side, path_bias=-.26*side)
  m.action = NS(desiredCurvature=0.)
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: now))
  r = ctrl.starpilot_path_recovery
  for i in range(101):
    now = 30. + i*.01
    m.frameId = i//5
    ctrl.sm.logMonoTime = dict(modelV2=round((29.995+m.frameId*.05)*1e9), carOutput=round((now-.004)*1e9),
                               liveCalibration=round((now-.2)*1e9), liveLocationKalman=round((now-.02)*1e9))
    ctrl.camry_driver_time = now-.003
    if i == 100:
      if veto == 'speed': cs.vEgo = 1.99
      if veto == 'brake': cs.brakePressed = True
      if veto == 'gas': cs.gasPressed = True
      if veto == 'standstill': cs.standstill = True
      if veto == 'gear': cs.gearShifter = 'reverse'
      if veto == 'blind': cs.rightBlindspot = True
      if veto == 'driver': cs.steeringPressed = True
      if veto == 'fault': cs.steerFaultTemporary = True
      if veto == 'turn': m.meta.turnDirection = 'right'
      if veto == 'signal': cs.leftBlinker = True
      if veto == 'maneuver': m.meta.laneChangeState = 'laneChangeStarting'
      if veto == 'stale': ctrl.sm.logMonoTime['modelV2'] -= 120000000
      if veto == 'localizer': ctrl.sm['liveLocationKalman'].deviceStable = False
      if veto == 'missing': ctrl.camry_driver_time = None
      if veto == 'weak': m.laneLineProbs[1] = .69
      if veto == 'wide': m.laneLines[2].y = [y+.5 for y in m.laneLines[2].y]
      if veto == 'opposite': m.position = model(offset=.28*side, path_bias=.24*side).position
      if veto == 'jump':
        m = model(offset=.40*side, path_bias=-.35*side)
        m.frameId, m.action = i//5, NS(desiredCurvature=0.)
      if veto == 'feedback': ctrl.sm.logMonoTime['carOutput'] -= 10000000
      if veto == 'skip': m.frameId += 1
      if veto == 'returning': ctrl.LaC.return_limit = .1
      if veto == 'unpaired': ctrl.sm['carOutput'].actuatorsOutput.toadPilotHighTorqueTargetCan = 180
    request = ctrl._camry_path_curvature(cs, m, lateral_active=i != 100 or veto != 'inactive')
    r.feedback.record(now+.001, .1, True)
    assert not r.status['wide_lane_side'] and not r.status['one_line_request_ticks']
    if i < 60:
      assert request == 0.
    if i == 99:
      assert 0. < request*side <= .0015 and r.status['path_recovery_active']
  assert (request*side > 0.) == (veto in ('none', 'blind'))


def test_crawl_pause_requires_reconfirmation_without_reusing_a_command():
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=.30, path_bias=-.28)

  def step(i, **kw):
    return paired_step(r, m, i, speed=3.5, traffic_centering=True, **kw)

  assert max(step(i) for i in range(96)) > .00005
  assert step(96, blocked=True) == 0.
  assert all(step(i) == 0. for i in range(97, 100))
  assert step(100) == pytest.approx(.000003)
  assert step(101, error=22) == 0.
  assert all(step(i) == 0. for i in range(102, 113))
  assert step(115, error=60) == 0.
  assert all(step(i) == 0. for i in range(116, 171))


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['none', 'gas', 'brake', 'blind', 'signal', 'driver', 'gear', 'standstill', 'fault',
                                  'turn', 'lane_change', 'stale_model', 'weak', 'speed', 'clip', 'curve', 'invalid'])
def test_camry_traffic_smoothing_keeps_wheel_feedback_and_trim_immediate(side, veto):
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller

  ctrl = controller()
  cs = NS(vEgo=5., canValid=True, steeringPressed=False, steeringTorque=0., gearShifter='drive',
          steeringAngleDeg=side*2., steeringRateDeg=0., leftBlindspot=False, rightBlindspot=False,
          leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False,
          standstill=False, steerFaultTemporary=False, steerFaultPermanent=False)
  params = NS(roll=0., angleOffsetDeg=0.)
  m = model(offset=side*.28, path_bias=-side*.28)
  m.action = NS(desiredCurvature=side*.0004)
  wheel = 0.
  vm = NS(calc_curvature=lambda angle, speed, roll: -side*wheel if angle else 0.)

  def step(curvature, clip=False):
    return ctrl.update(True, cs, vm, params, True, side*curvature, clip, .42, None, m, None)[2]

  for _ in range(4):
    step(.0004)
  gain = 1. + (14./5.)**2
  # Only the unmodified model request enters the moving average.
  assert step(.0005).error*side == pytest.approx(.0005*25*gain)
  wheel = .0001
  assert step(.0004).error*side == pytest.approx(.0003*25*gain)
  m.action.desiredCurvature = side*.00052
  if veto == 'gas': cs.gasPressed = True
  if veto == 'brake': cs.brakePressed = True
  if veto == 'blind': cs.leftBlindspot = True
  if veto == 'signal': cs.rightBlinker = True
  if veto == 'driver': cs.steeringPressed = True
  if veto == 'gear': cs.gearShifter = 'reverse'
  if veto == 'standstill': cs.standstill = True
  if veto == 'fault': cs.steerFaultPermanent = True
  if veto == 'turn': m.meta.turnDirection = 'right'
  if veto == 'lane_change': m.meta.laneChangeState = 'preLaneChange'
  if veto == 'stale_model': m.action.desiredCurvature = math.nan
  if veto == 'weak': m.laneLineProbs[2] = .89
  if veto == 'speed': cs.vEgo = 2.99
  if veto == 'curve': m.action.desiredCurvature = side*.005
  if veto == 'invalid': cs.canValid = False
  error = step(.00052, veto == 'clip').error*side
  if veto == 'none':
    assert error == pytest.approx((.00044-wheel)*25*gain)
    wheel = .00051
    assert step(.00052).error*side >= 0.
    assert not ctrl.error_filter.errors
  else:
    assert not ctrl.traffic_filter.errors
    if veto != 'speed':
      assert error == pytest.approx((.00052-wheel)*25*gain)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['ordinary', 'weak', 'slow', 'blind', 'inexact', 'small', 'closing'])
def test_highway_bias_ramp_after_a_feedback_pause(side, case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r = ModelPathRecovery()
  v = 21. if case == 'slow' else 30.
  m = model(offset=.26*side, path_bias=side*(-.13 if case == 'small' else -.24),
            slope=side*(-.002 if case == 'closing' else 0.))
  if case == 'weak':
    m.laneLineProbs[1] = .94
  values = []
  for i in range(170):
    trim = paired_step(r, m, i, speed=v, clearance_allowed=case != 'blind',
                       blocked=i == 120, error=1 if case == 'inexact' else 0)
    values.append(side*trim*v*v)
  assert values[120] == 0.
  start = next(i for i in range(121, 126) if values[i])
  assert values[start] == pytest.approx(.00045)
  if case == 'ordinary':
    assert values[start+1] - values[start] == pytest.approx(.00135)
    assert .011 <= values[start+9] < .013
    assert values[-1] - values[-2] == pytest.approx(.00045)
  else:
    assert values[126] - values[125] == pytest.approx(.00045)
  assert max(values) <= .12 and min(values) >= 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_highway_steering_damping_never_amplifies_or_stores_a_ramp(side):
  from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import SteeringRebound

  r = SteeringRebound()
  assert r.damp_increase(.1*side, True) == .1*side
  assert r.damp_increase(.116*side, True) == pytest.approx(.106*side)
  assert r.damp_increase(.116*side, True) == .116*side
  for value in (.10, -.12, -.21, -.5, -.46):
    assert r.damp_increase(side*value, True) == value*side
  assert r.damp_increase(-.47*side, False) == -.47*side
  assert r.damp_increase(-.48*side, True) == -.48*side


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['none', 'conflict', 'blind', 'outside', 'weak', 'feedback', 'driver'])
def test_freeway_bend_initial_response_only_unwinds_supported_inside_offset(side, veto):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r = ModelPathRecovery()
  v, k = 25., side*.0016
  offset = side*.30 if veto == 'outside' else -side*.30
  m = model(offset=offset, path_bias=-offset)
  for line in [*m.laneLines, m.position]:
    line.y = [y+.5*k*x*x for x, y in zip(line.x, line.y)]
  if veto == 'conflict':
    line = m.laneLines[1]
    line.y = [y-.35*k*x*x for x, y in zip(line.x, line.y)]
  if veto == 'weak':
    m.laneLineProbs[1] = .94
  outputs = []
  for i in range(122):
    value = paired_step(r, m, i, speed=v, curvature=k, clearance_allowed=veto != 'blind',
                        blocked=i == 110, override=veto == 'driver' and i >= 115,
                        error=1 if veto == 'feedback' else 0)
    assert 0. < side*value <= abs(k)+1e-12
    outputs.append(side*(k-value)*v*v)
  assert max(map(abs, outputs[:100])) < 1.e-10
  assert outputs[110] == 0.
  if veto == 'none':
    assert outputs[115] == pytest.approx(.00045)
    assert outputs[116]-outputs[115] == pytest.approx(.00135)
  else:
    assert outputs[116]-outputs[115] <= .00045001


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('speed,curve', [(3.5, 0.), (15., 0.), (30., 0.), (25., .0016)])
@pytest.mark.parametrize('prediction', [0., .07, -.22])
def test_lane_first_tracks_measured_midpoint_independently_of_path(side, speed, curve, prediction):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r = ModelPathRecovery()
  m = model(offset=.28*side, path_bias=prediction*side)
  k = -side*curve
  for line in [*m.laneLines, m.position]:
    line.y = [y+.5*k*x*x for x, y in zip(line.x, line.y)]
  results = []
  for i in range(310):
    value = paired_step(r, m, i, speed=speed, curvature=k, traffic_centering=speed < 5.,
                        blocked=i == 140, lane_first=True)
    results.append((value-k)*side)
  first = 100 if curve else 60 if speed < 5. else 35
  assert not any(results[:first])
  assert any(results[first:first+6])
  assert not results[140]
  assert results[-1] > 0.
  assert min(results) >= 0. and max(results) <= min(.0015, .12/speed**2)+1e-12
  assert r.status['centering_reference'] == 'midpoint'
  assert r.status['path_recovery_path_bias_m'] == pytest.approx(side*prediction)
  assert r.status['midpoint_ticks'] == sum(bool(value) for value in results)


@pytest.mark.parametrize('case', ['low_prob', 'uncertain', 'edge', 'split', 'heading', 'override', 'blinker', 'lane_change',
                                   'turn', 'clearance', 'stale', 'feedback', 'invalid', 'wrong_bend', 'frame_gap', 'wide', 'large'])
def test_lane_first_releases_on_ambiguity_or_lost_authority(case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=.28, path_bias=0.)
  for i in range(110):
    value = paired_step(r, m, i, lane_first=True)
  assert value > 0.
  args = {}
  if case == 'low_prob': m.laneLineProbs[1] = .69
  if case == 'uncertain': m.laneLineStds[2] = .3
  if case == 'edge':
    m.roadEdges, m.roadEdgeStds = [m.position], [.1]
  if case == 'split': m.laneLines[2].y[-4] += .2
  if case == 'heading': m = model(offset=.28, path_bias=0., slope=-.03)
  if case == 'override': args['override'] = True
  if case == 'blinker': args['blinker'] = True
  if case == 'lane_change': m.meta.laneChangeState = 'laneChangeStarting'
  if case == 'turn': m.meta.turnDirection = 'left'
  if case == 'clearance': args['clearance_allowed'] = False
  if case == 'stale': args['model_valid'] = False
  if case == 'feedback': args['blocked'] = True
  if case == 'invalid': args['valid'] = False
  if case == 'wrong_bend': args['curvature'] = -.0018
  if case == 'wide': m.laneLines[2].y = [y+.65 for y in m.laneLines[2].y]
  if case == 'large': m = model(offset=.51, path_bias=0.)
  first = 120 if case == 'frame_gap' else 110
  # Closing heading should unwind at the bounded release rate. Authority
  # loss or ambiguous geometry must drop the lane request immediately.
  release_rate = min(PathRecovery.INITIAL_CURVATURE_RATE, 3.*PathRecovery.LAT_ACCEL_RATE/15.**2)
  ticks = math.ceil(value/(.01*release_rate)) + 1
  a = [paired_step(r, m, i, lane_first=True, **args) - args.get('curvature', 0.) for i in range(first, first+ticks)]
  if case == 'frame_gap':
    # The stronger ramp can make the release horizon longer than a
    # complete new confirmation window. Check both sides of re-entry.
    assert not any(a[:35])
    assert len(a) > 35 and 0. < a[35] <= PathRecovery.LAT_ACCEL_RATE * .01 / 225. + 1e-10
  elif case == 'heading':
    assert a[-1] == 0. and a[0] < value
    assert all(0. <= b <= a0 for a0, b in zip(a, a[1:]))
  else:
    assert not any(a)


@pytest.mark.parametrize('case', ['supported', 'neutral', 'pause', 'jump', 'skipped'])
def test_lane_first_gradual_width_drift_requires_independent_path_support(case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r = ModelPathRecovery()
  m = model(offset=.30, path_bias=0. if case == 'neutral' else -.28)
  for i in range(145):
    request = paired_step(r, m, i, lane_first=True)
  assert request > 0.
  for i in range(145, 155):
    if i in (145, 150):
      for j, sign in ((1, -1), (2, 1)):
        shift = .09 if case == 'jump' else .045
        m.laneLines[j].y = [y+sign*shift for y in m.laneLines[j].y]
    request = paired_step(r, m, i+(5 if case == 'skipped' else 0), lane_first=True, blocked=case == 'pause' and i == 150)
    if i >= 150:
      assert (request > 0.) == (case == 'supported')
      if case == 'supported':
        assert r.status['centering_reference'] == 'model'


@pytest.mark.parametrize('speed', [3.5, 12., 27.])
@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('weak', [1, 2])
def test_midpoint_tracks_stable_faded_marking_at_selected_threshold(speed, side, weak):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r = ModelPathRecovery()
  m = model(offset=side*.26, path_bias=0.)
  m.laneLineStds[weak] = .30
  args = dict(speed=speed, lane_first=True, traffic_centering=speed < 5., confidence_pct=70)
  outputs = []
  for i in range(160):
    m.laneLineProbs[weak] = (.71, .86, .89)[(i//5) % 3]
    outputs.append(side*paired_step(r, m, i, **args))
  assert not any(outputs[:60])
  assert min(outputs[60:]) > 0. and max(outputs) <= min(.0015, .12/speed**2) + 1e-12
  assert r.status['centering_reference'] == 'midpoint'
  m.laneLineProbs[weak] = .69
  assert paired_step(r, m, 160, **args) == 0.


@pytest.mark.parametrize('veto', ['slider', 'split', 'both_uncertain', 'jump', 'gap', 'override', 'feedback', 'missing',
                                  'signal', 'turn', 'fault', 'age', 'wide', 'opposite'])
def test_midpoint_faded_line_still_requires_consistent_geometry_and_steering(veto):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=.27, path_bias=0.)
  m.laneLineProbs[2], m.laneLineStds[2] = .82, .31
  args = dict(speed=3.5, lane_first=True, traffic_centering=True, confidence_pct=70)
  for i in range(95):
    last = paired_step(r, m, i, **args)
  assert last > 0.
  if veto == 'slider': args['confidence_pct'] = 85
  if veto == 'split': m.laneLines[2].y[-4] += .2
  if veto == 'both_uncertain': m.laneLineStds[1] = .30
  if veto == 'jump': m.laneLines[2].y = [y+.12 for y in m.laneLines[2].y]
  if veto == 'override': args['override'] = True
  if veto == 'feedback': args['blocked'] = True
  if veto == 'missing': m.laneLineProbs[2] = 0.
  if veto == 'signal': args['blinker'] = True
  if veto == 'turn': m.meta.turnDirection = 'left'
  if veto == 'fault': args['valid'] = False
  if veto == 'age': args['model_valid'] = False
  if veto == 'wide': m.laneLines[2].y = [y+.5 for y in m.laneLines[2].y]
  if veto == 'opposite': m.position = model(offset=.27, path_bias=.23).position
  assert paired_step(r, m, 100 if veto == 'gap' else 95, **args) == 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_midpoint_crawl_finishes_return_through_acquisition_band(side):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r = ModelPathRecovery()
  for i in range(130):
    offset = .18 if i < 90 else .14 if i < 110 else .09 if i < 125 else .04
    m = model(offset=side*offset, path_bias=0.)
    m.laneLineProbs[1] = .84 if i >= 70 else .94
    request = paired_step(r, m, i, lane_first=True, speed=3.5, traffic_centering=True, confidence_pct=70)
    if 60 <= i < 125:
      assert side*request > 0.
    elif i >= 125:
      assert request == 0.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['release', 'full_step', 'increase', 'reversal', 'too_far', 'new_run', 'timing',
                                  'prior_clip', 'clip', 'expired', 'wrong_next', 'clipped_next', 'missing_next', 'repeat'])
def test_midpoint_feedback_requires_exact_return_before_and_after_one_toyota_release_step(side, case):
  from openpilot.selfdrive.car.toyota.values import CarControllerParams

  params = CarControllerParams(NS(flags=0, lateralTuning=NS(which=lambda: 'torque')))
  assert params.STEER_DELTA_DOWN == 25 and params.STEER_DELTA_UP == 15
  f = ModelPathRecovery().feedback
  sent = 12 if case == 'reversal' else 200
  step = {'full_step': 25, 'increase': -16, 'too_far': 26}.get(case, 20)
  pending = sent - step
  f.record(10., side*sent/1500, True)
  f.record(10.01, side*sent/1500, True)
  previous = camry_packet(side*sent)
  if case == 'prior_clip':
    previous.toadPilotHighTorqueTargetCan += 1
  f.check(camry_packet(side*sent), 10.005, 10.009, True, False)
  f.check(previous, 10.015, 10.019, True, False)
  f.record(10.02, side*pending/1500, True)
  f.midpoint_active = case != 'new_run'
  if case == 'expired':
    f.lag_start = 9.925
  current = camry_packet(side*sent)
  if case == 'clip':
    current.toadPilotHighTorqueTargetCan += 1
  blocked, _, aligned = f.check(current, 10.018 if case == 'timing' else 10.025, 10.029, True, True)
  if case in ('increase', 'reversal', 'too_far', 'new_run', 'timing', 'prior_clip', 'clip', 'expired'):
    assert blocked and not aligned and f.release_checks == 0
    return
  assert aligned and not blocked and f.release_checks == 1
  f.record(10.03, side*pending/1500, True)
  out = camry_packet(side*(pending+1 if case == 'wrong_next' else pending))
  if case == 'clipped_next':
    out.toadPilotHighTorqueTargetCan += 1
  blocked, _, _ = f.check(out, 10.025 if case == 'repeat' else 10.035, 10.039, case != 'missing_next', False)
  assert blocked == (case not in ('release', 'full_step'))
  assert f.release_misses == int(blocked)
  assert f.pending_release is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('speed', [1.99, 2., 2.5, 4.99, 5.])
def test_midpoint_feedback_walking_speed_smooths_model_steps_only(side, speed):
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller

  ctrl = controller()
  cs = NS(vEgo=speed, canValid=True, steeringPressed=False, steeringTorque=0., gearShifter='drive',
          steeringAngleDeg=side*2., steeringRateDeg=0., leftBlindspot=False, rightBlindspot=False,
          leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False,
          standstill=False, steerFaultTemporary=False, steerFaultPermanent=False)
  m = model(offset=side*.28, path_bias=0.)
  m.action = NS(desiredCurvature=0.)
  params = NS(roll=0., angleOffsetDeg=0.)
  wheel = 0.
  vm = NS(calc_curvature=lambda angle, v, roll: -side*wheel if angle else 0.)

  def step(trim=0.):
    return side*ctrl.update(True, cs, vm, params, True, m.action.desiredCurvature+side*trim,
                            False, .42, None, m, None)[2].p

  for _ in range(3):
    step()
  gain = speed**2 + (15.-.2*speed)**2
  m.action.desiredCurvature = side*.0006
  cap = 0. if speed < 2. else (.02 if speed < 5. else .01)*ctrl.torque_params.latAccelFactor
  assert step() == pytest.approx(gain*.0006-cap)
  assert step() == pytest.approx(gain*.0006-min(cap, gain*.0002))
  assert step() == pytest.approx(gain*.0006)
  assert step(.0001) == pytest.approx(gain*.0007)
  wheel = .0002
  assert step() == pytest.approx(gain*.0004)
  cs.steeringPressed = True
  m.action.desiredCurvature = side*.0001
  assert step() == pytest.approx(-gain*.0001)
  assert not ctrl.traffic_filter.errors


@pytest.mark.parametrize('side', [-1, 1])
def test_midpoint_feedback_unwinds_before_opposing_turn_when_already_converging(side):
  r = PathRecovery()
  values = []
  for i in range(240):
    k = -side*.0014
    obs = observation(.005+i*.01, frame=i//5, model_time=(i//5)*.05, speed=3., curvature=k,
                      lane_offset=side*.28, path_bias=0., lane_slope=-side*.002, traffic_centering=True,
                      track_lane=True, verified_frame=True, midpoint=True)
    values.append(side*r.update(obs)[0])
  assert min(values) == 0.
  assert max(values) == pytest.approx(.0001)
  assert values[-1] == pytest.approx(.0001)
  assert r.update(replace(obs, now=2.405, frame=48, model_time=2.4, override=True))[0] == 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_midpoint_feedback_shares_small_rises_without_storing_a_command(side):
  from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import SteeringRebound

  r = SteeringRebound()
  def step(u, eligible=True):
    return side*r.split_increase(side*u, eligible)

  assert step(.10) == .10
  assert step(.118) == pytest.approx(.109)
  assert step(.118) == .118
  assert step(.10) == .10
  assert step(.118) == pytest.approx(.109)
  assert step(.105) == .105
  assert step(-.12) == -.12
  assert step(-.136, False) == -.136
  assert step(-.152) == -.152
  assert step(-.23) == -.23
  assert step(0.) == 0.
  assert step(.01) == .01
  assert step(.79) == .79
  assert step(.805) == .805


@pytest.mark.parametrize('speed', [8., 15., 22., 25., 35.])
@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['none', 'override', 'blink', 'blind', 'weak', 'fault', 'gas', 'brake',
                                  'clip', 'lane_change', 'invalid', 'bad_model', 'inactive'])
def test_midpoint_feedback_shares_only_small_steady_model_increases(side, speed, veto):
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller

  ctrl = controller()
  ctrl.update_live_torque_params(2., 0., 0.)
  cs = NS(vEgo=speed, canValid=True, steeringPressed=False, steeringTorque=0., gearShifter='drive',
          steeringAngleDeg=side*2., steeringRateDeg=0., leftBlindspot=False, rightBlindspot=False,
          leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False, standstill=False,
          steerFaultTemporary=False, steerFaultPermanent=False)
  m = model(offset=side*.28, path_bias=0.)
  m.action = NS(desiredCurvature=0.)
  params = NS(roll=0., angleOffsetDeg=0.)
  vm = NS(calc_curvature=lambda angle, v, roll: 0.)

  def step(base, trim=0., check=False):
    m.action.desiredCurvature = side*base/speed**2
    if check and veto == 'bad_model':
      m.action.desiredCurvature = math.nan
    _, _, state = ctrl.update(not (check and veto == 'inactive'), cs, vm, params, True,
                              side*(base+trim)/speed**2, check and veto == 'clip', .42, None, m, None)
    return side*state.f

  assert step(.04) == pytest.approx(.04)
  if veto == 'override': cs.steeringPressed = True
  if veto == 'blink': cs.rightBlinker = True
  if veto == 'blind': cs.leftBlindspot = True
  if veto == 'weak': m.laneLineProbs[2] = .8
  if veto == 'fault': cs.steerFaultTemporary = True
  if veto == 'gas': cs.gasPressed = True
  if veto == 'brake': cs.brakePressed = True
  if veto == 'lane_change': m.meta.laneChangeState = 'preLaneChange'
  if veto == 'invalid': cs.canValid = False
  ff = step(.06, .01, True)
  if veto == 'none':
    assert ff == pytest.approx(.06)
    assert step(.06, .01) == pytest.approx(.07)
    assert step(.06) == pytest.approx(.06)
    assert step(.04) == pytest.approx(.04)
    assert step(.11) == pytest.approx(.11)
  else:
    assert ff == pytest.approx(0. if veto == 'inactive' else .07)
    assert ctrl.base_demand is None and ctrl.rebound.last_demand is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['none', 'blocked', 'driver', 'blink', 'jump', 'lost'])
def test_midpoint_reuses_only_measured_two_line_bias_on_bend_exit(side, veto):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=.32*side, path_bias=-.23*side)
  # The near boundaries support lane tracking throughout. The inside
  # bend initially disagrees with their radius, then flattens.
  for line in [*m.laneLines, m.position]:
    line.y = [y-.5*side*.00042*x*x for x, y in zip(line.x, line.y)]
  for i in range(40):
    paired_step(r, m, i, speed=24., curvature=-side*.0012, lane_first=True)
  if veto == 'jump':
    for line in [*m.laneLines, m.position]:
      line.y = [y+.12*side for y in line.y]
  if veto == 'lost':
    m.laneLineProbs[2] = .32
  k = -side*.0007
  value = paired_step(r, m, 40, speed=24., curvature=k, lane_first=True,
                      blocked=veto == 'blocked', override=veto == 'driver', blinker=veto == 'blink')
  if veto == 'none':
    assert r.status['centering_reference'] == 'midpoint'
    assert 0. < (value-k)*side*24.**2 <= .000451
  else:
    assert value == k


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['none', 'unwind', 'tighten', 'blind', 'weak', 'driver', 'turn', 'clip', 'larger', 'rate'])
def test_camry_bend_filter_requires_steady_verified_lines_and_no_tightening(side, veto):
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller

  speed = 25.
  ctrl = controller()
  ctrl.update_live_torque_params(2., 0., 0.)
  cs = NS(vEgo=speed, canValid=True, steeringPressed=False, steeringTorque=0., gearShifter='drive',
          steeringAngleDeg=side*2., steeringRateDeg=0., leftBlindspot=False, rightBlindspot=False,
          leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False, standstill=False,
          steerFaultTemporary=False, steerFaultPermanent=False)
  m = model(offset=side*.28, path_bias=0.)
  m.action = NS(desiredCurvature=0.)
  params = NS(roll=0., angleOffsetDeg=0.)
  vm = NS(calc_curvature=lambda angle, v, roll: 0.)

  def step(base, trim=0., check=False):
    m.action.desiredCurvature = side*base/speed**2
    _, _, state = ctrl.update(True, cs, vm, params, True,
                              side*(base+trim)/speed**2, check and veto == 'clip', .42, None, m, None)
    return side*state.f

  assert step(.72) == pytest.approx(.72)
  if veto == 'blind': cs.leftBlindspot = True
  if veto == 'weak': m.laneLineProbs[1] = .75
  if veto == 'driver': cs.steeringPressed = True
  if veto == 'turn': m.meta.turnDirection = 'left'
  if veto == 'rate': cs.steeringRateDeg = 7.
  base = 1.1 if veto == 'larger' else .74
  trim = {'unwind': -.01, 'tighten': .01}.get(veto, 0.)
  ff = step(base, trim, True)
  if veto in ('none', 'unwind'):
    assert ff == pytest.approx(.73+trim)
    assert step(base, trim) == pytest.approx(base+trim)
  else:
    assert ff == pytest.approx(base+trim)
    assert ctrl.base_demand is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('speed', [12., 15., 22., 25., 35.])
def test_midpoint_model_step_is_separate_from_trim_and_wheel_feedback(side, speed):
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller

  ctrl = controller()
  ctrl.update_live_torque_params(2., 0., 0.)
  cs = NS(vEgo=speed, canValid=True, steeringPressed=False, steeringTorque=0., gearShifter='drive',
          steeringAngleDeg=side*2., steeringRateDeg=0., leftBlindspot=False, rightBlindspot=False,
          leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False, standstill=False,
          steerFaultTemporary=False, steerFaultPermanent=False)
  m = model(offset=side*.28, path_bias=-side*.24)
  params = NS(roll=0., angleOffsetDeg=0.)
  vm = NS(calc_curvature=lambda angle, v, roll: -side*.01/v**2 if angle else 0.)

  def step(base, trim=0., eligible=True):
    m.action = NS(desiredCurvature=side*base/speed**2)
    state = ctrl.update(True, cs, vm, params, False, side*(base+trim)/speed**2,
                        False, .42, None, m, None, centering=eligible)[2]
    assert state.actualLateralAccel == pytest.approx(side*.01)
    assert state.desiredLateralAccel == pytest.approx(side*(base+trim))
    return side*state.f

  for _ in range(15):
    assert step(.04) == pytest.approx(.04)
  # The current trim is added and removed immediately, even with a full
  # straight-road history. A large change discards the previous model.
  assert step(.055, .007) == pytest.approx(.048)
  assert step(.055) == pytest.approx(.042)
  assert [step(.055) for _ in range(13)] == pytest.approx([.043+i*.001 for i in range(13)])
  assert step(.004) == pytest.approx(.004)
  assert len(ctrl.straight_samples) == 1
  assert step(.034) == pytest.approx(.019)
  assert step(.064) == pytest.approx(.044)  # capped at .02
  assert step(.064, eligible=False) == pytest.approx(.064)
  assert not ctrl.model_samples and not ctrl.straight_samples

  # Turn entry and exit must not inherit a straight or bend history.
  assert step(.04) == pytest.approx(.04)
  for _ in range(5):
    assert step(.21) == pytest.approx(.21)
  assert not ctrl.straight_samples
  if speed >= 22.:
    assert step(.23, .007) == pytest.approx(.221)
    assert step(.23) == pytest.approx(.218)
    assert [step(.23) for _ in range(3)] == pytest.approx([.222, .226, .230])
  else:
    assert step(.215, .007) == pytest.approx(.218)
    assert step(.215) == pytest.approx(.212)
    assert step(.235) == pytest.approx(.225)
    assert len(ctrl.model_samples) == 1
  assert step(.012) == pytest.approx(.012)
  assert not ctrl.model_samples and len(ctrl.straight_samples) == 1


@pytest.mark.parametrize('case', ['driver', 'brake', 'pedal', 'signal', 'weak', 'blind', 'turn', 'lane_change',
                                  'fault', 'can', 'clip', 'fast_wheel', 'speed', 'inactive', 'bad_model', 'no_midpoint'])
def test_midpoint_model_step_clears_history_on_veto(case):
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller

  ctrl = controller()
  cs = NS(vEgo=15., canValid=True, steeringPressed=False, steeringTorque=0., gearShifter='drive',
          steeringAngleDeg=0., steeringRateDeg=0., leftBlindspot=False, rightBlindspot=False,
          leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False, standstill=False,
          steerFaultTemporary=False, steerFaultPermanent=False)
  m = model()
  m.action = NS(desiredCurvature=.0002)
  params = NS(roll=0., angleOffsetDeg=0.)
  vm = NS(calc_curvature=lambda angle, v, roll: 0.)
  for _ in range(5):
    ctrl.update(True, cs, vm, params, False, .0002, False, .42, None, m, None, centering=True)
  assert len(ctrl.straight_samples) == 5
  if case == 'driver': cs.steeringPressed = True
  if case == 'brake': cs.brakePressed = True
  if case == 'pedal': cs.gasPressed = True
  if case == 'signal': cs.leftBlinker = True
  if case == 'weak': m.laneLineProbs[2] = .84
  if case == 'blind': cs.rightBlindspot = True
  if case == 'turn': m.meta.turnDirection = 'right'
  if case == 'lane_change': m.meta.laneChangeState = 'laneChangeStarting'
  if case == 'fault': cs.steerFaultTemporary = True
  if case == 'can': cs.canValid = False
  if case == 'fast_wheel': cs.steeringRateDeg = 8.
  if case == 'speed': cs.vEgo = 11.9
  if case == 'bad_model': m.action.desiredCurvature = math.nan
  ctrl.update(case != 'inactive', cs, vm, params, False, .00021, case == 'clip', .42, None, m, None,
              centering=case != 'no_midpoint')
  assert not ctrl.model_samples and not ctrl.straight_samples


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['lane_first', 'override', 'blinker', 'active', 'valid', 'clearance_allowed', 'model_valid', 'blocked'])
def test_midpoint_filter_requires_live_paired_ordinary_guidance(side, veto):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=side*.28, path_bias=-side*.22)
  for i in range(110):
    paired_step(r, m, i, lane_first=True)
  assert r.tracking_midpoint
  options = {'lane_first': True, veto: veto in ('override', 'blinker', 'blocked')}
  paired_step(r, m, 110, **options)
  assert not r.tracking_midpoint


@pytest.mark.parametrize('entry', [True, False])
def test_midpoint_switch_records_reference_without_claiming_a_direction_change(entry):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=.28, path_bias=-.22)
  for i in range(110):
    paired_step(r, m, i, lane_first=not entry)
  assert r.recovery.confirmed
  paired_step(r, m, 110, lane_first=entry)
  assert r.status['centering_last_reset']['reason'] == ('midpoint_entry' if entry else 'midpoint_exit')
  if not r.recovery.trim:
    assert r.status['centering_last_run']['reason'] == ('midpoint_entry' if entry else 'midpoint_exit')


@pytest.mark.parametrize('case', ['steady', 'short', 'gap', 'width', 'unpaired', 'opposing_path', 'lost'])
def test_midpoint_filter_observes_steady_lane_before_use(case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=.26, path_bias=-.21)
  for i in range(35):
    paired_step(r, m, i, lane_first=True)
    assert not r.tracking_midpoint
  if case == 'short':
    return
  if case == 'width':
    m.laneLines[2].y = [y+.22 for y in m.laneLines[2].y]
  elif case == 'lost':
    m.laneLineProbs[1] = .1
  elif case == 'opposing_path':
    m = model(offset=.26, path_bias=.23)
  paired_step(r, m, 40 if case == 'gap' else 35, lane_first=True, error=28 if case == 'unpaired' else 0)
  assert r.tracking_midpoint == (case == 'steady')


@pytest.mark.parametrize('weak_line', [1, 2])
def test_midpoint_filter_waits_for_eight_reliable_frames_after_faded_paint(weak_line):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=.26, path_bias=-.21)
  for i in range(100):
    paired_step(r, m, i, lane_first=True)
  assert r.tracking_midpoint
  for i in range(100, 141):
    m.laneLineProbs[weak_line] = .84 if i < 105 else .95
    # Ordinary midpoint guidance remains available at the selected floor.
    assert paired_step(r, m, i, lane_first=True) > 0.
    assert r.tracking_midpoint == (i == 140)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('speed,base,expected', [(13.45, .20, False), (13.45, -.20, True), (13.45, .10, True),
                                                 (25., .42, False), (25., -.42, True), (25., .28, True)])
def test_midpoint_filter_reserves_room_for_correction_into_bend(side, speed, base, expected):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=side*.28, path_bias=-side*.21)
  k = side*base/speed**2
  for line in [*m.laneLines, m.position]:
    line.y = [y+.5*k*x*x for x, y in zip(line.x, line.y)]
  for i in range(80):
    paired_step(r, m, i, speed=speed, curvature=k, lane_first=True)
  assert r.tracking_midpoint == expected
  assert r.recovery.trim * side > 0.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('v,expected', [(15., True), (25., False)])
def test_midpoint_model_step_uses_city_confidence_only_in_town(side, v, expected):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=side*.26, path_bias=-side*.21)
  m.laneLineProbs[1] = .87
  for i in range(90):
    paired_step(r, m, i, lane_first=True, speed=v)
  assert r.tracking_midpoint == expected
  assert r.recovery.trim * side > 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_midpoint_model_step_bounds_freeway_target_and_releases_on_feedback_loss(side):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=side*.28, path_bias=-side*.22)
  for i in range(330):
    value = paired_step(r, m, i, lane_first=True, speed=25.)
  assert side*value*25.**2 == pytest.approx(.045)
  assert paired_step(r, m, 330, lane_first=True, speed=25., blocked=True) == 0.
  assert not r.tracking_midpoint


@pytest.mark.parametrize('camry', [True, False])
def test_camry_junction_refresh_follows_publish_even_when_preferences_stall(monkeypatch, camry):
  import json
  from openpilot.selfdrive.controls import controlsd

  ctrl = controlsd.Controls.__new__(controlsd.Controls)
  ctrl.LaC = controlsd.FrogPilotCamryTorque.__new__(controlsd.FrogPilotCamryTorque) if camry else object()
  ctrl.sm = NS(frame=0)
  ctrl.CP = NS(passive=True)
  ctrl.no_junction_until = 0.
  ctrl.data_sample = lambda: None
  ctrl.update_events = ctrl.update_frogpilot_variables = lambda cs: None
  ctrl.state_control = lambda cs: (None, None)
  published, reads = [], []
  ctrl.publish_logs = lambda *args: published.append(ctrl.sm.frame)
  monkeypatch.setattr(controlsd, 'cloudlog', NS(timestamp=lambda label: None))
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: 30.+ctrl.sm.frame*.01, time=lambda: 50.+ctrl.sm.frame*.01))

  def get(key):
    assert key == 'ToadPilotHealth'
    assert published[-1] == ctrl.sm.frame
    reads.append(ctrl.sm.frame)
    stamp = 50. + min(2, ctrl.sm.frame//100)
    return json.dumps(dict(published_at_unix=stamp, onroad=True, junction_inputs_valid=True, junction=None))

  monkeypatch.setattr(controlsd, 'params_memory', NS(get=get))
  for frame in range(361):
    ctrl.sm.frame = frame
    ctrl.step()
    expected = 31.5 + min(2, frame//100) if camry and frame < 350 else 0.
    assert ctrl.no_junction_until == pytest.approx(expected)
  assert reads == (list(range(0, 361, 10)) if camry else [])


@pytest.mark.parametrize('invalid', ['junction', 'inputs', 'offroad', 'missing', 'malformed', 'error', 'future', 'stale'])
def test_camry_junction_refresh_revokes_previous_clearance(monkeypatch, invalid):
  import json
  from openpilot.selfdrive.controls import controlsd

  ctrl = controlsd.Controls.__new__(controlsd.Controls)
  ctrl.no_junction_until = 31.
  report = dict(published_at_unix=49., onroad=invalid != 'offroad', junction_inputs_valid=invalid != 'inputs',
                junction={'distance': 15.} if invalid == 'junction' else None)
  if invalid == 'future':
    report['published_at_unix'] = 50.01
  if invalid == 'stale':
    report['published_at_unix'] = 48.5

  def get(key):
    if invalid == 'error':
      raise OSError
    return {'malformed': b'{', 'missing': None}.get(invalid, json.dumps(report))

  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: 30., time=lambda: 50.))
  monkeypatch.setattr(controlsd, 'params_memory', NS(get=get))
  ctrl._refresh_camry_junction()
  assert ctrl.no_junction_until == 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_v35_steady_highway_rise_tracks_toyota_and_drops_without_carryover(side):
  from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import SteeringRebound

  r = SteeringRebound()
  def step(request, eligible=True):
    return side*r.limit_rise(side*request, eligible)

  # The returned +68 is one tick behind +96 on the recorded bend.
  first = step(68/1500)
  next_request = step(96/1500)
  assert 0. < next_request-first <= .01
  assert round(next_request*1500)-68 <= 15
  assert step(.02) == .02
  assert step(-.09) == -.09
  assert step(-.17, False) == -.17
  assert step(-.20) == -.20
  assert step(-.26) == pytest.approx(-.209)
  assert step(0.) == 0.
  assert step(.31) == .31
  assert step(.50) == .50
  assert step(.08) == .08


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['recent', 'too_short', 'jump', 'weak', 'gap', 'turn', 'unverified', 'opposite',
                                   'blocked', 'drifting_width', 'widening', 'low_speed', 'stale'])
def test_v35_midpoint_width_needs_complete_current_measurement(side, case):
  r = PathRecovery(70)
  # A change of 16 cm over the history, only 8 cm at each step.
  # The early sample gives way to eight recent frames when all qualify.
  for i in range(25):
    width = 3.12 if i < (18 if case == 'too_short' else 15) else 3.20
    if i == 24:
      width = 3.37 if case == 'jump' else 3.28
    if case == 'recent' and i == 20:
      width = 3.22
    if case == 'drifting_width' and i >= 20:
      width = 3.2 + .04*(i-19)
    current = i == 24
    sample = observation(i*.05, lane_offset=side*.22, path_bias=-side*.13, lane_width=width,
                         speed=18. if case == 'low_speed' else 29., confidence=.86 if case == 'weak' and i == 20 else .99,
                         midpoint=True, path_consistent=True, verified_frame=True)
    if current:
      if case == 'gap': sample = replace(sample, frame=i+1)
      if case == 'turn': sample = replace(sample, curvature=side*.0017)
      if case == 'unverified': sample = replace(sample, verified_frame=False)
      if case == 'opposite': sample = replace(sample, path_bias=side*.13)
      if case == 'blocked': sample = replace(sample, evidence_only=True)
      if case == 'stale': sample = replace(sample, now=sample.now+.25)
    trim, _ = r.update(sample)
    if i == 19 or (i == 23 and case != 'drifting_width'):
      assert trim*side > 0.
    if i == 23 and case == 'drifting_width':
      assert trim == 0.
  if case == 'recent':
    assert trim*side > 0. and len(r.midpoint_samples) == 10
  else:
    assert trim == 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_v35_feedback_snapshot_keeps_pending_step_and_matched_packet(side):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=side*.22, path_bias=-side*.16)
  for i in range(104):
    assert paired_step(r, m, i, speed=29., lane_first=True)*side >= 0.
  assert r.run_ticks > 0
  f = r.feedback
  now = 10.005+104*.01
  blocked, paired, _ = f.check(camry_packet(150), now-.004, now, True, False)
  assert strong_step(r, m, 104, speed=29., lane_first=True, limited=blocked, matched_output=paired)*side > 0.
  f.record(now+.001, 178/1500., True)
  now = 10.005+105*.01
  blocked, paired, _ = f.check(camry_packet(150), now-.004, now, True, True)
  assert blocked and paired
  result = strong_step(r, m, 105, speed=29., lane_first=True, limited=blocked, matched_output=paired)
  assert result == 0.
  end = r.status['centering_last_run']
  assert end['target_can'] == end['returned_can'] == 150
  assert end['pending_can'] == 178 and end['frame'] == 21
  assert end['model_time'] == pytest.approx(11.05) and end['end_left_m'] == pytest.approx(side*.22)
  assert end['reason'] == 'limited_feedback'
  assert end['blocked_by'] == 'pending_step'


@pytest.mark.parametrize('speed', [4.2, 6., 10.4, 30.])
@pytest.mark.parametrize('case', ['brake', 'pedal', 'driver', 'signal', 'blind', 'turn', 'weak', 'clip', 'fault', 'inactive'])
def test_v35_pacing_clears_on_maneuver_or_lost_support(speed, case):
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller

  ctrl = controller()
  ctrl.update_live_torque_params(2., 0., 0.)
  cs = NS(vEgo=speed, canValid=True, steeringPressed=False, steeringTorque=0., gearShifter='drive',
          steeringAngleDeg=0., steeringRateDeg=0., leftBlindspot=False, rightBlindspot=False,
          leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False, standstill=False,
          steerFaultTemporary=False, steerFaultPermanent=False)
  params = NS(roll=0., angleOffsetDeg=0.)
  vm = NS(calc_curvature=lambda angle, v, roll: 0.)
  m = model(offset=.28, path_bias=-.24)
  m.action = NS(desiredCurvature=.00015)
  ctrl.update(True, cs, vm, params, False, .00015, False, .42, None, m, None, centering=speed >= 12.)
  assert ctrl.rebound.last_request is not None
  if case == 'brake': cs.brakePressed = True
  if case == 'pedal': cs.gasPressed = True
  if case == 'driver': cs.steeringPressed = True
  if case == 'signal': cs.leftBlinker = True
  if case == 'blind': cs.rightBlindspot = True
  if case == 'turn': m.meta.turnDirection = 'right'
  if case == 'weak': m.laneLineProbs[1] = .89
  if case == 'fault': cs.steerFaultTemporary = True
  ctrl.update(case != 'inactive', cs, vm, params, False, .0003, case == 'clip', .42, None, m, None,
              centering=speed >= 12.)
  assert ctrl.rebound.last_request is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('drop', [15, 25, 26, 27, 29, 31, 32, 41])
def test_v36_midpoint_matches_achievable_toyota_release(side, drop):
  from openpilot.selfdrive.car import apply_meas_steer_torque_limits
  from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import SteeringRebound

  limits = NS(STEER_DELTA_UP=15, STEER_DELTA_DOWN=25, STEER_ERROR_MAX=350, STEER_MAX=1500)
  r = SteeringRebound()
  prev, raw = side*245, side*(245-drop)
  assert r.limit_rise(prev/1500, True, centering=True) == prev/1500
  shaped = round(1500*r.limit_rise(raw/1500, True, centering=True))
  assert shaped == (side*220 if 25 < drop <= 31 else raw)
  assert (apply_meas_steer_torque_limits(shaped, prev, prev, limits) ==
          apply_meas_steer_torque_limits(raw, prev, prev, limits))
  assert r.limit_rise(0., True, centering=True) == 0.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('prior, current, healthy, correcting', [
  (245, 218, False, True), (245, 218, True, False), (245, -218, True, True),
  (99, 72, True, True), (245, 0, True, True), (245, 180, True, True)])
def test_v36_unchanged_on_veto_or_fast_release(prior, current, healthy, correcting, side):
  from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import SteeringRebound

  r = SteeringRebound()
  r.limit_rise(side*prior/1500, True, centering=True)
  assert r.limit_rise(side*current/1500, healthy, centering=correcting) == side*current/1500


@pytest.mark.parametrize('speed', [6., 10.5])
@pytest.mark.parametrize('side', [-1, 1])
def test_v36_city_release_preserves_original_tracking_gate(speed, side):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=.25*side, path_bias=-.21*side)
  for i in range(110):
    trim = paired_step(r, m, i, speed=speed, lane_first=True)
    if trim == 0.:
      assert not r.tracking_midpoint
  assert not r.tracking_midpoint and trim*side > 0.
  assert paired_step(r, m, 110, speed=speed, lane_first=True, blocked=True) == 0.
  assert not r.tracking_midpoint


def city_limits():
  from openpilot.selfdrive.car.toyota.values import CarControllerParams
  return CarControllerParams(NS(flags=0, lateralTuning=NS(which=lambda: 'torque')))


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('previous, requested, expected', [
  (24, 48, 39), (150, 174, 165), (11, 27, 26), (11, 25, 25), (150, 165, 165),
  (172, 144, 147), (172, 147, 147), (172, 140, 140), (96, 70, 70),
  (150, 0, 0), (150, -50, -50), (0, 60, 60), (740, 790, 790),
])
def test_v37_city_matches_integer_toyota_command_without_queuing(sign, previous, requested, expected):
  from openpilot.selfdrive.car import apply_meas_steer_torque_limits
  r, limits = ModelPathRecovery(), city_limits()
  r.city_ready = True
  r.feedback.latest = (10., sign*previous/1500.)
  r.feedback.returned_can = sign*previous
  result = r.pace_city_request(sign*requested/1500., 0., limits)
  assert round(result*1500) == sign*expected
  if expected != requested:
    assert r.recovery.city_paced
    assert apply_meas_steer_torque_limits(sign*requested, sign*previous, 0., limits) == sign*expected
  if expected > previous and requested < 750 and previous:
    assert abs(result-sign*previous/1500.) <= .01
  assert r.pace_city_request(sign*requested/1500., 0., limits) == sign*requested/1500.


@pytest.mark.parametrize('case', ['clean', 'driver', 'inactive', 'feedback', 'not_exact', 'blind', 'signal',
                                  'weak', 'turn', 'slow', 'highway', 'pedal', 'blocked', 'invalid'])
def test_v37_only_confirmed_city_midpoint_can_pace(case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  r, m = ModelPathRecovery(), model(offset=.23, path_bias=-.18)
  for i in range(110):
    paired_step(r, m, i, speed=15., lane_first=True)
  assert r.city_ready
  args = dict(speed=15., lane_first=True)
  if case == 'driver': args['override'] = True
  if case == 'inactive': args['active'] = False
  if case == 'feedback': args['error'] = 20
  if case == 'not_exact': args['error'] = 1
  if case == 'blind': args['clearance_allowed'] = False
  if case == 'signal': args['blinker'] = True
  if case == 'weak': m.laneLineProbs[1] = .82
  if case == 'turn': args['curvature'] = .003
  if case == 'slow': args['speed'] = 11.99
  if case == 'highway': args['speed'] = 22.
  if case == 'pedal': args['lane_first'] = False
  if case == 'blocked': args['blocked'] = True
  if case == 'invalid': args['valid'] = False
  paired_step(r, m, 110, **args)
  result = r.pace_city_request(174/1500., 0., city_limits())
  assert round(result*1500) == (165 if case == 'clean' else 174)
  assert r.recovery.city_paced == (case == 'clean')
  paired_step(r, m, 111, speed=15., lane_first=True, override=True)
  assert not r.recovery.city_paced and not r.city_ready


@pytest.mark.parametrize('previous,returned,motor', [(180, 150, 0.), (410, 410, -100.), (160, 150, math.nan)])
def test_v37_cannot_assume_unreachable_pending_packet(previous, returned, motor):
  r = ModelPathRecovery()
  r.city_ready = True
  r.feedback.latest = (10., previous/1500.)
  r.feedback.returned_can = returned
  assert r.pace_city_request((previous+30)/1500., motor, city_limits()) == (previous+30)/1500.
  assert not r.recovery.city_paced


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('paced', [False, True])
def test_v37_build_up_ceiling_only_after_pacing_and_only_this_run(side, paced):
  r = PathRecovery()
  for i in range(81):
    trim, _ = r.update(observation(i*.05, speed=15., lane_offset=.24*side, path_bias=-.19*side,
                                    midpoint=True, path_consistent=True, verified_frame=True))
    if i == 10:
      r.city_paced = paced
  assert trim*side*225 == pytest.approx(PathRecovery.PACED_CITY_ACCEL if paced else PathRecovery.MAX_LAT_ACCEL)
  assert r.update(observation(4.05, speed=15., override=True))[0] == 0.
  assert not r.city_paced


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('case', ['steady', 'unpaced', 'jump', 'weak', 'widening', 'unverified', 'gap'])
def test_v37_retains_only_verified_width_history_after_pacing(sign, case):
  r = PathRecovery(70)
  widths = [3.18]*10 + [3.25, 3.27, 3.31, 3.30, 3.32, 3.31, 3.32, 3.30, 3.33, 3.31, 3.34]
  if case == 'jump':
    widths[-1] = 3.50
  if case == 'widening':
    widths[10:] = [3.24 + i*.01 for i in range(11)]
  for i, width in enumerate(widths):
    x = observation(i*.05, speed=16., lane_offset=sign*.23, path_bias=-sign*.15, lane_width=width,
                    confidence=.88 if case == 'weak' and i == 11 else .95,
                    midpoint=True, path_consistent=True, verified_frame=case != 'unverified' or i < 20)
    if case == 'gap' and i == 20:
      x = replace(x, frame=i+1)
    if i == 19:
      assert r.confirmed
      r.city_paced = case != 'unpaced'
    trim, _ = r.update(x)
  if case == 'steady':
    assert sign*trim > 0. and len(r.midpoint_samples) == 11
  else:
    assert trim == 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_v38_float32_midpoint_has_no_direction_and_still_measures_width(side):
  import numpy as np
  r, m = ModelPathRecovery(), model(offset=side*.22, path_bias=0.)
  for line in m.laneLines + [m.position]:
    line.y = [float(np.float32(y + side*.00045*x*x)) for x, y in zip(line.x, line.y)]
  g = lane_geometry(m, 16.)
  assert g.valid and g.path_centered and g.condition == 'path_crossing'
  assert g.lane_slope == 0. and g.lane_curvature == pytest.approx(side*.00090, abs=1e-7)
  for tick in range(110):
    strong_step(r, m, tick, lane_first=True, speed=16., confidence_pct=60)
  assert r.lane_width.width == pytest.approx(3.3)
  assert r.status['centering_reference'] == 'midpoint'
  # A real change of sign never teaches the independent width estimator.
  m.position.y[2] -= .05
  m.position.y[4] += .05
  strong_step(r, m, 110, lane_first=True, speed=16., confidence_pct=60)
  assert not r.geometry.path_centered and not r.lane_width.widths


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['rise', 'rounded', 'release', 'reversal', 'opposite', 'weak', 'straight_heading', 'no_return',
                                  'one_boundary', 'inexact', 'limit', 'override', 'unpaced', 'early', 'motor'])
def test_v38_only_continues_verified_rises_on_a_closing_bend(side, case):
  from openpilot.selfdrive.car import apply_meas_steer_torque_limits
  r, limits, speed = ModelPathRecovery(), city_limits(), 17.4
  sign = side if case == 'opposite' else -side
  history = [340 if case == 'motor' else 150]*2
  last = 80 if case == 'early' else 145
  for tick in range(last+1):
    now = 10.005 + tick*.01
    output = camry_packet(sign*history[-2])
    if case == 'inexact' and tick == last:
      output.toadPilotHighTorqueTargetCan += 1
    limited, paired, _ = r.feedback.check(output, now-.004, now, True, False)
    k = side*(.24 if tick == last else .16)/speed**2
    m = model(offset=.26*side, path_bias=(-.26 if case == 'no_return' else -.14)*side,
              slope=0. if case == 'straight_heading' else -.006*side)
    for line in m.laneLines + [m.position]:
      curve = -.2*k if case == 'one_boundary' and line is m.laneLines[1] else k
      line.y = [y+.5*curve*x*x for x, y in zip(line.x, line.y)]
    if case == 'weak' and tick == last:
      m.laneLineProbs[1] = .89
    strong_step(r, m, tick, speed=speed, lane_first=True, confidence_pct=60, curvature=k,
                override=case == 'override' and tick == last, matched_output=paired,
                limited=limited or (case == 'limit' and tick == last))
    previous = history[-1]
    target = previous + 35 if tick == 55 and case != 'unpaced' else previous
    motor = sign*previous
    if tick == last:
      target = {'rounded': previous+15.2, 'release': previous-26, 'reversal': -previous}.get(case, previous+20)
      if case == 'motor':
        motor = sign*10
    raw = sign*target/1500.
    request = r.pace_city_request(raw, motor, limits)
    if tick == last:
      if case in ('rise', 'rounded'):
        assert r.city_bend_ticks == 1 and abs(request) < abs(raw)
        expected = apply_meas_steer_torque_limits(round(raw*1500), sign*previous, motor, limits)
        assert round(request*1500) == expected == sign*(previous+limits.STEER_DELTA_UP)
      else:
        assert request == raw and not r.city_bend_ticks
      assert r.pace_city_request(raw, motor, limits) == raw
    history.append(round(sign*request*1500))
    r.feedback.record(now+.001, request, True)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('case', ['stable', 'weak', 'unpaired', 'pause', 'skipped', 'driver', 'jump', 'drift', 'short',
                                  'timing', 'no_trim', 'path', 'wide', 'turn', 'highway', 'slow'])
def test_v40_recheck_only_complete_stable_city_measurement(sign, case):
  r = PathRecovery(60)
  # 34 mph. The old narrow estimate conflicts with the latest width but
  # the most recent 13 frames span less than 10 cm with no sustained trend.
  recent = [2.929, 2.915, 2.917, 2.878, 2.874, 2.867, 2.877, 2.864, 2.878, 2.917, 2.878, 2.909, 2.961]
  if case == 'drift':
    recent = [2.87, 2.89, 2.87, 2.88, 2.90, 2.91, 2.93, 2.91, 2.92, 2.93, 2.94, 2.93, 2.961]
  if case == 'jump':
    recent[-1] = 3.13
  if case == 'short':
    recent = recent[1:]
  widths = [2.792]*10 + recent
  for i, width in enumerate(widths):
    x = observation(.05*i, speed=15., lane_offset=sign*.22, path_bias=-sign*.15, lane_width=width,
                    midpoint=True, track_lane=True, path_consistent=True, verified_frame=True)
    if case == 'weak' and i == 15:
      x = replace(x, confidence=.89)
    if i == len(widths)-1:
      assert r.confirmed and sign*r.trim > 0.
      if case == 'no_trim':
        r.trim = 0.
      x = replace(x, **{'unpaired': dict(verified_frame=False), 'pause': dict(evidence_only=True),
                        'skipped': dict(frame=x.frame+1), 'driver': dict(override=True),
                        'timing': dict(model_time=x.model_time-.01), 'path': dict(path_bias=sign*.15),
                        'wide': dict(wide_target_left_m=.1), 'turn': dict(curvature=.002),
                        'highway': dict(speed=22.), 'slow': dict(speed=11.9)}.get(case, {}))
    trim, state = r.update(x)
  if case != 'stable':
    assert not r.rechecked_width
    return
  assert sign*trim > 0. and state == 'recovering'
  assert r.midpoint_check['width_rechecked'] and not r.city_paced
  assert [row[2] for row in r.midpoint_samples] == recent
  for i in range(1, 31):
    t = x.now + .05*i
    trim, _ = r.update(replace(x, now=t, model_time=t, frame=x.frame+i))
  assert 0. < sign*trim*x.speed**2 <= r.PACED_CITY_ACCEL + 1e-6
  assert r.update(replace(x, now=t+.01, model_time=t, frame=x.frame+i, override=True))[0] == 0.
  assert not r.rechecked_width


@pytest.mark.parametrize('side', (-1, 1))
@pytest.mark.parametrize('case', ('rise', 'centered', 'weak', 'blind', 'gas', 'driver', 'signal', 'turn', 'slow', 'fast',
                                  'opposite', 'unwind', 'reverse', 'zero', 'invalid', 'repeated', 'limited_motor'))
def test_camry_line_rise_matches_toyota_and_never_queues(side, case):
  from openpilot.selfdrive.car import apply_meas_steer_torque_limits
  r, limits = ModelPathRecovery(), city_limits()
  scene = model(offset=(.12 if case == 'centered' else .28)*side, path_bias=-.22*side)
  if case == 'weak':
    scene.laneLineProbs[1] = .89
  prior = (-side if case == 'opposite' else side) * (400 if case == 'limited_motor' else 150)
  for i in range(4):
    now = 10.005 + .01*i
    stamp = now - (.014 if i == 3 and case == 'repeated' else .004)
    limited, paired, _ = r.feedback.check(camry_packet(prior), stamp, now, case != 'invalid', False)
    strong_step(r, scene, i, speed={'slow': 17., 'fast': 36.}.get(case, 25.), override=case == 'driver',
                blinker=case == 'signal', lane_first=case != 'gas', curvature=.001 if case == 'turn' else 0.,
                clearance_allowed=case != 'blind', limited=limited, matched_output=paired)
    r.feedback.record(now+.001, prior/1500., True)
  req = side * {'opposite': -220, 'unwind': 80, 'reverse': -220, 'zero': 0, 'limited_motor': 450}.get(case, 220)
  eps = -side*700 if case == 'limited_motor' else 0
  result = r.pace_city_request(req/1500., eps, limits)
  if case == 'rise':
    assert round(result*1500) == apply_meas_steer_torque_limits(req, prior, eps, limits) == side*165
    assert abs(result) < abs(req/1500.)
  else:
    assert result == req/1500.
  assert r.pace_city_request(req/1500., eps, limits) == req/1500.


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('speed', [4., 12., 20., 27., 35.])
def test_lane_target_uses_geometry_independent_of_model(side, speed):
  preview = max(12., min(30., .8*speed))
  horizon = max(12., min(45., 1.5*speed))
  offset, slope, curve = side*.26, -side*.003, side*.00005
  far = offset + slope*preview + .5*curve*preview**2
  expected = curve + 2.*(side*.21 + slope*horizon)/horizon**2
  for turn in [-.0002, 0., .0002]:
    x = observation(speed=speed, lane_offset=offset, lane_slope=slope, curvature=turn,
                    midpoint=True, forward_midpoint=far, path_bias=turn*1000)
    assert PathRecovery.midpoint_target(x) == pytest.approx(expected)
    assert PathRecovery.midpoint_target(replace(x, forward_midpoint=None)) is None
    assert PathRecovery.midpoint_target(replace(x, forward_midpoint=math.nan)) is None
    assert PathRecovery.midpoint_target(replace(x, wide_target_left_m=.1)) is None


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('case', ['clear', 'weak', 'ambiguous', 'closing', 'driver', 'blocked', 'turn'])
def test_midpoint_path_and_fallback_with_opposing_model(side, case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  speed = 27.
  k = side * (-.20 if case == 'turn' else -.064) / speed**2
  m = model(offset=side*.26, path_bias=-side*.16, slope=side*(-.009 if case == 'closing' else -.003))
  if case == 'weak':
    m.laneLineProbs[1] = .94
  if case == 'ambiguous':
    m.laneLineStds[2] = .32
  r = ModelPathRecovery()
  for i in range(190):
    value = paired_step(r, m, i, lane_first=True, speed=speed, curvature=k, override=i == 189 and case == 'driver',
                        blocked=i == 189 and case == 'blocked')
    assert abs(value-k)*speed**2 <= .0700001
  detail = r.recovery.midpoint_check or {}
  if case == 'clear':
    assert side*value > 0. and r.status['centering_reference'] == 'midpoint'
    assert side*detail['aim_mps2'] > 0. and side*detail['model_mps2'] < 0.
    assert detail['request_mps2'] == pytest.approx(value*speed**2, abs=.00001)
  elif case in ('driver', 'blocked'):
    assert value == k and 'aim_mps2' not in detail
  else:
    assert side*value < 0.
    if case == 'ambiguous':
      assert 'aim_mps2' not in detail


@pytest.mark.parametrize('side', [-1., 1.])
def test_same_confirmed_lane_yields_same_request_for_different_opposing_turns(side):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  results = []
  for model_accel in [-.050, -.060]:
    r = ModelPathRecovery()
    m = model(offset=side*.22, path_bias=-side*.16, slope=-side*.0033)
    for i in range(225):
      value = paired_step(r, m, i, lane_first=True, speed=27., curvature=side*model_accel/27.**2)
    results.append(side*value*27.**2)
    assert results[-1] == pytest.approx(side*r.recovery.midpoint_check['lane_goal_mps2'], abs=1e-5)
  assert results[0] == pytest.approx(results[1]) and results[0] > 0.


def slow_drift_tick(recovery, tick, side=1., offset=.42, **kwargs):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  m = model(offset=side*offset, path_bias=-side*(offset-.04))
  m.laneLineProbs[1] = kwargs.pop('confidence', .99)
  m.laneLineStds[2] = kwargs.pop('uncertainty', .08)
  if kwargs.pop('opening', False):
    m.laneLines[2].y = [y + x*.025 for x, y in zip(m.laneLines[2].x, m.laneLines[2].y)]
  if kwargs.pop('changing', False):
    m.meta.laneChangeState = 'laneChangeStarting'
  if kwargs.pop('crossing', False):
    m.position.y = [side*.75]*len(m.position.x)
  return paired_step(recovery, m, tick, lane_first=True, speed=kwargs.pop('speed', 10.), **kwargs)


@pytest.mark.parametrize('side', [-1., 1.])
def test_confirmed_slow_drift_continues_over_half_meter_only_with_two_strong_boundaries(side):
  r = ModelPathRecovery()
  values = []
  for i in range(135):
    offset = min(.60, .42 + max(0, i//5-12)*.02)
    values.append(side*slow_drift_tick(r, i, side, offset))
  assert max(values[:35]) == 0.
  assert 0. < min(values[40:]) <= max(values) <= PathRecovery.MAX_LAT_ACCEL/100.
  assert r.status['centering_reference'] == 'midpoint'
  assert r.status['wide_lane_side'] is None
  assert r.status['centering_midpoint_check']['frames'] >= 8
  assert r.status['centering_midpoint_check']['slow_drift']
  assert values[-1]*100 <= PathRecovery.PACED_CITY_ACCEL + 1e-6
  assert slow_drift_tick(r, 135, side, .66) == 0.
  assert all(slow_drift_tick(r, i, side, .56) == 0. for i in range(136, 260))


@pytest.mark.parametrize('change', [
  dict(override=True), dict(blinker=True), dict(changing=True), dict(active=False),
  dict(conditional=False), dict(clearance_allowed=False, midpoint_allowed=True),
  dict(confidence=.94), dict(uncertainty=.26), dict(opening=True), dict(crossing=True),
  dict(error=1), dict(blocked=True), dict(valid=False), dict(model_time=10.),
  dict(speed=12.), dict(speed=4.9), dict(speed=25.), dict(curvature=.002),
])
def test_slow_drift_drops_immediately_and_cannot_reacquire_outside_normal_range(change):
  r = ModelPathRecovery()
  for i in range(90):
    trim = slow_drift_tick(r, i, offset=.42+max(0, i//5-12)*.02)
  assert trim > 0.
  assert slow_drift_tick(r, 90, offset=.54, **change) == change.get('curvature', 0.)
  assert not any(slow_drift_tick(r, i, offset=.54) for i in range(91, 210))


def test_slow_drift_cannot_bridge_a_jump_or_begin_beyond_acquisition_limit():
  r = ModelPathRecovery()
  assert not any(slow_drift_tick(r, i, offset=.54) for i in range(125))
  for i in range(125, 225):
    trim = slow_drift_tick(r, i)
  assert trim > 0.
  assert slow_drift_tick(r, 225, offset=.54) == 0.


@pytest.mark.parametrize('side', [-1., 1.])
def test_slow_drift_only_preserves_existing_curvature_and_releases_on_return_heading(side):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  r = ModelPathRecovery()
  for i in range(80):
    value = side*slow_drift_tick(r, i, side, .48)
  assert value > 0.
  for i in range(80, 120):
    previous = value
    value = side*slow_drift_tick(r, i, side, .52)
    assert 0. < value <= previous
  m = model(offset=side*.52, path_bias=-side*.48, slope=-side*.006)
  values = [side*paired_step(r, m, i, speed=10., lane_first=True) for i in range(120, 190)]
  assert values[-1] == 0.
  assert all(0. <= b <= a for a, b in zip([value]+values, values))


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['none', 'driver', 'turn', 'stale', 'weak', 'unpaired', 'lane_change', 'brake', 'speed',
                                  'unknown', 'gas', 'blocked', 'wrong_sign', 'release', 'reverse', 'motor'])
def test_ordinary_warning_matches_only_a_returnable_centering_increase(side, veto):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  from openpilot.selfdrive.car import apply_meas_steer_torque_limits

  r, m = ModelPathRecovery(), model(offset=side*.22, path_bias=-side*.18)
  args = dict(speed=15., lane_first=True, clearance_allowed=False, midpoint_allowed=True)
  for i in range(90):
    paired_step(r, m, i, **args)
  assert r.paired_rise and r.status['centering_midpoint_check']['side_warning']
  if veto == 'driver': args['override'] = True
  if veto == 'turn': args['curvature'] = .003
  if veto == 'stale': args['model_time'] = 8.
  if veto == 'weak': m.laneLineProbs[1] = .94
  if veto == 'unpaired': args['error'] = 1
  if veto == 'lane_change': m.meta.laneChangeState = 'laneChangeStarting'
  if veto == 'brake': args['active'] = False
  if veto == 'speed': args['speed'] = 22.
  if veto == 'unknown': args['midpoint_allowed'] = False
  if veto == 'gas': args['lane_first'] = False
  if veto == 'blocked': args['blocked'] = True
  paired_step(r, m, 90, **args)
  direction = side if veto == 'wrong_sign' else -side
  previous = direction*150
  requested = direction*{'release': 120, 'reverse': -185}.get(veto, 185)
  r.feedback.latest = (10.9, previous/1500.)
  r.feedback.returned_can = previous
  if veto == "motor":
    r.feedback.latest = (10.9, direction*345/1500.)
    r.feedback.returned_can, requested = direction*345, direction*375
  motor = -direction*600 if veto == 'motor' else 0.
  result = r.pace_city_request(requested/1500., motor, city_limits())
  if veto == 'none':
    assert round(1500*result) == direction*165 == apply_meas_steer_torque_limits(requested, previous, motor, city_limits())
    assert abs(result) < abs(requested/1500.)
  else:
    assert result == requested/1500.
  assert not r.recovery.city_paced
  assert r.pace_city_request(requested/1500., motor, city_limits()) == requested/1500.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['drift', 'return', 'poor', 'slow', 'fast', 'disagree'])
def test_city_drift_advances_only_confirmed_initial_growth(side, case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  v = {'slow': 11.9, 'fast': 22.}.get(case, 15.)
  m = model(offset=side*.24, path_bias=side*(.18 if case == 'disagree' else -.18),
            slope=-side*.006 if case == 'return' else 0.)
  if case == 'poor': m.laneLineProbs[2] = .94
  r = ModelPathRecovery()
  a = [v**2*side*paired_step(r, m, i, speed=v, lane_first=True) for i in range(160)]
  assert max(a[:35]) == 0.
  assert max(a) <= PathRecovery.MAX_LAT_ACCEL + 1e-6
  if case == 'drift':
    assert .051 < a[80] <= .063
    assert max(b-x for x,b in zip(a,a[1:])) <= 3.*PathRecovery.LAT_ACCEL_RATE*.01 + 1e-7
    assert max(b-x for x,b in zip(a,a[1:]) if x >= .06) <= PathRecovery.LAT_ACCEL_RATE*.01 + 1e-7
  else:
    assert a[80] < .04
  assert paired_step(r, m, 160, speed=v, lane_first=True, override=True) == 0.


@pytest.mark.parametrize('sign', [-1, 1])
def test_returnable_rise_tracks_six_full_steps_and_drops_on_driver_input(sign):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r = ModelPathRecovery()
  m = model(offset=-sign*.205, path_bias=sign*.214, slope=-sign*.002)
  args = dict(speed=15., lane_first=True, clearance_allowed=False, midpoint_allowed=True)
  for i in range(90):
    paired_step(r, m, i, **args)
  f = r.feedback
  previous = sign*274
  f.latest, f.returned_can = (10.886, previous/1500.), previous
  for i in range(90, 96):
    now = 10.005 + i*.01
    request = r.pace_city_request(sign*370/1500., sign*300, city_limits())
    assert round(request*1500.) == previous + sign*15
    f.record(now-.009, request, True)
    limited, paired, aligned = f.check(camry_packet(previous), now-.004, now, True, True)
    assert not limited and paired and aligned
    result = strong_step(r, m, i, limited=limited, matched_output=paired, **args)
    assert result*sign < 0 and r.paired_rise
    previous = round(request*1500.)
  assert previous == sign*364
  assert strong_step(r, m, 96, override=True, **args) == 0.
  assert r.pace_city_request(sign*.30, sign*300, city_limits()) == sign*.30


def test_side_warning_does_not_pace_when_lane_heading_already_returns():
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  r, m = ModelPathRecovery(), model(offset=.22, path_bias=-.18, slope=-.001)
  for i in range(90):
    paired_step(r, m, i, speed=15., lane_first=True, clearance_allowed=False, midpoint_allowed=True)
  assert r.status['centering_midpoint_check']['side_warning']
  assert not r.paired_rise


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('prediction', [-.18, 0., .07])
def test_confirmed_city_lane_tracks_absolute_acceleration_across_model_steps(side, prediction):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r, m = ModelPathRecovery(), model(offset=side*.19, path_bias=side*prediction)
  for i in range(220):
    # The same lane remains visible while the model changes its request.
    base = side * (.02 if i >= 100 and (i//5)%2 else 0.)
    value = paired_step(r, m, i, lane_first=True, speed=15., curvature=base/225.)
    if i >= 100:
      assert r.recovery.lane_demand == pytest.approx(value*225.)
      assert abs(value*225. - previous) <= .001351
      assert abs(value*225. - base) <= .120001
    previous = value*225.
  assert side * previous == pytest.approx(.12)
  assert r.recovery.midpoint_check['lane_goal_mps2'] == pytest.approx(side*.12)
  assert paired_step(r, m, 220, lane_first=True, override=True) == 0.
  assert r.recovery.lane_demand is None


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('veto', ['none', 'stale', 'driver', 'blocked', 'weak', 'signal', 'brake', 'reverse', 'return'])
def test_city_lane_release_matches_one_toyota_step_on_outward_heading(side, veto):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  from openpilot.selfdrive.car import apply_meas_steer_torque_limits

  r = ModelPathRecovery()
  m = model(offset=side*.21, path_bias=-side*.18, slope=side*(-.002 if veto == 'return' else .002))
  args = dict(speed=15., lane_first=True, clearance_allowed=False, midpoint_allowed=True)
  for i in range(90):
    paired_step(r, m, i, **args)
  if veto == 'weak': m.laneLineProbs[1] = .94
  if veto == 'stale': args['model_time'] = 9.
  if veto == 'driver': args['override'] = True
  if veto == 'signal': args['blinker'] = True
  if veto == 'brake': args['active'] = False
  if veto == 'blocked': args['blocked'] = True
  paired_step(r, m, 90, **args)
  previous, requested = -side*316, -side*(284 if veto != 'reverse' else -284)
  r.feedback.latest, r.feedback.returned_can = (10.9, previous/1500.), previous
  result = r.pace_city_request(requested/1500., -side*300., city_limits())
  if veto == 'none':
    assert r.recovery.lane_demand is not None
    expected = apply_meas_steer_torque_limits(requested, previous, -side*300., city_limits())
    assert round(1500*result) == expected == -side*291
  else:
    assert result == requested/1500.
  assert r.pace_city_request(requested/1500., -side*300., city_limits()) == requested/1500.


@pytest.mark.parametrize('side', [-1, 1])
def test_city_lane_torque_ignores_model_history_while_using_the_lane_reference(side):
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller

  cs = NS(vEgo=15., steeringAngleDeg=0., steeringPressed=False, steeringTorque=0., canValid=True, steeringRateDeg=0.,
          leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False, steerFaultTemporary=False, steerFaultPermanent=False)
  vm = NS(calc_curvature=lambda *args: 0.)
  params = NS(angleOffsetDeg=0., roll=0.)
  m = model(offset=side*.19, path_bias=-side*.17)
  seen = []
  for direction in [-1, 1]:
    ctrl = controller()
    m.action = NS(desiredCurvature=0.)
    for i in range(15):
      m.action.desiredCurvature = direction * (.015 if i >= 10 else 0.) / 225.
      steer, _, log = ctrl.update(True, cs, vm, params, False, side*.08/225., False, .42, None, m, None,
                                  centering=True, fresh_inputs=True, lane_reference=i >= 10)
      if i >= 10:
        assert not ctrl.straight_samples and not ctrl.model_samples and ctrl.base_demand is None
    seen.append((steer, log.f, log.desiredLateralAccel))
  assert seen[0] == pytest.approx(seen[1])


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['stalled', 'returning', 'progress', 'weak', 'driver'])
def test_city_stalled_offset_with_small_inward_heading(side, case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r = ModelPathRecovery()
  for i in range(91):
    offset = .19 - (.002 * (i//5) if case == 'progress' else 0.)
    m = model(offset=side*offset, path_bias=-side*.16, slope=-side*(.001 if case == 'returning' else .0004))
    if case == 'weak' and i == 90: m.laneLineProbs[1] = .94
    paired_step(r, m, i, speed=15., lane_first=True, clearance_allowed=False, midpoint_allowed=True,
                override=case == 'driver' and i == 90)
  assert r.paired_rise == (case == 'stalled')
  r.feedback.latest, r.feedback.returned_can = (10.9, -side*373/1500.), -side*373
  sent = r.pace_city_request(-side*391/1500., -side*300., city_limits())
  assert round(1500*sent) == -side*(388 if case == 'stalled' else 391)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['stalled', 'progress', 'widening', 'strong_heading', 'weak', 'lost'])
def test_city_lane_heading_uses_measured_progress_on_both_lines(side, case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step

  r = ModelPathRecovery()
  for i in range(91):
    frame = i//5
    position = .25 - (.003*frame if case == 'progress' else 0.)
    m = model(offset=side*position, path_bias=-side*.18, slope=-side*(.005 if case == 'strong_heading' else .002))
    if case == 'widening':
      outer = m.laneLines[2 if side > 0 else 1]
      outer.y = [y+side*.002*frame for y in outer.y]
    if case == 'weak': m.laneLineProbs[1] = .94
    value = paired_step(r, m, i, speed=15., lane_first=True, blocked=i == 90 and case == 'lost')
  check = r.recovery.midpoint_check or {}
  if case == 'lost':
    assert value == 0. and r.recovery.lane_demand is None
  elif case == 'stalled':
    assert check['return_mps'] == 0.
    assert check['heading_return_m'] == pytest.approx(.0225)
  elif case == 'progress':
    assert check['return_mps'] == pytest.approx(.06)
    assert check['heading_return_m'] == pytest.approx(.045)
  else:
    assert 'return_mps' not in check
    assert check['heading_return_m'] == pytest.approx(.1125 if case == 'strong_heading' else .045)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('previous, requested, expected', [(223, 241, 238), (289, 259, 264), (223, 230, 230), (223, -30, -30)])
@pytest.mark.parametrize('veto', ['none', 'level', 'opposite', 'invalid', 'pending', 'driver', 'gas', 'weak', 'brake', 'signal',
                                  'return', 'motor', 'stale', 'fast'])
def test_banked_midpoint_matches_achievable_packet_once(side, previous, requested, expected, veto):
  from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
  from openpilot.selfdrive.car import apply_meas_steer_torque_limits

  r = ModelPathRecovery()
  m = model(offset=side*.22, path_bias=-side*.16, slope=-side*.002)
  args = dict(speed=16.5, lane_first=True, clearance_allowed=False, midpoint_allowed=True)
  for i in range(75):
    paired_step(r, m, i, **args)
  if veto == 'driver': args['override'] = True
  if veto == 'gas': args['lane_first'] = False
  if veto == 'brake': args['active'] = False
  if veto == 'signal': args['blinker'] = True
  if veto == 'weak': m.laneLineProbs[2] = .6
  if veto == 'return': args['error'] = 1
  if veto == 'stale': args['model_time'] = 8.
  if veto == 'fast': args['speed'] = 22.
  paired_step(r, m, 75, **args)
  roll = {'level': 0., 'opposite': -.04, 'invalid': math.nan}.get(veto, .04) * side
  if veto == "motor":
    # The Camry allows up to 350 units even with opposing EPS torque.
    previous, requested = 380, 420
    assert apply_meas_steer_torque_limits(side*previous, side*previous, -side*600., city_limits()) != side*previous
  motor = -side*600. if veto == 'motor' else 0.
  r.feedback.latest = (10.751, side*previous/1500.)
  r.feedback.returned_can = side*(previous-30 if veto == 'pending' else previous)
  value = side*requested/1500.
  result = r.pace_city_request(value, motor, city_limits(), roll=roll)
  if veto == 'none' and requested != expected:
    assert round(result*1500.) == side*expected == apply_meas_steer_torque_limits(side*requested, side*previous, motor, city_limits())
  else:
    assert result == value
  assert r.pace_city_request(value, motor, city_limits(), roll=roll) == value


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['zero', 'shorter', 'too_far', 'reversal', 'rounded_reversal', 'inactive',
                                  'fault', 'old_return', 'wrong_ack', 'clipped_ack', 'missing_ack', 'repeated_ack'])
def test_midpoint_zero_release_needs_exact_pairs_and_next_acknowledgement(side, case):
  feedback = ModelPathRecovery().feedback
  sent = side * {'shorter': 16, 'too_far': 26}.get(case, 25)
  feedback.record(10., sent / 1500., True)
  feedback.record(10.01, sent / 1500., True)
  feedback.check(camry_packet(sent), 10.005, 10.009, True, False)
  feedback.check(camry_packet(sent), 10.015, 10.019, True, False)
  request = -side * {'reversal': 1., 'rounded_reversal': .1}.get(case, 0.) / 1500.
  feedback.record(10.02, request, True)
  feedback.midpoint_active = case != 'inactive'
  stamp = 10.015 if case == 'old_return' else 10.025
  blocked, _, aligned = feedback.check(camry_packet(sent), stamp, 10.029, case != 'fault', True)
  if case in ('too_far', 'reversal', 'rounded_reversal', 'inactive', 'fault', 'old_return'):
    assert blocked and not aligned and feedback.pending_release is None
    return
  assert aligned and not blocked and feedback.pending_release == (10.02, 0.)
  feedback.record(10.03, 0., True)
  packet = camry_packet(side if case == 'wrong_ack' else 0)
  if case == 'clipped_ack':
    packet.toadPilotHighTorqueTargetCan = side
  stamp = 10.025 if case == 'repeated_ack' else 10.035
  blocked, _, _ = feedback.check(packet, stamp, 10.039, case != 'missing_ack', False)
  assert blocked == (case not in ('zero', 'shorter'))
  assert feedback.pending_release is None and feedback.release_misses == int(blocked)


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("case", ["verified", "invalid", "stale", "driver", "blink", "gas", "brake", "side", "missing",
                                  "unpaired", "turn", "low", "high", "closing", "large", "weak", "timing"])
def test_v48_lane_priority_needs_verified_opposition(sign, case):
  r = ModelPathRecovery()
  m = model(offset=sign*.24, path_bias=-sign*.22)
  speed = {"low": 11., "high": 22.}.get(case, 13.)
  for i in range(46):
    now = 10.005 + i*.01
    opts = dict(lane_first=True, speed=speed)
    k = -sign * (.08 if case == "large" else .04)/speed**2
    pkt = camry_packet(150)
    if i == 45:
      if case == "driver": opts["override"] = True
      if case == "gas": opts["lane_first"] = False
      if case == "blink": opts["blinker"] = True
      if case == "brake": opts["active"] = False
      if case == "stale": opts["model_time"] = 9.
      if case == "timing": opts["driver_time"] = now - .04
      if case == "side": opts.update(clearance_allowed=False, midpoint_allowed=True)
      if case == "unpaired": pkt.toadPilotHighTorqueTargetCan += 1
      if case == "missing": pkt.toadPilotSteerRequest = False
      if case == "weak": m.laneLineProbs[1] = .25
      if case == "turn": m.meta.turnDirection = "turnLeft"
      if case == "closing": m = model(offset=sign*.24, path_bias=-sign*.22, slope=-sign*.008)
    blocked, pair, _ = r.feedback.check(pkt, now-.004, now, not (case == "invalid" and i == 45), False)
    value = strong_step(r, m, i, curvature=k, limited=blocked, matched_output=pair, **opts)
    if i == 45:
      if case == "verified":
        assert r.recovery.lane_priority and value*sign > 0.
        assert r.recovery.lane_demand == pytest.approx(value*speed**2)
        assert abs(value-k)*speed**2 <= PathRecovery.MAX_LAT_ACCEL
        assert r.status["centering_midpoint_check"]["lane_priority"]
        # A model term cannot be added back at the torque filter.
        assert r.priority_step
        req = r.pace_city_request(195/1500., 100., city_limits())
        assert round(req*1500) == (165 if sign > 0 else 125)
        assert r.pace_city_request(195/1500., 100., city_limits()) == 195/1500.
      else:
        assert not r.recovery.lane_priority and not r.priority_step
    r.feedback.record(now+.001, .1, True)


@pytest.mark.parametrize('side', (-1, 1))
@pytest.mark.parametrize('case', ('rise', 'release', 'reverse', 'small', 'zero', 'driver', 'signal', 'lane_change',
                                  'weak', 'turn', 'fault', 'stale', 'gas', 'inactive', 'fast', 'slow', 'curve',
                                  'away', 'pending', 'other_side', 'skipped', 'late', 'unpaired', 'missing'))
def test_outward_model_rise_only_after_verified_lane_history(side, case):
  r = ModelPathRecovery()
  m = model(offset=side*.27, path_bias=-side*.24)
  for i in range(41):
    now = 10.005 + i*.01
    opts = dict(lane_first=True, speed=6., curvature=-side*.0022, midpoint_allowed=True)
    packet = camry_packet(side*200)
    if i == 40:
      if case == 'driver': opts['override'] = True
      if case == 'signal': opts['blinker'] = True
      if case == 'lane_change': m.meta.laneChangeState = 'laneChangeStarting'
      if case == 'weak': m.laneLineProbs[1] = .65
      if case == 'turn': m.meta.turnDirection = 'turnLeft'
      if case == 'stale': opts['model_time'] = 9.
      if case == 'gas': opts['lane_first'] = False
      if case == 'inactive': opts['active'] = False
      if case == 'fast': opts['speed'] = 8.
      if case == 'slow': opts['speed'] = 4.
      if case == 'away': opts['curvature'] *= -1.
      if case == 'curve':
        for line in m.laneLines[1:3]:
          line.y = [y - side*.001*x*x for x,y in zip(line.x, line.y)]
      if case == 'other_side': m = model(offset=-side*.27, path_bias=side*.24)
      if case == 'late': opts['driver_time'] = now-.04
      if case == 'unpaired': packet.toadPilotHighTorqueTargetCan += 1
      if case == 'missing': packet.toadPilotSteerRequest = False
    blocked, pair, _ = r.feedback.check(packet, now-.004, now, not (case == 'fault' and i == 40), False)
    strong_step(r, m, i + (5 if i == 40 and case == 'skipped' else 0), limited=blocked, matched_output=pair, **opts)
    if i < 35:
      assert not r.sway_step
    if i == 40:
      desired = {'release': 160, 'reverse': -220, 'small': 207, 'zero': 0}.get(case, 240)
      raw = side*desired/1500.
      if case == 'pending': r.feedback.latest = (now-.009, side*230/1500.)
      value = r.pace_city_request(raw, side*160, city_limits())
      assert value == (side*208/1500. if case == 'rise' else raw)
      assert r.sway_limited_ticks == int(case == 'rise')
      assert r.pace_city_request(raw, side*160, city_limits()) == raw
    r.feedback.record(now+.001, side*200/1500., True)
