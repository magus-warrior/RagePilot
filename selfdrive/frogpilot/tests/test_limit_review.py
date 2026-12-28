from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
from flask import Flask, jsonify
from openpilot.common.conversions import Conversions as CV
from openpilot.common.params import Params
from openpilot.selfdrive.frogpilot.controls.lib import limit_review as review, speed_limit_controller as slc
from openpilot.selfdrive.toad_modeld.starpilot_controls.speed_limit_adapter import SpeedLimitController as Adapter
from openpilot.system.manager.headless import configure


@pytest.fixture
def rig(tmp_path, monkeypatch):
  monkeypatch.setattr(review, 'ROOT', tmp_path / 'review')
  monkeypatch.setattr(slc, 'params', Params(str(tmp_path / 'params')))
  memory = Params(str(tmp_path / 'memory'))
  monkeypatch.setattr(slc, 'params_memory', memory)
  delegate = slc.SpeedLimitController()
  planner = NS(parent=NS(frogpilot_vcruise=NS(slc=delegate)), params_memory=memory)
  adapter = Adapter(NS(starpilot_planner=planner))
  cfg = adapter.starpilot_toggles = NS(
    car_model='TOYOTA_CAMRY_TSS2', speed_limit_controller=True, is_metric=False,
    slc_fallback_set_speed=True, slc_fallback_previous_speed_limit=False, slc_fallback_experimental_mode=False,
    speed_limit_confirmation_higher=False, speed_limit_confirmation_lower=False, speed_limit_priority_highest=False,
    speed_limit_priority_lowest=False, speed_limit_priority1='Dashboard', speed_limit_priority2='Map Data',
    speed_limit_priority3='Navigation', speed_limit_offset2=5*CV.MPH_TO_MS, speed_limit_offset4=0.,
    speed_limit_offset5=0., speed_limit_controller_override_manual=False, speed_limit_controller_override_set_speed=False)
  sm = dict(selfdriveState=NS(enabled=True,state='enabled'),starpilotCarState=NS(accelPressed=False,decelPressed=False),
            carState=NS(gasPressed=False))
  def tick(mph, nav=0):
    delegate.update(mph*CV.MPH_TO_MS, True, nav, 30., 20., cfg, None)
    adapter.update(30., 0., 20., 0., sm, active=True, display_only=False)
    return round((adapter.target+adapter.offset)*CV.MS_TO_MPH, 3)
  assert tick(50) == 50
  return NS(tick=tick, delegate=delegate, memory=memory, sm=sm, cfg=cfg)


def test_no_answer_and_decline(rig):
  rig.memory.put_bool('SpeedLimitAccepted', True)
  rig.sm['starpilotCarState'].accelPressed = True
  for _ in range(700):
    assert rig.tick(25) == 50
  assert rig.delegate.speed_limit_changed
  token = review.current()['id']
  assert not review.respond('old','yes')
  assert review.respond(token, 'no')
  assert not review.respond(token, 'yes')
  assert rig.tick(25) == 50
  assert not rig.delegate.speed_limit_changed and not review.current()
  assert rig.tick(0,40/3.6) == 50
  assert rig.tick(55) == 55
  assert rig.tick(25) == 55
  assert review.current()['id'] != token


@pytest.mark.parametrize('choice, expected', [('yes',25),('offset',30),('lcd',25)])
def test_only_explicit_confirmation(rig, choice, expected):
  assert rig.tick(25) == 50
  token = review.current()['id']
  if choice == 'lcd':
    rig.memory.put_bool('SpeedLimitAccepted',True)
  else:
    assert review.respond(token,choice)
  assert rig.tick(25) == expected
  assert not review.respond(token,'offset')
  assert rig.tick(0,40/3.6) == expected
  if expected == 25:
    assert review.respond(review.current()['id'],'offset')
    assert rig.tick(25) == 30
  assert rig.tick(0) == 30
  assert rig.tick(55) == 55
  assert rig.tick(25) == 55


def test_new_sign_cancels_answer(rig):
  assert rig.tick(25) == 50
  assert review.respond(review.current()['id'],'yes')
  assert rig.tick(55) == 55
  assert rig.tick(25) == 55


def test_pairing_and_origin(rig, monkeypatch):
  monkeypatch.setenv('AGNOS_VERSION','20.8')
  app=Flask(__name__)
  phone=Mock()
  phone.paired.return_value=True
  configure(app,lambda:False,lambda:dict(started=True,ignition=True,manager=True),phone)
  @app.get('/ragepilot/health')
  def health():
    return jsonify(fresh=True,onroad=True)
  client=app.test_client()
  base='https://test.local:8443'
  args=dict(base_url=base,environ_overrides={'ragepilot.wifi':True})
  assert rig.tick(25)==50
  token=client.get('/ragepilot/health',**args).json['limit_review']['id']
  def post(origin=base):
    return client.post('/ragepilot/limit-review',json=dict(id=token,choice='yes'),headers={'Origin':origin},**args)
  assert post('https://other').status_code==403
  phone.paired.return_value=False
  assert post().status_code==403
  phone.paired.return_value=True
  assert post().status_code==200
  assert post().status_code==409
  assert rig.tick(25)==25


def test_gap_rejects_old_response_and_keeps_offset_off(rig):
  assert rig.tick(25)==50
  old=review.current()['id']
  assert rig.tick(0)==50
  assert not review.respond(old,'yes')
  assert rig.tick(25)==50
  assert review.respond(review.current()['id'],'yes')
  assert rig.tick(25)==25
  rig.cfg.slc_fallback_set_speed=False
  rig.cfg.slc_fallback_previous_speed_limit=True
  for _ in range(10):
    assert rig.tick(0)==25


def test_pending_does_not_write_previous_or_reprompt_same_zone(rig):
  assert rig.tick(25)==50
  assert rig.delegate.previous_speed_limit==50*CV.MPH_TO_MS
  assert review.respond(review.current()['id'],'no')
  assert rig.tick(25)==50
  assert rig.tick(50)==50
  assert not rig.delegate.speed_limit_changed
  assert rig.tick(25)==50
  assert review.current()['mode']=='pending'
