"""Run inside the compatibility image with isolated params and no physical ignition."""
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from openpilot.system.manager import manager, screenless
from openpilot.system.manager.process_config import managed_processes


def test_park_start_stop_with_real_process_predicates():
  phases = iter([(False, False), (True, False), (True, True), (False, False)])
  seen = []
  settings = NS(model='toad-macrostiff', model_version='v11', classic_model=False, tinygrad_model=False,
                no_logging=False, ragepilot_live_steering_delay=False)
  params = Mock()
  params.get_bool.return_value = False
  params.get.return_value = 'local'
  params_memory = Mock()

  class Messages(dict):
    alive = dict(deviceState=True, pandaStates=True)
    valid = dict(deviceState=True, pandaStates=True)

    def update(self, timeout):
      ignition, started = next(phases)
      self['pandaStates'] = [NS(ignitionLine=ignition, ignitionCan=False)]
      self['deviceState'] = NS(started=started)
      if not ignition and len(seen) > 3:
        params.get_bool.side_effect = lambda k: k == "DoShutdown"

  sm = Messages(carParams=NS(notCar=False), frogpilotPlan=NS(togglesUpdated=False))
  procs = {k: Mock(proc=None) for k in set(managed_processes) | {'cockpit'}}
  for proc in procs.values():
    proc.get_process_state_msg.return_value = {}
  selected = ['card','controlsd','camerad','torqued','toad_modeld','modeld','classic_modeld','tinygrad_modeld','ui','updated']

  def capture(procs, started, **kw):
    seen.append({name for name in selected if name not in kw['not_run'] and
                 managed_processes[name].should_run(started, params, kw['CP'], kw['classic_model'],
                                                   kw['tinygrad_model'], kw['frogpilot_toggles'])})

  with patch.multiple(manager, managed_processes=procs, ensure_running=capture, Params=Mock(return_value=params),
                      params_memory=params_memory, get_frogpilot_toggles=Mock(return_value=settings),
                      persist_ragepilot_torque_last_route=Mock(), persist_ragepilot_stop_go_last_route=Mock()), \
       patch.multiple(manager.messaging, SubMaster=Mock(return_value=sm), PubMaster=Mock()), \
       patch.object(screenless, "prepare", return_value=settings), patch.object(screenless, "wait_for_preview") as preview:
    manager.manager_thread(screenless_mode=True)
  assert seen == [set(), set(), set(), {'card','controlsd','camerad','torqued','toad_modeld'}, set()]
  preview.assert_called_once()
  assert [c.args[1] for c in params.put_bool.call_args_list if c.args[0] == "IsOnroad"] == [False, True, False]

def test_passive_torqued_reports_data_without_writing_tune(monkeypatch):
  from cereal import car
  from openpilot.selfdrive.locationd import torqued
  monkeypatch.setenv("RAGEPILOT_OBSERVER", "1")
  params, shared, pm, sm, estimator = (Mock() for _ in range(5))
  params.get.return_value = car.CarParams.new_message(passive=True).to_bytes()
  sm.frame = 240
  sm.update.side_effect = [None, StopIteration]
  sm.__getitem__ = Mock(return_value=NS(togglesUpdated=False))
  sm.updated = {}
  sm.all_checks.return_value = False
  estimator.ragepilot_high_torque_authorized = False
  with patch.multiple(torqued, Params=Mock(side_effect=[params,shared]), TorqueEstimator=Mock(return_value=estimator),
                      config_realtime_process=Mock(), get_frogpilot_toggles=Mock(return_value=NS(liveValid=True))), \
       patch.multiple(torqued.messaging, SubMaster=Mock(return_value=sm), PubMaster=Mock(return_value=pm)):
    import pytest
    with pytest.raises(StopIteration):
      torqued.main()
  assert estimator.get_msg.call_args.kwargs['valid'] is False
  pm.send.assert_called_once_with('liveTorqueParameters', estimator.get_msg.return_value)
  for store in (params, shared):
    store.remove.assert_not_called()
    store.put_nonblocking.assert_not_called()
  shared.get_bool.assert_not_called()
