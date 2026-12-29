"""The display must not select a different longitudinal planner."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.toad_modeld.starpilot_response import (LONGITUDINAL_PLANNER_ENV, latch_longitudinal_planner_preference,
                                                               starpilot_longitudinal_planner_enabled)


@pytest.mark.parametrize('screenless', [False, True])
@pytest.mark.parametrize('saved', ['frogpilot', None, 'invalid'])
def test_manager_selects_planner_before_starting_children(tmp_path, monkeypatch, saved, screenless):
  from openpilot.system.manager import manager
  from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import enabled_inputs

  _, _, toggles = enabled_inputs()
  preference = tmp_path / 'longitudinal-planner'
  if saved:
    preference.write_text(saved + '\n')
  # A previous launcher's environment must not decide this manager's selection.
  monkeypatch.setenv(LONGITUDINAL_PLANNER_ENV, 'other' if saved == 'frogpilot' else 'frogpilot')
  monkeypatch.setattr(manager, 'latch_longitudinal_planner_preference', lambda: latch_longitudinal_planner_preference(preference))
  monkeypatch.setattr(manager, 'Params', lambda: NS(get=lambda *args, **kwargs: None))
  monkeypatch.setattr(manager, 'get_frogpilot_toggles', lambda: toggles)
  monkeypatch.setattr(manager.messaging, 'SubMaster', lambda *args, **kwargs: {'carParams': None})
  monkeypatch.setattr(manager.messaging, 'PubMaster', lambda *args: None)
  monkeypatch.setattr(manager, 'write_onroad_params', lambda *args: None)
  monkeypatch.setattr(manager, 'cloudlog', NS(bind=lambda **kwargs: None, info=lambda *args: None))

  class FirstLaunch(Exception):
    pass

  def check_selection(*args, **kwargs):
    assert starpilot_longitudinal_planner_enabled(kwargs['frogpilot_toggles']) == (saved != 'frogpilot')
    raise FirstLaunch

  monkeypatch.setattr(manager, 'ensure_running', check_selection)
  with pytest.raises(FirstLaunch):
    manager.manager_thread(screenless_mode=screenless)
