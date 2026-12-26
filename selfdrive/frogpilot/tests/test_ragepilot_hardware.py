import importlib
import os
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from openpilot.system.hardware import ragepilot
from openpilot.system.manager import process_config

PROCESSES = {"dmonitoringd", "dmonitoringmodeld", "micd", "soundd"}


@pytest.mark.parametrize("profile", ["standard", "lite", "unknown"])
def test_manager_profiles(profile):
  try:
    with patch.dict(os.environ, RAGEPILOT_HARDWARE=profile), patch("openpilot.system.hardware.TICI", True), \
         patch("openpilot.system.hardware.PC", False):
      importlib.reload(ragepilot)
      config = importlib.reload(process_config)
      assert ragepilot.STANDARD == (profile != "lite")
      for name in PROCESSES:
        proc = config.managed_processes[name]
        assert proc.enabled == ragepilot.STANDARD
        assert proc.should_run(True, None, SimpleNamespace(notCar=False), False, False, None)
      assert config.managed_processes["camerad"].enabled
  finally:
    importlib.reload(ragepilot)
    importlib.reload(process_config)


@pytest.mark.parametrize("name", PROCESSES)
def test_stopped_or_unlisted_process(name):
  processes = [SimpleNamespace(name=n, running=True) for n in PROCESSES - {name}]
  assert ragepilot.missing_hardware_processes(processes) == {name}
  processes.append(SimpleNamespace(name=name, running=False))
  assert ragepilot.missing_hardware_processes(processes) == {name}
  processes[-1].running = True
  assert not ragepilot.missing_hardware_processes(processes)


def test_lite_skips_actions_requiring_driver_absence():
  from openpilot.selfdrive.frogpilot import frogpilot_utilities as utilities
  with patch.object(utilities, "LITE", True), patch.object(utilities, "wait_for_no_driver") as wait:
    utilities.lock_doors(60, None)
    utilities.restart_processes(None)
    wait.assert_not_called()


@pytest.mark.parametrize("camera", [True, False])
@pytest.mark.parametrize("speaker", [True, False])
@pytest.mark.parametrize("mic", [True, False])
def test_independent_peripherals(camera, speaker, mic):
  pcm = "00-00: Audio :" + (" playback 1 :" if speaker else "") + (" capture 1" if mic else "")
  skipped = ragepilot.unavailable_processes(camera, pcm)
  assert ("dmonitoringd" in skipped) == ("dmonitoringmodeld" in skipped) == (not camera)
  assert ("soundd" in skipped) == (not speaker)
  assert ("micd" in skipped) == (not mic)


def test_late_peripherals_are_reprobed():
  from unittest.mock import mock_open
  from msgq.visionipc import VisionStreamType

  pcm = "00-00: Audio : playback 1 : capture 1"
  with patch("msgq.visionipc.VisionIpcClient") as client, \
       patch.object(ragepilot.HARDWARE, "get_sound_card_online", side_effect=[False, True]), \
       patch("builtins.open", mock_open(read_data=pcm)):
    client.available_streams.side_effect = [set(), {VisionStreamType.VISION_STREAM_DRIVER}]
    assert set(ragepilot.probe_hardware()) == PROCESSES
    assert ragepilot.probe_hardware() == []
    client.available_streams.assert_called_with("camerad", block=False)
