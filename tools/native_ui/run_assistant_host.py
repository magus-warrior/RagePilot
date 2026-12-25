"""Host-only Flask and reboot tests. Run as a standalone process from the repo root."""
import pytest, sys
from unittest.mock import MagicMock
from pathlib import Path
sys.path.insert(0,str(Path.cwd()))
import openpilot.selfdrive.frogpilot.fleetmanager
for dep in ('selfdrive.frogpilot.fleetmanager.helpers', 'common.params', 'common.realtime', 'common.swaglog', 'system.hardware.hw', 'selfdrive.navd.helpers'):
  sys.modules['openpilot.' + dep] = MagicMock()
sys.exit(pytest.main(['-q','selfdrive/frogpilot/tests/test_model_reboot.py','selfdrive/frogpilot/tests/test_hal.py']))
