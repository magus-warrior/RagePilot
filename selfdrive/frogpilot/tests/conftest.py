"""Run the cases listed in apex_previous_rules.txt on Apex without lane memory."""
from pathlib import Path

import pytest

PREVIOUS = {line for line in Path(__file__).with_name('apex_previous_rules.txt').read_text().splitlines()
            if line and not line.startswith('#')}


@pytest.fixture(autouse=True)
def previous_apex_rules(request, monkeypatch):
  if f'{request.node.path.name}::{request.node.name}' in PREVIOUS:
    from openpilot.selfdrive.controls.lib.ragepilot_camry import LaneMidpointController
    monkeypatch.setattr(LaneMidpointController, 'MEMORY', False)
