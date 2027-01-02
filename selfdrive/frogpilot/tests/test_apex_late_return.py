"""A late control tick publishes its request late. The returned command still identifies that request."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls import controlsd
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import camry_packet
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, setup_mode
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery


def check_late_return(sign, *, sent=None, older=10.02, latest=10.0271, stamp=10.0309, now=10.0336):
  # Publication times from the recorded exit at 12:52:13 on December 31.
  f = ModelPathRecovery().feedback
  f.check(camry_packet(sign*100), 10.010, 10.014, True, False)
  f.record(10.011, sign*110/1500., True)
  f.record(older, sign*120/1500., True)
  f.check(camry_packet(sign*110), 10.022, 10.0235, True, False)
  f.record(latest, sign*130/1500., True)
  f.check(camry_packet(sign*120 if sent is None else sign*sent), stamp, now, True, False)
  return f


@pytest.mark.parametrize("sign", [-1, 1])
def test_late_request_is_still_the_returned_request(sign):
  f = check_late_return(sign)
  assert f.older[1]*1500 == pytest.approx(sign*120)
  assert f.previous_exact and f.blocked_by is None


@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("change", [
  dict(sent=130),  # the newer request
  dict(sent=119),  # limited by the car
  dict(stamp=10.0260),  # published before the newer request
  dict(latest=10.0240),  # requests too close together
  dict(older=10.0240, latest=10.0295, stamp=10.0310),  # too recent to have come back
  dict(now=10.0470, stamp=10.0440),  # stalled stream
])
def test_wrong_or_stalled_returns_stay_rejected(sign, change):
  assert not check_late_return(sign, **change).previous_exact


@pytest.mark.parametrize("side", [-1, 1])
def test_apex_keeps_steering_through_one_late_tick(monkeypatch, side):
  monkeypatch.setenv("RAGEPILOT_APEX_OBSERVER", "uni")
  c, cs = setup_mode("apex")
  requests = []
  for i in range(300):
    now = 10.+i*.01
    sent = requests[i-2] if i > 1 else 0
    monkeypatch.setattr(controlsd, "time", NS(monotonic=lambda now=now: now))
    c.camry_driver_time = now-.003
    c.sm.logMonoTime = dict(modelV2=round((9.995+i//5*.05)*1e9), carOutput=round((now-.003)*1e9),
                            liveCalibration=round((now-.2)*1e9), liveLocationKalman=round((now-.02)*1e9))
    c.sm["carOutput"].actuatorsOutput = camry_packet(sent)
    c.desired_curvature = c._camry_path_curvature(cs, lane(i//5, offset=side*.05, width=3.3), True)
    requests.append(side*(20+i % 40))
    # The request normally goes out 3.6 ms after the check. Make one 2.9 ms late.
    late = .0029 if i == 200 else 0.
    c.starpilot_path_recovery.feedback.record(now+.0036+late, requests[-1]/1500., True)
    if i >= 150:
      assert c.camry_lane.active and c.camry_lane.runs == 1, (i, c.camry_lane.reason)
