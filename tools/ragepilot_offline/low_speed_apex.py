"""Compare the original speed range with the deployed Apex selector offline."""
from openpilot.selfdrive.controls.lib.ragepilot_camry import LaneMidpointController, LowSpeedApex


def compare(speed=7., seed=4, delay=.25):
  """Compare matched synthetic lanes and delays using the existing curvature simulator."""
  from statistics import mean
  from unittest.mock import patch

  from openpilot.tools import ragepilot_centering_sim as sim

  for name, scenario in (
    ('centered path', dict(preferred=0.)),
    ('22 cm model lean', {}),
    ('lean on bend', dict(road=.0018)),
    ('lean with missing paint', dict(events=[('paint', 4., 5.)])),
  ):
    for controller in (LaneMidpointController, LowSpeedApex):
      trace = []
      with patch.dict(sim.LANES, apex=controller):
        samples = sim.run(speed=speed, controller='apex', trace=trace, seconds=10., seed=seed,
                          delay=delay, mismatch=0., **scenario)
      offsets = [abs(row[0])*100 for row in samples]
      yield dict(scene=name, controller=controller.__name__,
                 mean_cm=round(mean(offsets), 2), last_five_seconds_cm=round(mean(offsets[500:]), 2),
                 outside_10cm_s=round(sum(x > 10. for x in offsets)*sim.DT, 2),
                 active_s=round(sum(row[1] for row in trace)*sim.DT, 2))


if __name__ == '__main__':
  for result in compare():
    print(result, flush=True)
