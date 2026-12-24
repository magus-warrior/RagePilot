# Camry steering handoff · v63

Use `feature/camry-lane-midpoint`. The controller at `15bb2028` includes the bend torque change from `e28cfead`. It has passed device tests and replay. The first drive is still pending.

## Steering mode

Go to **Settings → RAGE PILOT → STEERING → Steering mode**, above Lane Confidence. The selection saves immediately. [Controls](selfdrive/controls/controlsd.py) reads it when the next drive starts. Changing it during a drive leaves the active mode unchanged. Changing modes between drives requires no device reboot.

- **Apex** is the default when the setting is unset. It follows the two-line midpoint and checks for disagreement with the model.
- **Pulse** shares the motion estimate with Apex and uses its own response and fallback corrections.
- **Solo** follows the model through the Camry torque loop.

Verify a fresh `path_recovery_version=63` and `centering_mode` before scoring. The faster position estimate was an offline experiment. It has no UI switch.

## What to measure

The priority is a bend with two clear lines and uninterrupted tracking through the exit. Also capture a straight, a crossing and a slowdown. Use the device instructions in `/data/toadpilot/NEXT_DRIVE.md`.

1. Compare both boundaries, width, heading and measured midpoint with the estimated position and drift. Measure the time between observed and estimated center crossings.
2. Compare near and preview arcs, selected turn, wheel angle and yaw. [The allowance](selfdrive/toad_modeld/camry_lane_reference.py) now accounts for torque needed to hold the near arc. Compare `centering_midpoint_check.limited_can` with raw and stepped requests, EPS torque, the pending request and the return paired two publications back.
3. Report first-second and full-window error, both peaks, time within 5 cm and outside 10 cm, and wheel reversals. Separate driver input, hands-off tracking, confidence interruptions, holds and fallback. Keep driver override, fault handling and Toyota limits intact.

## Replay baseline

Each row averages 18 matched responses to the saved 46 mph Apex bend. The original replay uses recorded EPS with a filtered adjustment in 15 trials. The second comparison derives EPS from the simulated steering return after initialization.

| EPS input | Swing, v62 → v63 | Mean absolute offset, v62 → v63 |
| --- | ---: | ---: |
| Original | 40.49 → 19.58 cm | 15.23 → 13.34 cm |
| Simulated return | 20.35 → 17.91 cm | 12.76 → 13.30 cm |

Driver input interrupted tracking at tick 313. In the original replay the mean number of discrepancies above 15 CAN units after input rose from 36.7 to 54.9 ticks. No such discrepancies occurred during direct tracking across 144 response trials and six freeway replays.

Keep the [position update](selfdrive/controls/lib/ragepilot_camry.py) at 9% for this comparison. Increasing it to 30% reduced estimated crossing lag from 0.41 to 0.10 s but increased swing from 19.58 to 21.99 cm. The 38 mph crossing mean error fell from 10.24 to 9.93 cm. Compare real steering response before revisiting that tradeoff.
