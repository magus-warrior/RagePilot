# RAGE PILOT longitudinal maneuver tests

These tests exercise the Camry Hybrid's FrogPilot longitudinal planner, native MPC solver and radar track filter at 20 Hz. They generate the inputs in memory, use temporary parameters, and feed the planner's published target back into an idealized car. They do not subscribe to device telemetry, send CAN commands, change the model, or enable Autospeed.

## Running the suite

Use the openpilot environment with the native longitudinal solver built. From the repository root, run the entire matrix or select a group with pytest.

```sh
PYTHONPATH=. python3 -m pytest -q tools/longitudinal_maneuvers
PYTHONPATH=. python3 -m pytest -q tools/longitudinal_maneuvers -k 'resume or NaN'
PYTHONPATH=. python3 -m pytest -q tools/longitudinal_maneuvers -k 'standard and cut'
```

The full matrix includes 245 cases and takes several minutes on a C3 Lite. Use offroad hardware or a development machine. Pytest names include the lead behavior, profile and forced deceleration where applicable.

| Group | Cases | Main check |
| --- | ---: | --- |
| Standard scenarios | 12 | Stopping, braking, cut-in on lead two, radar override, cruise input recovery, disabled planner and restart |
| Forced deceleration | 11 | Same scenarios except restart, with forced slowing |
| Adversarial forecasts | 222 | 74 combinations each for aggressive, standard and relaxed profiles, including incorrect forecasts of a lead accelerating |

Every step checks for a valid published plan, finite acceleration and solver state, and successful optimization. The upstream minimum simulated gap is 0.4 m when a lead is present. Restart checks for a prompt response to a departing lead. A forced stop must end stopped or still decelerating. The result also records minimum gap, peak deceleration, terminal speed and acceleration, and time waiting to restart. The minimum gap is a collision regression check. It is not a recommended following distance.

## What the simulation measures

- The Camry hybrid ECU fixture selects the Toyota actuator delay and stop threshold. The tests use normal cruise with the Camry maximum-speed limiter enabled. The unrestricted upstream cruise input is capped at the valid Toyota setting of 145 km/h. The deliberately invalid cruise case still inputs NaN.
- Each profile uses this fork's default headway and jerk weights. The simulated model uses the MacroStiff message format. The tests never load the network. Normal cruise tracks radar-derived motion, so different hypothetical camera forecasts can yield identical results.
- The scenario supplies lead visibility and position. The tests cover the planner's response after association. They do not validate camera detections, radar association, road grade, tire grip, actuator lag or real stopping distance. As in the source suite, the disabled case exercises numeric planner output with control inactive.
- Ideal forecasts use the simulated lead's future motion. The wrong-forecast cases deliberately decouple that prediction from the true trajectory. Results from perfect forecasts alone overstate the benefits of a predictor.

Adapted from [commaai/openpilot at 4f3eb3f8](https://github.com/commaai/openpilot/tree/4f3eb3f8fe76d8359ff7c14a57489bf269998250/openpilot/selfdrive/test/longitudinal_maneuvers). The original scenario definitions and evaluation rules are from comma.ai under the [MIT license](../../LICENSE). This version uses pytest, the fork's cereal messages, the Camry's planning interface and the local radar filter.
