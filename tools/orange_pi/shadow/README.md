# Pi slowdown review

Use **Settings → Gas / brake → Pi slowdown review** on the comma's HTTPS cockpit. Off stops observation and logging. Shadow can be selected while driving and follows the existing cockpit authorization policy. Both modes leave the driver and the existing planner in control. There is no mode that sends commands.

## One preference

The comma stores the choice and a change identifier in a private `/data/ragepilot-vision/shadow.json`. Missing or invalid preferences mean Off. The worker and settings API read this file. A fresh report in shared memory acknowledges the selected version. A report from another version or at least a second old cannot show an active worker. Camera results expire after 250 ms. The page polls once per second, so use the trace for short events.

On a paired device with the accessory enabled, the sender launcher starts a separate unprivileged subscriber. Use `bash tools/orange_pi/start.sh shadow` from the **installed** checkout to start just the subscriber. It opens no network port. A missing worker displays a waiting status. The cockpit needs an ordinary start after an API upgrade.

## What is measured

- Match the paired RK3588 qRoad result to the exact model frame and camera end timestamp. Match radar to the model publication timestamp. The primary lead must be explicitly empty. A radar or model lead, including a newer one, suppresses the estimate.
- Require valid vehicle data in Drive, longitudinal assist active, neither pedal pressed, and 0.5–5 m/s. Missing evidence suppresses a result.
- Apply the replay's calibrated ground projection and full-interval overlap check. Reject clipped boxes, passengers and targets outside the 2–20 m study interval. Require the predicted path to cover the entire range. Live observations lack the depth, road masks and fitted trajectories available in the offline study.
- Require three distinct frames of the same class and track, gaps no longer than 150 ms, and confidence at least 0.55. Once confirmed the score can dip to 0.45. Lost evidence, a changed link, a failed gate or a large position jump resets confirmation.
- The positive magnitude `estimate_mps2` describes stopping one metre before a **stationary** ground contact referenced to the camera. It uses speed squared divided by twice the remaining distance. Values above 3 m/s² are marked and clipped. The study omits moving targets' future positions, grade, actuator delay and the footprint of the car. It cannot establish when to brake.

The worker logs numeric summaries and state changes without images in `shadow.jsonl` beside the preference. Rotation keeps one previous file, at most 2 MiB each. It writes no vehicle settings or commands. Neither the fitted scene nor the vehicle's later course is an input.

## Check locally

Run from the repository root with Python 3.11 and NumPy. Cockpit tests also require the native openpilot environment.

```sh
python3 -B -m unittest tools.orange_pi.shadow.test_review tools.orange_pi.shadow.test_worker
python3 -B -m pytest selfdrive/frogpilot/tests/test_apex_shadow.py
python3 -B -m tools.orange_pi.shadow.replay "$RUN" "$APEX_DRIVE/turn-input/observed.json"
```

The last command uses a private Pi loopback run and the matching turn. It skips rows without an exact path. Recorded empty leads without a matching publication and missing CAN validity remain unknown. Use the counts to distinguish absent evidence from rejected geometry.
