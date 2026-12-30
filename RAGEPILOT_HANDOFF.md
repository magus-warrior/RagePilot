# Camry unified Apex handoff · 28 December 2026

## 29 December · Steering micro-corrections

The driver wants the centered path to stay steady, like earlier comma lane planning. Measure actual wheel reversals during continuous Apex tracking. Evaluate the measured midpoint separately from single-stripe steering with remembered width and clearance. Compare the reference [lane planner](https://github.com/commaai/openpilot/blob/v0.7.10/selfdrive/controls/lib/lane_planner.py) and [torque controller](https://github.com/commaai/openpilot/blob/master/openpilot/selfdrive/controls/lib/latcontrol_torque.py). The latest path and timing trials regressed in replay and remain isolated. See [measurements and rollback files](/data/toadpilot/wobble-VY5DcTiH/delay/RESULTS.md). No activation or installation of these trials.

## Closed-lot evaluation

The owner requested installation and restart of the experimental uni build. The steering code is in `cc075c97`, following changes in `26b06717` and steering diagnostics in `f13997bb`. The source and screenless checkouts have matching runtime changes. Claude’s v68 experiment `4b538485` is deprecated and remains in Git history.

The screenless service restarted at 19:19 PST on boot `975a4f7e-3c73-47c6-8a68-4de07d84db53`. Manager PID 86794 started from `/data/ragepilot-bench` with toad-pop-v2. The cockpit PID 86858 inherited the FrogPilot planner preference. The office check showed ignition off, no CAN traffic and no controls process. The controller selection was verified by importing the installed module. Confirm fresh controlsd and plannerd processes on ignition. Check the status fields `lane_reference_observer` (uni), `lane_reference_source`, `lane_reference_source_ticks`, `lane_reference_observer_share`, Apex mode and 60 percent confidence. PathRecovery retains version 67.

The opt-in file `/data/toadpilot/apex-observer` contains `uni`. Removing it before the next controller start selects v67. Baseline files, checksums, replay results and the rollback script are under `/data/toadpilot/observer-check-6ej6Zv2W`. Restore the exact prior steering files while offroad with `python3 /data/toadpilot/observer-check-6ej6Zv2W/install.py rollback`. Preserve recordings.

In closed-loop replay of the original 27 toxzqovx windows the installed build reduced mean absolute offset from 8.16 to 4.29 cm. At 524.82–533.57 s it still leaned right and averaged 7.43 cm against 5.08 for v67. On the broader 40-window set the time on the model increased from 0.22 to 0.83 seconds of sampled ticks. Inspect the first width exits and the actual strong-line choice before any further rollout. A new recording is needed to check single-line steering, genuine forks, torque and the return to two lines. Leave the map gate and vehicle limits in place.

## Aggressive following and stops

Aggressive is still 1.00 s, with 0.01 s adjustments. The shared manager latch runs at startup on both screen and screenless devices. Check the planner child on ignition.

See the [measurements and rollback](/data/toadpilot/spacing-en0Z2hlT/RESULTS.md). Check matched-speed radar range, acceleration changes on approach, final clearance and time from positive output to motion. Replay and simulation improved spacing consistency. Creeping starts remain mixed. Both paths reached contact in the simulated 4.0 m/s² lead stop without intervention. No vehicle performance claim or change to braking limits.

## First decisions to investigate

**Lane exits.** Of 496 distinct observed last_end timestamps, 101 cited changing_width, 98 width and 53 lane_step_miss. These include legitimate releases. A further 30 cited confirming. In `selfdrive/toad_modeld/camry_lane_reference.py`, CamryLaneReference._observe clears the history on a midpoint step over 8 cm or width step over 15 cm. This precedes the eight-frame width test and the two-second opening test in `selfdrive/controls/lib/ragepilot_camry.py`. Trace both fitted boundaries, uncertainty, preview, frames and steering feedback before adjusting thresholds.

- Early example at 709.588 s, frame 13868. Width jumped 19.66 cm while the midpoint moved 0.19 cm. The isolated change prevented six of seven first exits. Four of those six had a later interruption within 1.4 s.
- All 23 later confirming exits reproduced. The isolated change prevented **zero**. Eight crossed only the width limit. Fifteen crossed the midpoint limit, including three that also crossed the width limit. Four of those 15 crossed back over the prior midpoint within three frames. Five were still at least 8 cm away in the same direction three frames later.
- Compare frames 49541 at 2493.217 s and 53436 at 2687.967 s. In the first, the left boundary moved 21.12 cm, the right 1.34 cm and the midpoint returned within 0.94 cm of its previous value on the next frame. In the second the midpoint displacement grew from 8.39 to 26.81 cm over three frames. Inspect earlier fits at the same road location, wheel motion, camera evidence and one-sided divergence. Later frames can evaluate an explanation but cannot inform an earlier live decision. See `late/replay`, `late/paths` and `late/summary` in the comparison directory.

**Swing with full lane authority.** Run 80, 838.74–872.33 s, averaged 17.0 cm absolute offset in the first second and 11.6 cm overall. It spent about 19 s beyond 10 cm and 3.2 s beyond 20 cm. It moved from 23.5 cm left at 840.54 s through center to 17.3 cm right at 847.12 s. The prior centering build produced effectively identical requests on the first swing. Removing the learned bias worsened four of nine earlier windows. Separate rate estimation, road curvature and learned bias in both directions. See `check/returns`, `check/swing-compare`, `check/isolated-prior` and `evidence/swing` in the recording.

Join steering terms.model_ns to ts.modelV2. Compare midpoint_check.left_m and estimate_m from the same publication. Match returned commands to the earlier requests by sequence, then check wheel response. Treat missing intervals as unknown. A 5 Hz label cannot establish a steering transition.

## Steering comparisons kept off the device

- The isolated worktree is [inline](/data/toadpilot/web-apex-UvUJoI3l/inline). See [the diff](/data/toadpilot/web-apex-UvUJoI3l/apex-review.patch). Three regression cases failed on v67 and all 26 width tests passed on the change. In four recorded windows, model time fell from 12.486 to 10.030 s, with 8.098 s unknown. It failed the later resets above.
- Revision `4b538485` retained history via paint_gap holds. Count holds separately from active tracking. Simulated mean absolute offset across 16 symmetric width cases was 4.39 cm for v67, 3.02 cm for the isolated change and 2.60 cm for v68. In simulated one-sided openings at 10 and 20 cm/s, v68 released one or two frames later than v67 in 44 of 64 cases. At 5 cm/s, v67 and the isolated change missed 28 of 32 releases, v68 missed all 32. These are simulation results.
- Earlier 12/8 cm experiment `62688ded` delayed release by 101 ms and increased model time in the 531–543 s window. See [the earlier comparison](/data/toadpilot/apex-ch4-XkPGmQxl/RESULTS.md) and [restart record](/data/toadpilot/apex-ch4-XkPGmQxl/RESTART.md). Preserve the baselines. Test new steering work in isolation.

### Reproduce offline on the comma

Run offroad, one job at a time. The first two commands after setup summarize saved results. The last two replay the recorded samples without writing to controls. The replay approximates eligibility and steering feedback.

```bash
export W=/data/toadpilot/web-apex-UvUJoI3l
cd "$W"
source ./replayenv
python3 summary-late.py
python3 metrics.py
nice -n 19 python3 verify-late.py
nice -n 19 python3 compare-intervals.py baseline inline v68
```

## Phone display and cruise MAX

**Same-network access is live.** At 17:16 PST the screenless service was back up with web PID 35770 on the same boot. The HTTPS cockpit accepts clients on the current Wi-Fi subnet without a MAC check or browser cookie. This includes settings, controls and offroad recordings. Set `RAGEPILOT_REQUIRE_PAIRING=1` in the service environment before startup to restore browser pairing. A cookie-free check returned two recordings, 60 segments, telemetry and a video range. Backups are in `/data/toadpilot/cockpit-access-wywC16mC`.

The two installed copies of cockpit.js, road-hud.js and road-hud.css matched the served HTTP and HTTPS files. Both labels now show stale status together, retain the 500 ms cutoff and show “Checking width” for width_confirming. Reload any already-open page. In a six-second browser test with 120 ms replies, false expirations fell from nine to zero. The recording did not measure phone rendering. Regression test `tools/native_ui/test_apex_status.cjs` passed against served pages. Original assets are under `$W/openpilot` and `$W/ragepilot-bench`.

**Cruise refusal remains open.** No matching cruise POST was captured during the checked window. For a recurrence record the timestamp and exact displayed text, distinguish voice readback from the speed menu and check whether POST /ragepilot/cruise reached the device. Trace choices, ticket issuance and submission through fleetmanager/static/cruise.js, fleetmanager/cruise.py and phone_cruise.py under selfdrive/frogpilot. Check fresh car and longitudinal state, stock MAX and ticket invalidation. Preserve the configured access policy and freshness checks. Do not send a live cruise command to reproduce it.

## When asked to monitor

Run `/data/openpilot/tools/ragepilot_offline/start_apex_watch.sh` onroad. Reuse a healthy recorder. Confirm the log advances and both archives grow. Verify fresh controller mode, model, settings, carControl.latActive and lane_reference separately. Do not restart or tune during capture.

The launcher alone does not enforce the tighter resource limits. Use the previous [resource guard](/data/toadpilot/drive-toxzqovx/resource-guard.sh) with the **new** recorder PID, directory and log. Verify the PID's stdout points to that log before starting one guard. It stops at about 255 MiB total capture, below 1 GiB available memory or below 4 GiB free disk. Preserve relevant video, indexes, scenes and diagnostics before rotation. From /data/toadpilot use `./watch_apex.sh --read "$RUN" --at last` with the new capture directory. Add `--steering` for the higher-rate stream. To stop just that recorder use `touch "$RUN/stop"`.
