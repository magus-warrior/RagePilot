# Camry Apex handoff for Claude · 28 December 2026

**Start with the 23 later resets and the swing in run 80.** The driver reported better driving but intermittent Apex/Lateral labels, poor settling and a cruise MAX refusal about fresh data. The display fix is installed. Steering remains v67. The later replay ruled out the proposed width change as a general fix. No steering experiment was installed.

Read [the comparison](/data/toadpilot/web-apex-UvUJoI3l/RESULTS.md) and [the steering traces](/data/toadpilot/drive-toxzqovx/check/FINDINGS.md). Follow [AGENTS.md](/data/openpilot/AGENTS.md) and [/data/AGENTS.md](/data/AGENTS.md). The user wants a correction at the first incorrect decision, with measured results and brief updates.

## What actually ran

- The recording in `/data/toadpilot/drive-toxzqovx` covers boot seconds 246.7–2754.1 on boot `46c5325f-7201-4776-ad51-ec808520d190`. Controls PID 1697 started at 14:53:13 PST from `/data/ragepilot-bench`. Fresh reports identified RagePilotController, Apex v67, toad-pop-v2 and 60% confidence. Preserve activation.txt, session.json, samples.zst, steering.zst and evidence/. Capture stopped at 15:38:52 PST at the storage limit.
- At 16:50 PST the device was offroad on boot `975a4f7e-3c73-47c6-8a68-4de07d84db53`, with no controlsd or active recorder. Web PID 1488 ran from `/data/ragepilot-bench`. Recheck the process, boot, start time, cwd and fresh status on the next drive.
- Source `/data/openpilot` was on RagePilot at `5e50e233`. The local tracking ref origin/RagePilot pointed to `4b538485` (v68). Both installed trees matched v67 controller SHA-256 prefix `7b87440d5d99` and lane reference `7095a5e99e47`. Backups are `baseline.py` and `baseref.py` in `/data/toadpilot/apex-ch4-XkPGmQxl`. The device checkout stays on the v67 steering files. Pulling the remote branch also installs the v68 experiment.

## v68 · paint memory and width thresholds in the controller

Revision `4b538485` is on the remote branch. The recorded drive used v67. The v68 comparison simulated curvature selection without steering torque or rack motion.

- **Cause.** One bad camera frame cleared the lane history and the Apex weight. Recovery took 0.4 s of confirmation and a 1 s ramp. The paint memory written for this (`ApexLaneMemory`) stayed in tools/ragepilot_offline and never ran in the car. The width check used one 12 cm threshold to leave and resume, then an extra eight-frame wait before resuming.
- **Paint memory.** From 10 m/s, a fully established track keeps its history through at most three consecutive unusable frames and four per second (`paint_gap`). It holds the last request for up to 0.17 s and only eases toward the model. Driver input, signals, brake, stale or unmatched feedback, road edges, an opening ahead and tight bends still release at once.
- **Width.** Release above 12 cm of one-sided growth for three frames, or at once above 18 cm. Resume below 8 cm for three frames. Widths seen in the last 12 s and paint that moves once and stops do not count as a split.
- **Ramp.** Full weight returns in about 0.33 s when tracking was full within the last 2 s. It stays 1 s after driver input or an excluded state.
- **Check on the next drive.** `path_recovery_version` 68. Count `lane_reference_last_end.reason` by type, especially `paint_gap`, `changing_width`, `width`, `confirming` and `geometry`, and compare time beyond 10 cm with the v67 baseline. In the earlier simulation, slow openings released 0.1–0.25 s later, and a 5 cm/s opening hidden in 3 cm of width wander usually was not detected within five seconds.
- The continuous swing in run 80 remains unresolved.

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
