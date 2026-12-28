# Camry Apex · next drive · 28 December 2026

## v68 · paint memory and width thresholds in the controller

Not yet driven. Simulated curvature selection only, with no torque or steering rack. The sections below describe v67 recordings.

- **Cause.** One bad camera frame cleared the lane history and the Apex weight. Recovery took 0.4 s of confirmation and a 1 s ramp. The paint memory written for this (`ApexLaneMemory`) stayed in tools/ragepilot_offline and never ran in the car. The width check used one 12 cm threshold to leave and resume, then an extra eight-frame wait before resuming.
- **Paint memory.** From 10 m/s, a fully established track keeps its history through at most three consecutive unusable frames and four per second (`paint_gap`). It holds the last request for up to 0.17 s and only eases toward the model. Driver input, signals, brake, stale or unmatched feedback, road edges, an opening ahead and tight bends still release at once.
- **Width.** Release above 12 cm of one-sided growth for three frames, or at once above 18 cm. Resume below 8 cm for three frames. Widths seen in the last 12 s and paint that moves once and stops do not count as a split.
- **Ramp.** Full weight returns in about 0.33 s when tracking was full within the last 2 s. It stays 1 s after driver input or an excluded state.
- **Check on the next drive.** `path_recovery_version` 68. Count `lane_reference_last_end.reason` by type, especially `paint_gap`, `changing_width`, `width`, `confirming` and `geometry`, and compare time beyond 10 cm with the v67 baseline. Watch real exits: slow openings released 0.1–0.25 s later in simulation, and a 5 cm/s opening hidden in 3 cm of width wander usually was not detected within five seconds.
- The swing without a switch below is not addressed.

**First question: is the widening detector too sensitive?** Check real lane exits and continuous swings separately. The driver reports repeated Apex/Lateral switches and poor settling on dashed straights. Judge recovery by measured position, wheel response and time off center.

## Start immediately when asked to monitor

Run `/data/openpilot/tools/ragepilot_offline/start_apex_watch.sh` on the comma. It reuses an existing recorder or starts a bounded one-hour capture in tmux. Confirm the printed log is advancing and both Zstandard archives are growing. Recheck after a stop or disconnection. The first line of the log names the capture directory. The device helper uses /data/ragepilot-bench. Never start duplicate readers. No restart or tuning during capture.

- Check activation.txt or compare boot, controlsd PID/start time and cwd against the install. Check session.json, fresh RagePilotController status, mode apex, confidence, model, carControl.latActive and lane_reference independently. Both builds say v67. A file hash alone cannot identify loaded code.
- Installed 11:58 PT in both trees at steering revision 47306441, controller SHA-256 starts 7b87440d5d99. Boot 76f91b71, PID 1682 started before installation. Rollback copy /data/toadpilot/apex-install-ohcTVptC/previous.py starts 3f6c828d4567. No restart was requested.
- Save relevant HEVC, idx, scene and diagnostics JSONL before rotation. Use sample t and mono for time alignment. From /data/toadpilot use `./watch_apex.sh --read "$RUN" --at last` or substitute monotonic seconds. Add --steering for the higher-rate stream. One press marks steering, two gap, three fork. Stop only this recording with `touch "$RUN/stop"`.

## Width and hysteresis first

Baseline /data/toadpilot/drive-0wih9574, POP V2, 60%, prior controller. 89 runs and 87 identifiable exits. 25 changing_width, 14 width, 36 runs under one second. Examine 959–965 s, especially runs 77–85. Footage 273–274. Do not count stale snapshots as exits.

1. Reconstruct the first failed camera frame with fitted left/right boundaries, confidence, uncertainty, heading, near and preview widths, curvature, junction, fork and driver inputs. Check video for a true split, paint jitter, a dip leaving the history or motion common to both lines. Raw near width differs from the controller fit.
2. In camry_lane_reference.py the eight-frame width check uses 12 cm conditional, 15 cm hard median change and 18 cm span with a narrow jitter exception. In ragepilot_camry.py the two-second check compares first/last five-frame medians. Growth above 12 cm with midpoint shift within 6 cm of half the growth can flag a fork. At 13 cm growth even a 1 cm shift fits. Test this sensitivity in both directions.
3. Installed hysteresis waits eight clean camera frames after a second opening within 1.5 s. It can reduce flicker by extending model time. Check width_confirming, first exit, reacquisition, time to full weight and actual offset. Test repeated short-window width failures separately.
4. **Offline comparison only.** Replay identical frames against the prior and installed builds. Compare separate enter/clear thresholds, starting with 12 cm enter and 8 cm clear, and two versus three fresh frames of persistence for ambiguous parallel paint. Count camera frames once. Keep immediate exits for verified divergence, forks, invalid data, driver intervention and feedback faults. Reject delayed real split detection, extra model time without recovery, increased opposite peaks or persistent bias. No new thresholds deployed by this handoff.

## Swing without a switch

Check footage 266–268. Run 33 went from 28 cm left to 30 cm right over several crossings. At 598.88 s the controller midpoint was 19.9 cm right and the filtered estimate 17.3 cm right. The fitted bend contributed +0.498 m/s² and the final request was +0.228. Compare correction headroom with the bend. Run 40 moved from about 21 cm right at 649.43 to 22 cm left at 655.08, crossing near 653.03. Compare delay and damping on this shallow section.

- Recheck the Dec 27 correction. Single-line and line-return counters stayed zero through both swings. Dec 27 session b0b510eb already swung before the later partial-clearance change. Its TSF-DO model differs from POP V2. See /data/toadpilot/tsf-timing-QiF21FYO/RESULTS.md. Compare on identical inputs before assigning blame. The installed rate change showed no measurable improvement in nine simulations. The swing remains unresolved.
- Join samples.zst and steering.zst by exact ts.modelV2. Deduplicate status by publication time and account for recovery.age_s. Compare midpoint_check.left_m with estimate_m in the same report. The earlier 20 versus 10 cm comparison mixed timestamps. Do not infer exact transitions from a 5 Hz snapshot. Use runs, ticks, last_end.at, reason, weight, reference and web age.
- Trace drift, rate_error_mps, feedforward, goal, final curvature, pending torque, earlier request and returned CAN by publication sequence per CamryCenteringFeedback, then wheel angle and motion. Equal target and sent values alone do not establish response. Report first second and full run, time beyond 10 and 20 cm, return to 5 cm, hold, crossing and rebound. Separate model fallback, estimate lag, clipping and wheel lag. Fix the measured cause and compare matched runs.
