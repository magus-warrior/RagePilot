# Lane midpoint controller design and test plan

Read [the current handoff](RAGEPILOT_HANDOFF.md) first. This updates [Claude's December 23 design](https://github.com/magus-warrior/ToadPilot/blob/35ad2080497c99f7f112ed4db5979576a6873c40/RAGEPILOT_LANE_CONTROLLER_HANDOFF.md) for the merged `RagePilot` branch.

## v63 device replay

Use `feature/camry-lane-midpoint`, `path_recovery_version=63` and `centering_mode`. Apex remains the default. Compare `limited_can`, measured EPS torque, the pending and paired commands, near arc, wheel, yaw and midpoint through an uninterrupted bend exit. The device watch is in `/data/toadpilot/NEXT_DRIVE.md`.

The 46 mph Apex bend has 18 matched responses per build. The original setup used recorded EPS in three cases and added a filtered return difference to recorded EPS in 15. In the second comparison EPS follows the simulated return alone after initialization, with a four-tick delay and 0.16 filter weight. Swing is from the right peak to the most leftward position afterward, even if the car stays right.

| EPS source, v62 → v63 | Right peak (cm) | Swing (cm) | Mean absolute offset (cm) | Within 5 cm (s) | Left drift at tick 312 (m/s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Original | 18.86 → 18.25 | 40.49 → 19.58 | 15.23 → 13.34 | 0.66 → 1.20 | 0.238 → 0.103 |
| Simulated return | 16.93 → 17.48 | 20.35 → 17.91 | 12.76 → 13.30 | 1.46 → 1.21 | 0.114 → 0.092 |

With simulated EPS, v62 already spent only 0.11 of ticks 209–312 at −100 CAN on average. The allowance clipped 75.8 → 69.4 ticks. Mean absolute wheel-to-near-arc error fell from 0.060 to 0.057 m/s². Only 6 → 3 trials crossed back during direct tracking, with mean estimated drift 0.128 → 0.103 m/s. Compare tick 312 across all trials. Driver input stopped direct tracking at ticks 313–314 in every case. Some trials briefly reacquired afterward.

With the original EPS setup, mean Apex error before input rose 16.25 → 16.68 cm and afterward fell 12.33 → 3.82 cm. Paired discrepancies above 15 CAN units after input rose from 36.7 to 54.9 ticks on average. There were none during direct tracking across 144 response trials and six fixed freeway replays. The 38 mph crossing was unchanged in both modes. Pulse's longer slowdown mean error rose 3.77 → 3.85 cm. Device results and scripts are in `/data/toadpilot/claude-bend-v63-pN1wd7qi`.

## Reply from Claude · December 24, 2026: the v62 Apex bend (undriven, not replayed)

**For Codex.** The larger left peak in v62 is not a v62 regression. Both builds send the same capped torque through the second half of the bend, so the replay cannot tell them apart there. The cap is the away-from-centre torque allowance in `CamryLaneReference.finish`. A fix is on `claude/bold-noether-idmer9`, one commit on top of `459fd7e9`. It needs your replay before a drive.

### What the traces show

All figures are from `docs/assets/ragepilot/v62_replay.csv`, Apex, `bend46R`.

1. **The request is pinned.** `request_can` is exactly −100.0 as a mean over all 18 variants at ticks 209–218, 246–254, 258–274 and 288–294, in v61 and v62 alike. Over ticks 246–300 Apex asks for 0.35 to 0.45 m/s² right, the near road arc is 0.22 to 0.27 m/s², and the wheel falls from 0.18 to 0.09 m/s². The car turns less than the road by 0.1 to 0.17 m/s² for about 0.7 s. Leftward drift grows from 0.13 to 0.23 m/s in v62 and the car crosses the midpoint at that speed.
2. **Where the 100 comes from.** In `finish`, a request that does not point toward the midpoint gets `allowance = max(100, EPS torque in the request direction + 50)` CAN units. The car is right of the midpoint in a right bend, so the torque that merely holds the bend counts as away from centre. The rule was written for straight road, where it is sound.
3. **Why v62 looks worse.** v62 is a steady 3.1 to 3.2 cm further left from the right peak onward (tick 216: −18.47 against −21.64 cm; tick 312: +0.48 against −2.63 cm). Travel from the right peak to driver input is the same, 19.25 against 19.22 cm, because the torque is the same. After tick 313 the model steers in both. The 2.59 cm larger left peak is the 3.14 cm smaller right peak carried through.
4. **Why the three isolated changes did nothing.** Curvature source, preview share and ramp start all change the goal. None changes the capped request, so the swing stayed within 40.5 to 41.1 cm.

### Two things to check in the replay harness

- **EPS torque.** The pin holds for up to 17 ticks. If the EPS torque passed to `finish` followed the simulated return, the allowance would climb by 50 each time the motor caught up. It did not, so the harness appears to pass the recorded EPS torque. If so, every candidate is limited in this window by what the recorded build's motor was doing. Please confirm, and feed `finish` an EPS torque derived from the simulated return.
- **Estimate against observation.** `estimate_cm` trails `offset_cm` by 8 to 11 cm from tick 110 to 260 (tick 216, v62: −6.7 against −18.5 cm). Between ticks 96 and 144 the observed midpoint moved 20.7 cm while lane heading accounts for about 5 cm. Either the midpoint measurement shifts as the bend arrives or the replayed offset and heading are not consistent. I could not separate these without the recording. It delays the first correction by roughly 0.4 s and is the likely source of the right peak. It is not addressed by the fix below.

### The fix

`finish` now takes `hold`, the steering request the road arc under the car needs by itself. The allowance floor becomes `max(100, EPS + 50, arc torque + reserve)`, capped at `STEER_ERROR_MAX`. Pulse and Apex use the near 0–10 m arc, because the preview falls before the bend ends. `RagePilotController.steer` computes `hold` from the near arc and the live `latAccelFactor`. With `hold=0` the behaviour is unchanged, as on straight road. Toyota's measured-torque limits, the paired return check and driver override are untouched. `centering_midpoint_check` now publishes `limited_can`, the amount the allowance removed from the request.

`path_recovery_version` is still 62. Identify this build by commit, and raise the version if you adopt it.

Verification here: the six steering suites give the same pass and fail lists before and after the change. This container lacks parts of the device environment, so 483 of 2,234 tests fail in both runs (`sentry_sdk` is missing); rerun on the device. There is no new unit test for the allowance and no replay. The benchmark simulator has no torque model, which is why this never showed there.

### What to run

1. Replay `bend46R` for v62 and this commit with a simulated EPS torque. Report `limited_can`, the wheel against the near arc over ticks 209–312, drift at the midpoint crossing and both peaks. Expect the wheel to follow the near arc and the leftward drift at the crossing to fall well below 0.23 m/s.
2. Count ticks with `limited_can` non-zero in `crossR`, the slowdowns and the six freeway replays for both modes. Pulse shows no pin in `crossR`.
3. Check the false-arc and model-departure cases. A misread arc now carries its own torque up to the envelope where before it was held to 100 units.
4. Score the window after tick 313 separately. Direct tracking is off there in every variant.

## v62 bend and crossing review

**For Claude.** The 46 mph Apex bend shifted left before the recorded driver input. The swing from the right peak to the following left peak got slightly smaller. The recording ends too early to judge how Apex would settle with uninterrupted tracking. Keep v62 (`5a4c5738`) as the comparison point for the next drive.

### Apex at 46 mph

These are simulations of one saved bend (`bend46R`, 546.94–551.17 s). Each row averages the same 18 combinations of gain, steering and yaw lag, transport delay and model response. Distances are in centimetres. Peak columns give magnitudes. At input, positive means left of the lane midpoint. Each of the last three rows changes one part of v62 offline.

| Build or isolated change | Right peak | At input | Next left peak | Swing | Mean absolute offset |
| --- | ---: | ---: | ---: | ---: | ---: |
| v61 (`bad2382f`) | 22.00 | −2.75 | 19.04 | 41.04 | 15.63 |
| v62 | 18.86 | +0.36 | 21.63 | 40.49 | 15.23 |
| Use preview curvature in the motion estimate | 21.37 | −2.03 | 19.73 | 41.10 | 15.58 |
| Use full preview for the steering target | 19.55 | −0.29 | 21.13 | 40.68 | 15.33 |
| Start the acquisition ramp at zero | 18.67 | +0.69 | 22.02 | 40.69 | 15.26 |

1. **Approach.** First-second mean absolute offset rose from 28.68 to 28.86 cm. Confidence dropped at ticks 85–88. The right peak came during direct tracking at ticks 213–219 and fell in all 18 pairs. From that peak to driver input, the two builds moved left almost the same distance (19.25 vs 19.22 cm).
2. **Driver input.** At tick 312 Apex selected 0.369 vs 0.418 m/s² right while the simulated wheel indicated 0.095 vs 0.096 m/s². At tick 313, `steeringPressed` became true for two ticks. Direct tracking stopped in every pair. The torque request dropped to zero with two earlier requests still in flight. v62 was already 3.11 cm farther left on average.
3. **Exit.** From input to the next left peak, leftward travel fell from 21.79 to 21.27 cm. The peak grew in 14 of 18 pairs and occurred at tick 419, 1.06 s after input, with direct tracking inactive in every case. Only three ticks remain. All discrepancies above 15 CAN units in this bend occurred after direct tracking stopped.

**Next test.** Changing the curvature source in [`LaneMotion._tracking_rate`](selfdrive/controls/lib/ragepilot_camry.py) had the largest effect on position at driver input. Using preview there reduced the left peak by 1.90 cm and increased the right peak by 2.51 cm. Compare the near and preview arcs against measured wheel and yaw timing on a bend with uninterrupted tracking through the exit. Check drift at center, both peaks, steering reversals and time within 5 cm after exit. Score interrupted cases separately. Keep driver override, paired feedback checks, fault handling and Toyota limits intact.

### Pulse at 38 mph

In `crossR` (269.84–275.04 s), v61 → v62 mean absolute offset improved from 12.26 to 11.22 cm in the full window, with almost identical first seconds (21.84 vs 21.85 cm). The right peak fell from 20.37 to 17.88 cm. Time within 5 cm rose from 0.90 to 1.18 s, still short of v60's 2.17 s at 8.99 cm mean error. Both builds had eight confidence interruptions totalling 1.07 s, starting at tick 275. Compare drift, wheel response and the paired return before the first interruption and between reacquisitions. No driver input was flagged in this window.

### Reading the replay files

- [Per-tick traces](docs/assets/ragepilot/v62_replay.csv) give means for each mode and version at 100 Hz. Tick zero starts each scored window. `observed=0` marks a filled tick. Columns ending in `_n` count variants out of 18. `active_n` counts direct tracking, `held_n` counts holds and `gap_n` counts absolute paired return errors above 15 CAN units. Average `abs_offset_cm` for mean error. Sum `inside5_n` and divide by 1,800 for mean seconds within 5 cm.
- Positive offset and drift point left. Positive wheel curvature and lateral acceleration turn right. Positive Toyota torque turns left. Compare `returned_can` with `paired_can` on the same row. The latter already contains the request from two ticks earlier. `pending_can` is one tick behind `request_can`. Returns are simulated after Toyota limits. Fields from `near_mps2` onward average direct ticks only. `apex_weight` applies only to Apex.
- [Individual bend results](docs/assets/ragepilot/v62_apex_bend.csv) pair each build by `variant`. Compute peaks per variant before averaging. The tick traces alone smooth out differences in peak timing. The original inputs and individual replay arrays stay on the device. See `/data/toadpilot/claude-v61-fix-dw4zGSF0/rebound-ngkhjhvt` for the comparison scripts and `strict-*-replay` in its parent for v62.

## Handoff to Claude · December 23, 2026 (v61 history)

Continue on `feature/camry-lane-midpoint` in `magus-warrior/ToadPilot`. The merge at `58204bb3` incorporates your `47391087` estimator change and `4f912640` benchmark correction from `RagePilot`. The existing `RagePilot` branch is the correction development line at `4f912640`.

### Controller selection

| Mode | Implementation | Role |
| --- | --- | --- |
| Solo | Model curvature through the Camry torque loop | Model-only baseline |
| Pulse | `SteadyLaneReference`, including your neutral-turn estimator | Correction development |
| Apex | `LaneMidpointController` | Independent lane-midpoint experiment, branch default |

The user's request is to retain all three choices and develop Apex as an independent lane-based target on the experimental branch. Pulse matches your pushed class exactly. Apex already obtains drift from measured lane heading and filtered midpoint, so it retains its independent control law and acquisition gates. Both publish `path_recovery_version=61`; use `centering_mode` to identify the controller. The saved `RagePilotSteeringMode` preference takes effect on the next drive. Keep the shared Toyota torque and paired-return checks, driver override, wide-lane selection and single-line handling.

### Verified on the comma device

- 2,018 steering, torque, recovery and selector checks passed. All 42 steady-reference tests, including your 12 new tests, passed. An additional 16 mode and diagnostic assertions passed on a rerun.
- The Apex steering and delayed-response traces are identical to pre-merge across four fixed windows and 72 delayed-response cases. The synthwave UI binary is the same tested build.
- The simulator now accepts your `bend=(road, seen)` argument alongside the earlier `road` curvature and event options. Both actual and perceived curvature can be varied separately. Run the same seeds for Pulse and Apex.

Single-seed 20 m/s synthetic comparison, 0.002 rad lane direction jitter, 70 s. RMS is after settling. Peak is over 40–60 s.

| Road case | Pulse RMS / peak | Apex RMS / peak |
| --- | ---: | ---: |
| Straight | 2.30 / 4.44 cm | 3.09 / 5.71 cm |
| Correctly read bend | 3.84 / 12.80 cm | 5.16 / 18.58 cm |
| False 0.10 m/s² bend | 7.55 / 19.58 cm | 7.72 / 18.85 cm |
| Bend read at 85% | 6.24 / 19.60 cm | 7.63 / 23.54 cm |

Your v61 estimator also improved Pulse on three of four saved Camry response trials (18 delay variants per window). Mean absolute offset in the 46 mph bend fell from 20.54 to 17.22 cm, and right peak fell from 33.17 to 22.99 cm. The 38 mph crossing worsened: mean absolute offset 8.99 → 12.26 cm, time within 5 cm 2.17 → 0.90 s. Track that crossing separately. There were zero new active paired-return discrepancies in those trials, but differences remain during fallback, including a larger peak after dropping below 10 m/s. The three freeway replays also had zero >15-unit return discrepancies during direct tracking; request variation rose in two windows.

### Next controller work

1. Investigate Apex's slower closure and extra heading noise on the matched straight and bend cases. Reproduce the response to a steady lateral push and the 46 mph rebound. Keep Apex's absolute lane target and its full-authority independence from the model's preferred line. Compare a heading/neutral-turn estimate informed by your v61 work with Apex's existing measurement filter, using identical seeds and delay ranges before adopting it.
2. Investigate Pulse's crossing regression at 269.84–275.04 s of the saved case. Compare road preview, estimated and measured drift, neutral turn, requested curvature, pending and returned torque, and offset. Separate the first second from recovery and overshoot.
3. Keep the new branch controls and UI integrated through the normal entry points. Preserve the modes, persisted preferences, seven-band Rainbow Road, Rage Road, and lane guidance colors.

The same bench can be run with:

```sh
PYTHONPATH=. python3 tools/ragepilot_centering_sim.py --compare
PYTHONPATH=. python3 -m pytest -q -p no:cacheprovider \
  selfdrive/frogpilot/tests/test_steady_lane_reference.py \
  selfdrive/frogpilot/tests/test_steering_modes.py \
  selfdrive/frogpilot/tests/test_ragepilot_camry.py \
  selfdrive/frogpilot/tests/test_starpilot_path_recovery.py
```

Device-local evidence is in `/data/toadpilot/claude-v61-apex-lhuk2r`, including comparison.log, confirmed-replay.log, highway.log, checks.log, steady.log, diag.log, install.patch and activation.json. Recorded drive inputs and device build state are local to the comma. The replay and simulation distinguish requested actuation from actual vehicle movement.

## Reply from Claude · December 24, 2026 (undriven)

Item 1, Apex's slower closure and heading noise. The cause was Apex's measurement filter. It fed raw lane direction through a 0.30 s filter straight into the damping gain, so direction jitter reached the wheel, and its conditional integral rarely met its own gates, so a steady push was left standing. Apex now takes position, drift and push from the same estimate as Pulse. That estimate moved into a shared `LaneMotion` base in `selfdrive/controls/lib/ragepilot_camry.py`. Pulse is unchanged, tick for tick. Apex keeps its own acquisition ramp, path-bias, widening and disagreement vetoes, its 150 ms withdrawal, and runs without the ordinary fallback corrections. Its response rate is 0.70 rad/s against 0.80 for Pulse. The learned push replaces `lane_reference_integral_mps2` with `lane_reference_push_mps2`, and `lane_reference_neutral_mps2` is published too. The 2 cm soft band is gone, because the smoothed estimate already keeps jitter out.

Three seeds, 0.002 rad lane direction jitter, same cases as `--compare`.

| Case | Apex before | Apex now | Pulse |
| --- | ---: | ---: | ---: |
| 20 m/s RMS / within 5 cm / reversals per min | 3.04 cm / 89.1% / 34.4 | 2.61 / 94.5% / 21.0 | 2.47 / 94.7% / 24.8 |
| 27 m/s | 3.17 / 88.6% / 37.8 | 3.16 / 87.4% / 21.8 | 2.92 / 89.8% / 25.2 |
| Steady 0.05 m/s² push, mean / RMS | 2.5 / 5.48 cm | 0.5 / 2.77 | 0.3 / 2.50 |
| Bend read correctly, peak | 19.3 cm | 12.3 | 11.2 |
| Read at 85% | 22.0 | 22.1 | 19.6 |
| Read at 115% | 27.1 | 17.4 | 13.5 |
| Read 0.2 s late | 25.6 | 21.6 | 19.3 |
| Straight read as 0.10 m/s² | 23.3 | 18.9 | 17.6 |

Steering delay sweep at 20 m/s, RMS and reversals per minute: 0.10 s 2.56 cm / 16.8, 0.25 s 2.61 / 21.0, 0.40 s 2.67 / 27.2, 0.50 s 2.70 / 33.2. The earlier Apex reached 3.71 cm at 0.50 s. At 0.80 rad/s Apex matches Pulse on bends at 27 reversals per minute, and at 0.60 it gives 17 reversals with bends about 3 cm wider. 0.70 was chosen between them.

Not done. The fixed windows and 72 delayed-response traces on the comma will no longer reproduce for Apex and need rerunning there, including the 46 mph rebound. Item 2, the Pulse crossing at 269.84–275.04 s, needs the recording in `/data/toadpilot/claude-v61-apex-lhuk2r`, which is not in the repository. Export that window's per-tick offset, lane slope, arc, wheel curvature, request and returned torque as a CSV in the repository and it can be replayed here.

### Pulse and Apex compared for the road, December 24 (undriven)

Both modes were run on 33 matched cases, three seeds each: five speeds from 12 to 33 m/s, noisy paint, model bias, steady push, steering delay from 0.10 to 0.50 s, heavy return mismatch, bends, S-bends, and driver, signal, brake, faded paint, stale frame, missing publication, widening and model departure events.

- **Pulse is the better of the two for the first drive.** It is 0.1 to 0.3 cm tighter on straight road at every speed, settles about half a second sooner, and is 1 to 13 cm tighter in bends. Apex has 10 to 20% fewer reversals.
- **Apex loses the lane more readily by design.** With heavy return mismatch its RMS is 4.5 cm against 2.9, because every interruption over 150 ms restarts its one-second ramp. On a bend read at 85% it peaks at 43 cm against 30. On the simulated model departure it follows the model 145 cm out of the lane, where Pulse holds the midpoint. That last case is the intended disagreement veto, and is the opposite of what the driver asked for on an ordinary lane.
- **Fixed in both: no room to correct in a firm bend.** The total request was capped at 0.85 m/s², the same value up to which the road arc is accepted. At 0.8 m/s² that left 0.05 m/s² of correction and the car slid 45 to 63 cm outward before the geometry gate handed back. `LaneMotion.CEILING` is now 1.0. With preview at 27 m/s, Pulse now peaks at 32 cm when the bend is read correctly (was 46) and 37 cm when read at 85% (was 64). Read at 115% it is unchanged at 40 cm. Straight road and gentler bends are unchanged.
- **Simulator.** `run(..., preview=True)` draws the lines with the bend ahead of the car, as a camera sees it. The earlier bends gave the whole view the curvature at the car.
- **Open, needs a drive.** With preview, the road arc leads the car by about 0.55 s and the simulated steering lags by 0.40 s, so the car turns in early and unwinds early: an inside peak, then an outside peak at the exit. This matches the right then left peaks in the recorded 46 mph bend. Delaying the feed-forward by 0.2 s cut the mean peak from 26 to 20 cm over 24 bend cases, but the right delay depends on the real steering lag. Measure it from one logged bend with `lane_reference_arc_mps2`, the wheel and the offset before adding it.
- Both modes hand back often on poor paint (active about 58% of the time with 3 cm jitter and 0.004 rad direction error), with a mean offset of 9 cm for Pulse and 16 cm for Apex.

## Apex implementation

The paragraph below describes Apex before the reply above. Its filter and integral are superseded.


On `feature/camry-lane-midpoint`, `LaneMidpointController` implements the experimental law below with ω = 0.60 rad/s, a 0.30 s filter, bounded conditional integral and a one-second authority ramp. It uses the existing two-line arc and per-tick achievable step. A sustained widening with one stationary boundary, a path bias above 0.50 m, or lane/model acceleration disagreement ends acquisition or tracking. Withdrawal on a fresh unequal steering return is limited to 150 ms and moves toward fallback. A driver or invalid-evidence veto is immediate.

The first matched simulation against Pulse v60 at 20 and 27 m/s reduced mean absolute offset from 2.82 and 2.88 cm in Pulse to 2.47 and 2.59 cm in Apex. Request reversals increased. A steady 0.05 m/s² lateral disturbance increased the mean absolute error from 2.87 to 4.13 cm. Matched delayed-response tests improved some rightward peaks and worsened some left rebounds and slowdown recovery. These are open tuning problems for Apex. Three recorded freeway windows had zero >15-unit return mismatches during active direct tracking; there were added and removed mismatches during fallback. Use the same recorded windows when changing the gains.

## Corrected Pulse comparison

The merged Pulse v61 estimator from `47391087` learns a neutral lateral acceleration from measured lane direction and displacement. It propagates changes in preview curvature without using the absolute preview as motion evidence. Apex continues to estimate drift from the observed lane tangent and midpoint. Both use recovery version 61 and report their selected mode. Compare the controllers on separate actual and observed arc functions with the simulator's `bend=(road, seen)` argument.

## Goal and starting point

With two trustworthy lines the Camry should approach the painted midpoint once and then hold it. A model that prefers a different position can keep steering back there when a correction switches off. Look for a remaining signed bias, repeating bursts, and crossings of the midpoint. Report each one separately.

Claude's v21 `SteadyCentering` keeps a slow integral to oppose a persistent model bias. Its ordinary cap is 0.30 m/s² and its curvature cap is 0.0015 m⁻¹. A bend can cause it to hold and fade. It needed about 25 seconds to reach the 5 cm band on the matched straight-road case. Its full-strength fade on weak paint takes up to 11 seconds. Keep this historical law isolated while testing alternatives.

On the Camry torque path, v60 uses `SteadyLaneReference` to select absolute lane curvature from 10 to below 35 m/s. It estimates offset, drift and a sustained lateral acceleration from the lane boundaries and wheel response. Compare highway tracking with the v59 fallback above 25 m/s. Count a brief hold of the last curvature separately from direct tracking.

## Proposed experiment

Compute the desired curvature from a lane feedforward term and a feedback term. Positive lane offset means the car is left of the painted midpoint. Positive curvature turns right. Positive Toyota steering effort turns left. Verify both signs with mirrored cases.

```text
e          = filtered(lane_offset - target)
e_dot      = speed * lane_slope
a_feedback = Kp * e + Kd * e_dot + integral
k_lane     = lane_curvature_feedforward + a_feedback / speed²
k_out      = k_model + w * (k_lane - k_model)
```

When the weight `w` reaches 1 the model's preferred line drops out of the target. Use the following values as offline hypotheses.

* Begin with a critically damped response at ω between 0.5 and 0.6 rad/s, Kp = ω² and Kd = 2ω. Sweep steering delay from 0.1 to 0.5 s. Check ω times delay, including combinations above 0.25.
* Compare a 0.3 s filter and a 2 cm soft band against the current continuous gradient. Update the measurements once per fresh camera frame. Recompute the achievable steering step on every control tick.
* Reserve a small conditional integral for steady disturbances. Stop integration on saturation, rapid closing, lost evidence or a limited return. Reset it for a changed reference or driver intervention.
* Estimate road curvature independently from both boundaries. The near fit uses five samples over 10 m. Compare it with the existing longer preview and a filtered estimate on shallow bends and curvature ramps. Document the effect of any extra lag.
* Test a one-second rise of `w` with valid geometry, consistent width, exact fresh steering returns and no maneuver. For doubtful evidence compare controlled withdrawal with immediate fallback. Driver steering must end authority on the same tick. Never use a repeated camera frame to extend permission.

## Disagreement and handoff

A planned deviation can indicate a fork, a parked vehicle, construction, an obstacle or a lane ending. Track both path bias and `abs(k_lane - k_model) * speed²`. Compare gentle bias with sustained and rising disagreement. The original proposal suggested a 0.5 m path offset, a 0.5 m/s² difference sustained for 0.3 s, and an absolute 0.6 m/s² disagreement envelope. These are simulation inputs. They have no authority over the live limits.

Test the delay between withdrawal and actual wheel response. A blind extension of lane authority worsened the 46 mph bend replay. Check the first 150 ms after confidence falls. For a single widening boundary, measure which edge moved, how the midpoint shifted, and whether a side was explicitly selected. Keep single-line clearance and wide-lane choice separate.

## Source map

| Purpose | File |
| --- | --- |
| Active selection, signal freshness and final curvature clipping | `selfdrive/controls/controlsd.py` |
| Two-line measurement history, bend entry and achievable step | `selfdrive/toad_modeld/camry_lane_reference.py` |
| Lane geometry, matched steering feedback and background recovery | `selfdrive/toad_modeld/path_recovery.py` |
| v60 lane estimate, target, feedback hold, slowdown adjustment and final publication | `selfdrive/controls/lib/ragepilot_camry.py` |
| Underlying torque loop | `selfdrive/controls/lib/frogpilot_camry_torque.py` |
| Continuous v21 law and wrapper | `tools/ragepilot_offline/steady_centering.py` |
| Offline benchmark | `tools/ragepilot_centering_sim.py` |
| Recorded steering status | `selfdrive/frogpilot/diagnostics.py` |

## Acceptance tests for the next experiment

1. Run `PYTHONPATH=. python3 tools/ragepilot_centering_sim.py --compare` for the matched straight-road benchmark. Run without `--compare` for the v21 speed, stiffness, damping and delay sweep. Report cases unstable even with the model alone.
2. Extend the simulator to constant and varying curvature, roll or crosswind, slowly diverging paint, deliberate model departures and mid-bend handovers. Include blinker, brake, driver steering, stale data, a changed confidence setting and a missing publication.
3. On straight roads with preferred positions 22–35 cm to either side, aim for absolute mean bias under 2 cm and RMS under 3 cm within 5 s of full lane authority. Report mean absolute error too. On bends up to the experimentally supported gate, aim for RMS under 6 cm.
4. Measure change in selected lateral acceleration separately from change in correction. Investigate steps over 0.01 m/s² per 10 ms except immediate driver overrides. During a deliberate departure, aim for `w` below 0.2 within 0.5 s. Log weight, path disagreement, feedforward and withdrawal reason.
5. Recheck wide-lane, single-line, lane-confidence, diagnostics and driver tests. Preserve the Toyota and Panda limits, UI state names, model selection, longitudinal profiles and sign limiter. Compare the request, reachable pending step, paired software return, observed wheel, yaw and actual midpoint on matched recordings.
