# RAGE PILOT development handoff

Updated December 23, 2026 for the Camry TSS2 Hybrid.

**For the next Camry drive, use `feature/camry-lane-midpoint` in `magus-warrior/ToadPilot`.** The `RagePilot` branch remains the separate Pulse development line. The branch named `ToadPilot` is retired. The repository name, parameter names and device paths still use ToadPilot. Check the branch explicitly on a new clone.

## v63 bend torque allowance

Pulse and Apex now allow torque to follow the near road arc when already inside a bend (`e28cfead`). The measured Toyota limit and step checks still apply. Check `centering_midpoint_check.limited_can` for signed clipping by the allowance before step limiting. See the [matched replays and feedback sensitivity](RAGEPILOT_LANE_CONTROLLER_HANDOFF.md#v63-device-replay). The change is undriven.

## v62 drive candidate · December 23, 2026

The device follow-up to Claude's `bad2382f` keeps the shared motion estimator and both mode selections. The near 0–10 m lane curvature now drives the change in the neutral-turn estimate. The steering feed-forward interpolates 65% toward the longer preview. A confirmed shallow closing approach gives wheel motion extra weight when both the midpoint displacement and lane heading agree. Apex resumes acquisition from the previous reachable request after an exact return. The shared total-request ceiling introduced by Claude is used consistently in the step calculation. The simulator's model path follows the road arc as it approaches its preferred line.

Mean absolute offset in centimetres, comparing Claude's v61 (`bad2382f`) with v62 (`5a4c5738`). Each row uses 18 matched simulated responses to one recording. The full comparison supersedes the initial six Apex trials.

| Saved window | Apex v61 → v62 | Pulse v61 → v62 |
| --- | ---: | ---: |
| 38 mph crossing | 10.95 → 10.24 | 12.26 → 11.22 |
| 46 mph bend | 15.63 → 15.23 | 17.22 → 15.56 |
| Short slowdown | 11.09 → 10.38 | 9.23 → 8.38 |
| Longer slowdown | 7.80 → 5.27 | 5.81 → 3.77 |

**Apex bend.** The right peak fell from 22.00 to 18.86 cm. The following left peak grew from 19.04 to 21.63 cm. By the first recorded driver input, v62 was already 3.11 cm farther left. Direct lane tracking ended then, 1.06 s before the left peak. The total swing between peaks fell from 41.04 to 40.49 cm. A bend with continuous tracking through the exit is still needed to measure settling. See the [Claude handoff and replay data](RAGEPILOT_LANE_CONTROLLER_HANDOFF.md#v62-bend-and-crossing-review).

Pulse's right and subsequent left peaks fell from 22.99/28.59 to 20.53/21.23 cm in the same bend. Neither mode had a paired return discrepancy above 15 CAN units during direct tracking in the 144 v62 response trials and six fixed freeway replays. Differences persist during fallback, including after gas and below 10 m/s.

For the same synthetic 27 m/s firm bend with a 0.40 s steering delay, Apex's peak fell from 25.71 to 12.60 cm and the 85%-read case from 42.99 to 30.54 cm. With heavy feedback mismatch, RMS fell from 5.03 to 4.88 cm, and direct tracking stayed at 66.5%. Apex still withdraws on the deliberate model-departure event. The mirror tests and false-arc tests passed. These are replay and simulator results. The 38 mph crossing remains worse than Pulse v60's 8.99 cm mean error.

On the next drive verify `path_recovery_version=63`, `centering_mode`, and the manager revision. Record the raw preview (`lane_reference_arc_mps2`), near arc (`lane_reference_near_mps2`), actual feed-forward (`lane_reference_feedforward_mps2`), learned neutral, push, estimated and observed midpoint, heading, final curvature, pending and paired returned effort and measured wheel. Capture a clear two-line straight, firm bend, crossing and slowdown. Mark any wheel reversal, drift while the lane reference is active, loss of paint, and the handoff below 10 m/s. The v62 device evidence, rollback, and worktree archive are in `/data/toadpilot/claude-v61-fix-dw4zGSF0`.

## Experimental branch

The branch `feature/camry-lane-midpoint` starts at RagePilot v60 (`7f50bb3f`) and incorporates the corrected v61 estimator (`4f912640`). Open RAGE PILOT → Steering to select a mode for the next drive:

- **Solo** uses the model's curvature through the existing Camry torque loop.
- **Pulse** uses the v62 shared motion estimate and the Pulse fallback corrections.
- **Apex** is the branch default. It uses the two-line road arc, filtered midpoint and heading to select the lane target, with a gradual acquisition from the prior request and disagreement checks. It shares the existing Camry feedback checks, steering limits, single-line return and wide-lane selection.

The preference is persistent. Pulse publishes `centering_mode=pulse` and the shared `path_recovery_version=63`. Apex publishes `centering_mode=apex`, `path_recovery_version=63`, `lane_reference_weight` and the lane target, estimate, drift, push, neutral turn and disagreement. Use these fields with the returned command and measured offset. The direct two-line operating range is 10 to below 35 m/s. Apex and Pulse share one motion estimate from measured lane midpoint and heading. They differ in response rate, acquisition, vetoes and fallback corrections, and share the recovery version. See the [controller experiment](RAGEPILOT_LANE_CONTROLLER_HANDOFF.md).

Theme now offers Classic, Rainbow Road and Rage Road. The last two draw animated vector overlays in the projected path. Normal lane lines are green, the trusted single line is blue, and active split or wide-lane cues are yellow.

## What the driver wants

On a trustworthy marked lane, steer toward the painted midpoint, ease the correction as the car approaches it and stay there. Combine closely spaced corrections into one revised request. Unwind early enough to avoid a second swing. Preserve driver override, the selected wide-lane side, one-line clearance, the FrogPilot profiles and StarPilot recovery. Measure the car's offset from both boundaries and the steering wheel movement separately from the software request and return.

## What was merged

The common base was `727c1775`. The device history through `12206167` added 71 commits including direct lane tracking, v58 bend acquisition and the replay tools. Claude's four commits through `35ad2080` started at v20 and added a continuous two-line trim, the synthetic benchmark, its tests and a [lane controller proposal](RAGEPILOT_LANE_CONTROLLER_HANDOFF.md). Both histories belong on this branch.

* **Selected before v60** was v59, `RagePilotController`, for the Camry's existing torque selection. It inherits the FrogPilot torque loop. The regular two-line target comes from `CamryLaneReference`. It uses the road arc, measured offset, lane heading and measured turn through the steering delay. It can own the target at 10 to below 25 m/s when the lane, driver, localization, junction and exact software return checks pass. The fallback stays available. The v58 bend-entry adjustment is enabled.
* **Available for replay** is Claude's v21 `SteadyCentering` and `SteadyPathRecovery` in `tools/ragepilot_offline/steady_centering.py`. They share the current geometry, wide-lane and single-line helpers. The live control loop never imports this module. Its version number identifies the other development line. It keeps a learned correction against model bias. The v21 maximum is 0.30 m/s² and its rate is 0.10 m/s³. At full output the signal, inactive and stale gates take 0.60 s to release. Weak paint can take 11 s. Driver steering clears it on the same update. The older quarter-second example started at a lower output.
* **Still open** are the remaining wheel reversals, ordinary highway drift, and validation of bend entry against fresh measurements. The tests preserve the live confirmation and handoff checks alongside the continuous-law tests. The merge retains the current longitudinal, wide-lane, driver, fault, Toyota and Panda behavior.

## Pulse v61 lane estimate from measured displacement and heading (December 24, undriven)

Codex recommended rebuilding the motion estimate around measured lane displacement and current heading, with the road preview kept separate. The diagnosis held up. v60 predicted motion from the wheel's turn relative to the previewed arc, so a misread arc looked like sideways motion and was then stored as push. On a straight road read as a 0.10 m/s² bend for eight seconds, v60 reached 42 cm and averaged 16 cm off for the following 12 s.

`SteadyLaneReference` now works as follows. The hold, eligibility, speed range, gains on position and drift, and push limit are unchanged from v60.

* **Neutral turn.** A fourth state, `neutral`, is the wheel's lateral acceleration that holds the lane. Each camera frame's lane direction, compared with predicted drift, corrects both drift and `neutral`. Wheel turn relative to `neutral` predicts motion between frames. Read `lane_reference_neutral_mps2`.
* **Preview as feed-forward.** The previewed arc is still the base of the target. A change in the arc moves `neutral` by the same amount. Its absolute value never enters the estimate. Complete separation was tried and rejected: with no arc change passed through, a correctly read 0.6 m/s² bend put the car out of the lane in the benchmark.
* **Push follows the evidence.** Push moves 6% per frame toward `neutral` minus arc, in addition to the v60 position term. A preview error is cancelled in about a second.
* **Two correction rates.** Lane direction corrects at 0.4 rad/s while it agrees with the prediction and up to 1.5 rad/s once the smoothed disagreement passes 0.015 to 0.04 m/s. Above 20 m/s the thresholds and the slow rate scale with speed, since direction jitter in m/s grows with it. A fixed fast rate cut bend error equally but brought reversals to 64 per minute.

Benchmark, three seeds, lane direction error 0.002 rad per frame. The simulator now takes `bend=(road, seen)` for a real bend and the camera's reading of it.

| Case at 20 m/s unless stated | v59 | v60 | v61 |
| --- | ---: | ---: | ---: |
| Straight, RMS offset | 4.1 cm | 3.5 cm | 2.5 cm |
| Straight, within 5 cm | 79% | 85% | 95% |
| Straight, request reversals per minute | 149 | 23 | 25 |
| 27 m/s straight, RMS offset | 16.0 cm (fallback) | 3.6 cm | 2.9 cm |
| 27 m/s straight, reversals per minute | 23 | 24 | 25 |
| Largest offset, 0.4 m/s² bend read correctly | 13.6 cm | 15.2 cm | 11.2 cm |
| Largest offset, bend read at 85% | 16.1 cm | 28.6 cm | 19.6 cm |
| Largest offset, bend read at 115% | 16.2 cm | 31.1 cm | 13.5 cm |
| Largest offset, bend read 0.2 s late | 18.6 cm | 26.6 cm | 19.3 cm |
| Largest offset, straight road read as 0.10 m/s² | 12.5 cm | 42.1 cm | 17.6 cm |

Known limits. v59's stiffer gains still do slightly better on a misread bend in three of the five cases, at six times the reversals. The bends are eight second ramps with assumed reading errors, not recorded roads. There is no torque or rack model. A steady bias in the measured lane direction, such as camera yaw, is absorbed only through the slow position term. Bend entry and `_step` pacing from v58 still run on top and were not retuned. Expect `path_recovery_version=61`.

The merged branch was also checked on the earlier recorded Camry windows with 18 delayed-response variants each. Compared with Pulse v60, Pulse v61 reduced the 46 mph right peak from 33.17 to 22.99 cm and the subsequent left peak from 32.67 to 28.59 cm. Slowdown mean absolute error fell from 6.71 to 5.81 cm. The separate 38 mph crossing mean absolute error increased from 8.99 to 12.26 cm and time within 5 cm fell from 2.17 to 0.90 s. Three freeway windows had zero return mismatches above 15 units during direct tracking. The replay still shows additional mismatches outside direct tracking, including after gas and below 10 m/s. Apex reproduced its pre-merge fixed and delay traces across all 76 cases.

## v60 smoothed lane reference (December 23, superseded by v61)

`SteadyLaneReference` in `selfdrive/controls/lib/ragepilot_camry.py` now supplies the two-line target. It retains the two-line checks, bend entry, Toyota torque allowance and wheel-travel response. Its estimate replaces the v59 position and drift calculation.

* **Smoothed estimate.** v59 fed the median of the last three camera frames into gains near 1.9 s⁻² on position and 2.3 s⁻¹ on drift, tripling the gain between 2 and 5.5 cm. Lane jitter came out as steering. v60 predicts position and drift between frames from the wheel's measured turn relative to the road arc and lets each frame correct that by a small share. One fixed pair of gains follows, critically damped at 0.8 rad/s.
* **Learned push.** The same estimate carries a steady sideways acceleration, bounded at 0.15 m/s², and adds it to the target. v59 had no such term and settled about 6 cm off for a 0.05 m/s² push in the benchmark. The push is kept for 10 s across an interruption.
* **Hold through an unmatched return.** A mismatch can hold the previous curvature for up to 0.30 s after direct tracking. Each held tick requires a new, coherent steering return within the existing observation limit. Missing steering authority, a repeated or invalid return, excessive error or loss of lane eligibility cancels the hold immediately. Read `lane_reference_holding` separately from `lane_reference_active`.

The lane target is eligible from 10 to below 35 m/s. The slowdown adjustments keep their 25 m/s ceiling.

Benchmark with lane direction error added, three seeds, after 20 s. No torque or rack model.

| Case | Reference | Mean offset | RMS | Within 5 cm | Request reversals above 0.06 m/s² per minute |
| --- | --- | ---: | ---: | ---: | ---: |
| 20 m/s | v59 | 1.0 cm | 4.1 cm | 79% | 149 |
| 20 m/s | v60 | 0.6 cm | 3.5 cm | 85% | 23 |
| 27 m/s | v59 (model fallback) | 15.8 cm | 16.0 cm | 0% | 23 |
| 27 m/s | v60 | 0.6 cm | 3.6 cm | 84% | 24 |
| 20 m/s with 0.05 m/s² push | v59 | 6.0 cm | 7.3 cm | 40% | 152 |
| 20 m/s with 0.05 m/s² push | v60 | 1.1 cm | 3.5 cm | 85% | 23 |

v60 takes about 5 s to come inside 5 cm from 32 cm out. v59 took about 4 s. The jitter, wander and mismatch rates in the benchmark are assumptions. Check them against a recording: the first thing to read from a v60 drive is `lane_reference_holding`, `lane_reference_push_mps2`, `lane_reference_estimate_m` against `left_m`, and wheel reversals in direct lane time.

Known limits. The estimate trusts the road arc from `_preview`; an arc error on a bend acts as a push and is learned within 10 to 15 s, which is slow for a short bend. The benchmark has no bends. The bend-entry reduction and `_step` pacing from v58 still run on top of the new goal and were not retuned.

## Earlier slowdown comparison of v58 and v59

Read `selfdrive/controls/lib/ragepilot_camry.py` and its call from `selfdrive/controls/controlsd.py`. The wheel-travel adjustment needs 200 ms of continuous feedback. In a nearly straight lane as the car slows, it reacts to rapid wheel travel over 50 ms. The onset ramps from 0.65° to 0.75°. It fades near a speed or geometry handoff. At small offsets, align nearby camera measurements to the same time and use recent achievable increases to revise one same-direction step. Pass releases through immediately. Recheck both the pending command and the return from the correct earlier publication. Keep the steering limit and driver gates intact.

The following are means over 18 response assumptions applied to each recorded slowdown. The response model adds changes to recorded disturbances. The same disturbances can produce wheel reversals even with a flat simulated command.

| Measure | Short v58 | Short v59 | Longer v58 | Longer v59 |
| --- | ---: | ---: | ---: | ---: |
| Sum of absolute changes in returned effort, CAN units | 1,802 | 1,160 | 5,466 | 5,204 |
| Wheel range, degrees | 7.45 | 6.18 | 5.79 | 5.67 |
| Wheel reversals of at least 0.5° | 3 | 3 | 6 | 5.39 |
| Mean absolute offset, cm | 1.76 | 1.80 | 2.71 | 2.68 |
| Time within 5 cm, seconds | 1.08 | 1.08 | 3.32 | 3.36 |

The clearest gain is a smaller command swing. The short case still has three reversals and essentially unchanged centering. In the original short event the wheel kept moving right another 2.46° in 61 ms after the software return had changed back to left. Check the measured angle, the second angle where present, driver torque, EPS, lane heading and yaw against the two earlier command publications.

Fixed-input replay covered 206 overlapping windows, 164,692 control ticks including 158,773 recorded ticks. The integer software return changed in two windows. Direct lane time was unchanged. There were 10,298 shared ticks with a paired target-to-return difference above 15 units and zero new ones. In the delayed simulations, count handoffs separately. Eight new mismatches appeared after gas and one below 10 m/s across the two slowdowns, with 15 removed. None began during direct centering. A narrower deceleration trigger caused a much worse low-speed transition and was discarded.

## Highway drift and the next comparison

At 25 to below 35 m/s, compare v60 direct tracking with the v59 fallback. Trace held curvature and fallback separately. In an older v41 highway recording, clear two-line samples averaged 11.8 cm absolute offset with a left bias. Many correction runs ended on limited feedback or waiting for path bias. Replaying three fixed highway sections with v21 held its trim longer and also produced more paired steering discrepancies. Keep eligibility distinct from successful delivery.

Run the v21, v59 and current comparison, including the bend cases, with lane direction noise from the device checkout.

```sh
PYTHONPATH=. python3 tools/ragepilot_centering_sim.py --compare
```

In the earlier comparison without lane direction noise, the simulated model preferred a line 22 cm left of center. After 20 s of settling, three seeds averaged the following results. The comparison uses artificial paired publications and a delayed curvature response. It does not run the Camry torque controller.

| Speed | v59 mean absolute error | v21 mean absolute error | v59 time within 5 cm | v21 time within 5 cm |
| --- | ---: | ---: | ---: | ---: |
| 20 m/s | 2.81 cm | 1.44 cm | 85.8% | 95.1% |
| 27 m/s | 14.21 cm | 1.44 cm | 0.1% | 95.1% |

At 20 m/s v59 reached the 5 cm band in roughly 3 s. The continuous trim took about 25 s. The next experiment should combine quick acquisition with stable holding on highways. First test disagreement with an intentional model deviation, slowly diverging paint, changes of road arc, delayed returns and immediate driver takeover. Avoid carrying a stale trim through a fork or a maneuver. Do not increase the confidence grace period just to extend the indicator. That worsened a separate 46 mph bend replay.

## Verification and next capture

```sh
PYTHONPATH=. python3 -m pytest -q -p no:cacheprovider \
  selfdrive/frogpilot/tests/test_ragepilot_camry.py \
  selfdrive/frogpilot/tests/test_camry_lane_reference.py \
  selfdrive/frogpilot/tests/test_steady_centering.py \
  selfdrive/frogpilot/tests/test_steady_lane_reference.py \
  selfdrive/frogpilot/tests/test_diagnostics.py \
  selfdrive/frogpilot/tests/test_starpilot_path_recovery.py
```

The x86 desktop stand-ins are opt-in through `PYTHONPATH=tools/ragepilot_offline:.`. Use the real native modules on the device. Check the checkout, running manager revision, boot and fresh `ToadPilotSteeringStatus` separately. For v61 expect `steering_controller=RagePilotController` and `path_recovery_version=61`. See the device guide in `/data/toadpilot/NEXT_DRIVE.md`. Compare the first second, approach time, time inside 5 cm and outside 10 cm, rebound, reversals and handoff. Record gas and sub-10 m/s transitions separately.

The [original v21 notes](https://github.com/magus-warrior/ToadPilot/blob/35ad2080497c99f7f112ed4db5979576a6873c40/RAGEPILOT_HANDOFF.md) preserve its starting assumptions and historical results.
