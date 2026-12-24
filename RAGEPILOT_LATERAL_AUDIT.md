# RagePilot lateral control audit · Toyota Camry

**Engineering handoff for independent review · 19 December 2026, Pacific time**

**Behavior under review** · [RagePilot `ba6f6a52c7c3f6c516766dce0a73fc1f8c086074`](https://github.com/magus-warrior/ToadPilot/tree/ba6f6a52c7c3f6c516766dce0a73fc1f8c086074) · `PathRecovery.VERSION = 37`

## Decision summary

- **The car still ran left of the inferred center.** On the latest drive, the valid ordinary two-line sample had mean signed error **+10.21 cm left**, mean absolute error **14.12 cm** and P95 absolute error **32.59 cm**. Tightening the geometry and paint filter left a **+9.90 cm** mean bias. Only **194.15 s** and **99.46 s** respectively qualified out of about **736.90 s** of lateral-active driving in Drive at ≥2 m/s. These are estimates from the same camera model the controller uses. No independent wheel-to-stripe ground truth was recorded.
- **Midpoint selection is conditional.** It can start without path agreement, even if the model already predicts the center. The model continues to supply base curvature every tick. A supplemental request can reverse the sign of a smaller opposing base. There is no guaranteed midpoint priority over a larger opposing base, or over downstream clipping and steering dynamics.
- **There are two distinct limits on performance.** The controller often loses the opportunity to build correction. Among 88 observable completed ordinary runs the median duration was 135 ms and 33 ended on feedback. Even uninterrupted, the freeway midpoint target on mild roads is capped at 0.045 m/s². A recorded 33 mph case also showed the wheel moving correctly for a second while lane error grew. The stronger offline variant increased large command errors on the same inputs (section 8).
- **Torque delivery matters.** In 31 of the 33 feedback endings the older command matched exactly. The newer pending command was 16–59 Toyota units away, enough to interrupt correction. None of the 19,218 packets in the ordinary two-line sample reached ±1500. Separately, the torque integrator survived deactivation and produced about 40 units on re-entry in a controlled test. The recorded timing does not implicate that transition as the main source of left bias (sections 4.1 and 5.7).
- **Mirroring depends on the inputs.** Both implementations mirrored the straight-road comparison. The active Camry chain mirrored the nondegenerate curve suite. Exactly tangent or exactly centered synthetic inputs exposed discontinuities at zero slope and zero path bias. Reflecting the latest recorded geometry reproduced no sign or classification failure on valid frames. The historical signed-unwind bug is real and distinct from these findings.
- **Evidence is insufficient for a performance ranking.** Eight strictly matched short recovery windows improved by three seconds, only three reached ±10 cm by then, and six started with a heading already bringing the car back. There is no v37 freeway sample in the primary cohort, paired StarPilot vehicle drive, Tesla benchmark, complete environmental truth or validated closed-loop simulation.

**Reading order** · [Build and history](#1-build-and-history) · [Signal path](#2-signal-path-and-activation) · [Centering math](#3-centering-mathematics) · [Torque and EPS](#4-torque-command-and-feedback) · [Road measurements](#5-recorded-driving) · [Symmetry](#6-left-and-right-symmetry) · [StarPilot](#7-starpilot-comparison) · [Offline trials](#8-fixed-input-replay-and-post-v37-work) · [Failure modes](#9-failure-modes-and-competitive-assessment) · [Priorities](#10-next-engineering-priorities) · [Reproduction](#11-reproduction)

## 1. Build and history

All local paths and line numbers refer to the pinned behavior commit above. This handoff is a documentation-only descendant. `git status` was clean at entry. Local `RagePilot`, remote `origin/RagePilot` and the device manager's `GitCommit` agreed. **There were no committed or working-tree changes to driving code after v37** at inspection. A separately named v38 experiment exists in the offline workspace only. No installation, restart, parameter edit, live subscription or drive was performed for this audit.

| Item | Evidence and qualification |
|---|---|
| Vehicle | Developer-identified 2022 Toyota Camry Hybrid, fingerprint `TOYOTA_CAMRY_TSS2`, torque control. Device identified locally as C3 Lite clone on AGNOS 10.1. Vehicle year and hardware identity are project context. Fingerprint and controller were verified in recorded data. |
| Installed and recorded | `/data/openpilot` on `RagePilot`, manager `ba6f6a52`, offroad at inspection. Latest drive session `9e07d003` ran on boot `87d60b26`. Inspection boot was `eea03257` (prefixes). Archived steering status says `FrogPilotCamryTorque`, path recovery enabled, v37, lane floor 70%, selected maximum 1500. No wide side selected. The manager revision does not independently identify firmware running on the Panda. |
| Model | `Model=toad-south-carolina` and the same recorded log header. `selfdrive/toad_modeld/artifact.py:16–27` identifies **South Carolina v11** from `6bd48c28e8feea277cfdd3916c313dfec6236a93`. The installed `south-carolina-v23/driving_tinygrad.pkl` hashes to `d1c40648f28b83e6bb74313cc3796056a80e529b9716e5870aeeeee2e772be00`, matching the pin. The general `ModelVersion` parameter read `v15`. It conflicts with the selected artifact. Use the ID, header and hash for this review. |
| Captured CarParams | Mass 1678.21 kg, wheelbase 2.82448 m, nominal steering ratio 13.7, center to front 1.24277 m, actuator delay 0.12 s, timer 0.40 s, minimum steering speed 0, steering-angle measurement, deadzone 0°. Torque fields `kp=1, ki=0.1, kf=1`, factor 2.3548324, offset 0, friction 0.118436. Toyota safetyParam 73, flags 1305, alternativeExperience 33. The active port instantiates **ki=0.3** and can take live parameters. |
| Settings snapshot | `ToadPilotConfig` v13 enabled, `starpilot_response=true`, `live_steering_delay=true`, profile `observe`, `lane_centering_assist=false`. The latter two govern a different branch. `AlwaysOnLateral` and `AlwaysOnLateralMain` are on, stored `PauseAOLOnBrake` and `PauseLateralSpeed` are zero. Force-auto-tune and force-off are both zero. These are inspection-time values. Run status and telemetry support the effective controller and confidence floor. |
| Live estimates in the v37 ordinary sample | Filtered factor min/median/max 1.67884 / 1.68460 / 1.69682, offset 0.10502 / 0.10618 / 0.10754 m/s², friction 0.11691 / 0.11738 / 0.11867, `useParams` true, delay 0.32 s. Live angle offset −3.43° to −2.17° (median −2.68°), roll −0.05405 to +0.01706 rad (median −0.01400). These are controller inputs. Independent steering accuracy measurements were unavailable. |

### How this controller got here

| Revision, oldest first | Change relevant to this review |
|---|---|
| `a4311498` → `90bbb9c9` | Original StarPilot response port and subsequent magnitude-based unwind fix. See section 6 for provenance and present applicability. |
| `073c22f3` | Camry torque selection moved to the FrogPilot port, credited in the port to FrogAi/FrogPilot `adeb39e6`. All speeds use that port. |
| `bcd278b4`, `0affd9ad`, `e81c1dfc`, `3f5317d0` | Filter small wheel-error crossings, retain short run endings, damp curve-exit rebound and rebuild confirmed traffic/freeway/bend corrections. |
| `faa4957e`, `24b5c842` | Explicit lane midpoint reference, then configured confidence for consistent two-line geometry. This is the main departure from requiring persistent model-path bias. |
| `56c3c85c`, `f72e1dbd`, `e0dc13b4` | Track steering releases, smooth small model and torque steps and recheck bend evidence. |
| `36d16005`, `f814138d` | Sustain straight-road corrections with model-only smoothing, bound highway trim, move junction refresh after steering publication. |
| `eb66733e` v35 → `814927ee24d668eeab34dac4a1a8834fd30a1d9c` v36 | Traffic and freeway request pacing, then release handling matched to Toyota and heading evidence at interruption. `0609600aee7a68f96b1a6784d0c2227fdeea36d9` merged tests without a lateral behavior change. |
| `ba6f6a52` v37 | Add the 12–22 m/s city pacing call and conditions, follow the pending Toyota request, constrain subsequent trim growth, allow tightly checked width-history retention and record pacing counts. Diff from `0609600a` covers `controlsd.py`, `path_recovery.py` and `test_starpilot_path_recovery.py`. No new steering limit. |

This is a hybrid of inherited openpilot control, FrogPilot torque logic, StarPilot-derived model integration and locally developed reference selection, timing, paired feedback and request shaping. The history supports specific engineering differences. It does not establish novelty of the underlying control theory, authorship of every line or patent priority.

## 2. Signal path and activation

### From camera prediction to the torque request

| Stage | Current implementation and source |
|---|---|
| Perception, nominal 20 Hz | `system/manager/process_config.py:61,130`, `selfdrive/toad_modeld/modeld.py:125–157,198–202,230–270`. Selected model processes camera frames, delay, desire and traffic convention. `action.py:32–57` creates the action. `fill_model_msg.py:58–160` publishes `modelV2.action.desiredCurvature`, position, lane lines, probabilities, uncertainties and road edges. Lane-change and turn metadata are added before send. |
| Control, nominal 100 Hz | `selfdrive/controls/controlsd.py:199–212,547–555,594–683,881–951,973–1024,1366–1418`. Dedicated car-state input plus subscribed model, output and live estimates. The fingerprint selects `FrogPilotCamryTorque`. `_camry_path_curvature` calls feedback verification and `ModelPathRecovery.update`. `get_lateral_target_curvature` follows the combined request while active and measured curvature when inactive. `clip_curvature` limits it. |
| Reference and tracking | `selfdrive/toad_modeld/path_recovery.py:61–401,427–550,572–665,668–834,880–1386`, called **PR** below. Width, midpoint, path bias, heading, bend checks, line clearance and side selection precede bounded curvature addition. `selfdrive/controls/lib/frogpilot_camry_torque.py:168–429`, called **CT** below, converts desired and wheel-derived acceleration to normalized steering. `controlsd.py:1017–1023` can pace that request again. |
| Command and return | `controlsd.py:1224–1297,1362–1365` publishes `carControl` and records requests. `selfdrive/car/card.py:170–176,194–210` publishes the previous `carOutput` and applies control through the vehicle interface. `selfdrive/car/toyota/carcontroller.py:388,515–585,792–807` and `toyotacan.py:6–14` constrain, pack and return the requested Toyota LKA command. Panda safety precedes the EPS. Wheel, driver and motor signals return through `selfdrive/car/toyota/carstate.py:153–156`. See section 4 for what can be observed at each stage. |

**Coordinate convention.** Vehicle-left offset `x>0` means the estimated lane midpoint is to the right of the vehicle. Positive model lateral coordinate, curvature `k` and lateral acceleration `a=kv²` point right. Positive Toyota steering torque and positive wheel angle point left. A model path to the left of the lane center has **negative** bias `b`. Thus a vehicle left of center with a predicted path still left has `x>0, b<0` and needs positive supplemental curvature. An offset is neither wheel clearance nor predicted path position.

**v11 action.** With `V=max(v,1)`, `T=steer_delay+0.100+0.075`, interpolate the 33×15 plan's yaw on its time grid. For `v>0.3`,

```text
k_raw = 2 yaw(T)/(V T) − yaw_rate(0)/V
alpha = 1 − exp(−0.05/0.10) ≈ 0.39347
k_model = alpha k_raw + (1−alpha) k_previous
```

At lower speeds the prior curvature is held. `action_from_outputs` selects direct-action conversion if that tensor exists. The v11 plan conversion explains why a path crossing the center and a momentary outward curvature can coexist. `selfdrive/toad_modeld/delay.py:10–39` starts at `CP.steerActuatorDelay+0.2=0.32 s` on this Camry. Optional learned delay requires a valid estimated v1 block, age 0–1 s, ≥5 valid blocks, calibration 100%, estimate 0.15–0.65 s and standard deviation ≤0.10 s. Slew is 0.1 s/s for valid `dt≤0.05`. The fallback model horizon is **0.495 s**. The torque controller has a separate **0.42 s** calculation at the recorded delay.

**Recorded action reconstruction.** For 3,879 v37 good geometry rows with a preceding consecutive model frame, substitute the saved orientation.z grid, orientationRate.z[0], current logged speed and the previous logged action in this equation. Mean absolute reconstruction error in acceleration units was 0.0000616 m/s² and P95 0.000275 at T=0.495. At 0.395 and 0.595 the respective means were 0.00436 and 0.00406. This supports the action conversion and nominal horizon. It cannot validate the network prediction itself. Camera and speed samples are asynchronous.

### Three decisions reviewers must keep separate

1. **Lateral activity.** `controlsd.py:81–82,594–683,945–951` makes enabled, soft-disabling and overriding states active. Pre-enabled sets enabled without active. User or immediate disable exits the main state, soft disable waits for recovery or a 3 s timeout (line 56), and override clears when the corresponding events clear. Always-On Lateral (AOL) is a second source. The decisive telemetry is `carControl.latActive`.

   ```python
   standstill = CS.vEgo <= max(self.CP.minSteerSpeed, MIN_LATERAL_CONTROL_SPEED) or CS.standstill
   CC.latActive = (self.active or self.sm['frogpilotCarState'].alwaysOnLateralEnabled) and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                  (not standstill or self.joystick_mode) and self.sm['frogpilotPlan'].lateralCheck and not self.sm['frogpilotCarState'].pauseLateral
   ```

   `MIN_LATERAL_CONTROL_SPEED=0.3` m/s (`controls/lib/latcontrol.py:6` under `selfdrive`). `selfdrive/frogpilot/controls/frogpilot_card.py:116–175,208–213` starts AOL from the configured alternative experience, ORs the selected LKAS/main flag or enabled cruise, then requires LKAS permission or main availability as appropriate, driving gear, planner check, calibration percentage ≥1, no below-threshold brake pause except standstill, and no qualifying immediate-disable event (speed-too-low excepted, explicit bypass checked). Button mappings can toggle pause. `frogpilot_planner.py:190–192,498` accepts speed above the configured minimum, or no signal when pause is signal-dependent, or standstill. The outer standstill gate still applies. See `selfdrive/frogpilot/frogpilot_variables.py:428,516–519,784–785,869–876`.

2. **Recovery enabled.** `PR:18–26,394–407` requires the feature constant, Toyota Camry torque fingerprint in both CP and toggles, enabled RagePilot, `ragepilot_starpilot_response` and no NNFF or NNFF-lite. The legacy profile and standalone lane-centering checkbox are **not consulted in this Camry branch**. See the separate `else` at `controlsd.py:1024–1037`. A cached `CS_prev` cannot authorize recovery. Current car state, valid CAN, healthy model, live parameters and car output are checked. A fault or post-driver return ramp blocks the paired path.
3. **Permission for this reference and tick.** `controlsd.py:881–919,1393–1418` and `PR:880–1025` require active lateral and no brake. At ≥5 m/s ordinary midpoint requires Drive, no blind spot, a fresh calibrated localizer and recent junction clearance. `single_line_clearance.py:42–62` requires good inputs, sensors, posenet and device stability, localization age ≤150 ms, calibration age ≤600 ms. Health must be onroad with valid junction inputs, no junction and age in [0,1.5) s. Refresh is after publication every 0.1 s. At 2–<5 m/s a separate traffic rule requires Drive, moving, no pedals or blind spots and localization, with no single-line or wide-side acquisition. It does **not** use the same junction timer. Below 2 or above 35 m/s the Camry midpoint cannot acquire. Steering press, blinker, lane-change or turn metadata veto correction. Gas removes the lane-first request. Above 5 m/s a lost clearance condition or gas can still leave model-path recovery available. None of these distinctions can be inferred just from engagement.

## 3. Centering mathematics

All distances are meters, speeds m/s, curvature m⁻¹, acceleration m/s² and time seconds unless given otherwise. `clip(z,l,h)` denotes clamping to [l,h]. The nominal 10 ms loop reuses a model frame about five times. Advancing control time alone cannot create five independent observations.

### 3.1 Lane measurement and choice of reference

`PR:427–553`, `lane_geometry`. Read current boundaries `laneLines[1]` and `[2]` and their probabilities and standard deviations. Require both probabilities between the floor and 1, both standard deviations 0–0.35. `confidence_percent` accepts only integer 70–90 or two decimal bytes, default 90. The configured 70 is an **acceptance floor**. Several faster or stronger paths independently require 80, 85, 90 or 95%. A setting change clears lane evidence, learned width and current trim.

Interpolate each finite, strictly increasing polyline at `0, 2.5, 5, 7.5, 10, L` with `L=clip(0.8v,12,30)`. For each distance `u`, compute `w=right−left`, `y=(left+right)/2`. Use the first five centers for the near-field fit.

```text
m = mean(y)
B = sum((u−5)(y−m)) / 62.5
Q = dot([12.5,−6.25,−12.5,−6.25,12.5], y) / 546.875
x = m − 5B + 12.5Q + 0.04
h = B − 10Q
k_lane = 2Q / (1 + h²)^(3/2)
b_i = position.y(u_i) − y(u_i)                   at u_i = 5, 10, L
b = b_L
```

The 4 cm translation is a fixed camera convention applied to the lane intercept. It cancels in the path-minus-center differences. A wrong translation or mount yaw could bias results in both control and this evaluation. The path samples are predictions. The lane intercept estimates **current** position. The fitted slope `h` is relative heading evidence.

| Test | Exact role |
|---|---|
| Basic corridor | All six widths 2.6–4.2, spread ≤0.35. Spread >0.25 sets `changing_width`. Reliable road edges (std 0–0.35) may not intrude >0.25 past the corresponding line. Unsupported interpolation or malformed data fails. A strong, monotonically opening candidate has widths 2.7–4.8, far width ≥3.7, growth >0.15 and no step below −0.05. It can be identified while disallowed for ordinary control. |
| Path consistency | Both `b_5 b_L` and `b_10 b_L` must be strictly positive for a consistent path. Zero also counts as `path_crossing`. A clear midpoint can admit that condition. A strong corridor additionally needs minimum probability ≥0.85, maximum std ≤0.25, widths 2.7–3.6, spread ≤0.15 and all three absolute biases ≥0.10. A parallel lane can instead have maximum width (3.6,3.85], spread ≤0.10, std ≤0.20 and biases 0.10–0.50 in magnitude. |
| Clear midpoint | All widths 2.7–3.85, spread ≤0.15, `abs(h)≤0.04`, each `abs(b_i)≤0.50`, no sample with `x b_i>0` and `abs(b_i)>0.10`. The far center must fit `x−0.04+L(h+QL)` within 0.25. Std ≤0.20 ordinarily. For widths 2.7–3.6 with spread ≤0.10 allow 0.25, or the basic 0.35 when min probability <0.90 and one line has probability ≥0.90 and std ≤0.18. Both boundaries still contribute equally. |
| Freshness and continuity | `PR:174–207,905–1001`. Model age ≤0.20, driver age ≤0.05, controller interval 0–0.20, no backwards ID. Midpoint age ≤0.10, verified initiation ≤0.05. A new model stamp gap outside (0,0.15], repeated ID with changed stamp or near width jump >0.25 invalidates the corridor. The midpoint history applies tighter tests below. |
| Base turn | `PR:83–88,741–754,978–1003`. Normally `abs(k_model)≤0.0015`. Inside drift can unwind up to 0.004 if `k_model x<0`, `abs(k_model)v²≤1.5` and `k_lane/k_model` is 0.5–2. For midpoint on a bend (above 0.0015 **or** above 0.50 m/s²), also require both boundary ratios 0.5–2, probability ≥0.90, an opposing correction and base acceleration ≤1.5. Thus a 30 m/s bend can trigger stricter conditions already above 0.000556 m⁻¹. |
| Outside bend | A separate path-supported tightening exception needs a strong corridor, `0.0015<abs(k_model)≤0.0025`, speed 5–35, base acceleration ≤1, offset 0.15–0.50 on the outside (`x k_model>0`), `b k_model<0` with `abs(b)≤0.50`, both boundary ratios in (1,1.5], paired output and clearance. Extra curvature ≤`abs(k_model)(min(ratios)−1)` and ≤0.06 m/s². This is not ordinary independent midpoint control. |

An independent midpoint needs `lane_first`, active conditional recovery, clearance or traffic eligibility, clear geometry, no opening, turn permission and no selected side, gesture or changing target. At 2–<5 m/s start at ≥0.15 offset with no wide evidence. A confirmed same-side midpoint can continue above 0.05. The alternate traffic path requires a strong consistent corridor, confidence ≥0.90 and `abs(b)≥0.10`. Fresh returns are mandatory. Elsewhere, in consistent geometry, the path branch can still correct if the prediction and vehicle remain biased on the same side. A veto of one reference need not turn off the others.

### 3.2 Confirmation, accumulation and release

`PR:97–316,668–834,1025–1215`. An ordinary request starts beyond **10 cm**, continues beyond **5 cm** after confirmation and resets at or inside the applicable threshold. A path-guided request needs `xb<0` and `abs(b)>0.03` if confirmed or tracking a mild lane, otherwise >0.10. A midpoint request omits that agreement test. A reference switch, sign reversal, change into/out of traffic or outside-bend mode, invalid data or a hard gate resets trim and confirmation. Only a newly verified history can restart. Weak predictions can reduce support to zero even when the history survives.

| Evidence route | Requirement and exceptions |
|---|---|
| Ordinary high-confidence midpoint | 8 distinct frames spanning ≥0.35 s, fresh matched exact evidence to start. History length 24. Current confidence <0.90 or traffic uses 13 / 0.60 s. A bend normally uses 21 / 1.0 s unless a supported early turn or already-confirmed tracking path qualifies. The tests use the current branch and stored span. The 8-frame number alone is insufficient. |
| Continuity | Consecutive IDs, 0.01–0.10 s model increments, adjacent offset jump ≤0.08 and width jump ≤0.15. Older widths must remain within 0.10 at low confidence or 0.15 otherwise. `_check_width_history` can discard an older conflicting prefix on a verified confirmed highway or paced city run with strong agreeing path, no bend or side, width 2.7–3.6, bias ≥0.10, enough ≥0.90 recent samples and both a step <−0.01 and a step >+0.01. City history additionally needs spread ≤0.10. A monotone opening cannot use this exception. |
| Path and early confirmation | Generic regular evidence needs 1.0 s. Outside bends additionally require 21 frames. Traffic prohibits timing alone. Early confirmation normally needs 13 / 0.60 s, width 2.7–3.6 with total variation ≤0.15, confidence ≥0.85, `abs(x)≥0.15`, `abs(b)≥0.10` and ≥0.10 s paired recovery. Strong-lane history can qualify after 8 / 0.35 s with 0.10 s paired. |
| Independent observations | `StrongLaneConfirmation` rejects >0.08 position change, ≥0.06 improvement or >0.15 width difference against history. A stable shape down to 0.80 can be measured through a dip under extra return checks. After a dip require ≥3 frames back, strong geometry and exact feedback, with 13 / 0.60 s unless the large-bias exception (≥0.25 and ≥0.20) applies. `PersistentLaneBias` requires ≥21 / 1.0 s with width span ≤0.15, confidence ≥0.85 and 0.10 s of close feedback. Recheck and corridor paths also require fresh clearance. These histories can shorten reconfirmation across a reference switch. They cannot carry an old command through a pause. |
| Approaching a line | `approaching_line` at 22–35 m/s needs a strong corridor, offset >0.10 to 0.50, agreeing predicted offset ≥0.05 farther out and ≤0.50, outward `sign(x) h v ≥0.10`, adjacent steps −0.04 to +0.08, 8 frames / 0.35 s, final offset ≥0.18 and growth ≥0.05 with ≥0.03 remaining after deducting half the width change. Needs verification and ≥0.10 s clear. |
| Dropout | A matched but limited pause can preserve observations for <0.10 s, an unmatched close tracking gap for <0.05 s. Parallel lanes require a further 0.10 s and exact recheck. A one-frame weak inside-bend bridge needs adjacent stable shapes, same side and strong recheck. Evidence-only ticks set trim to **zero**. After gradual width loss an already confirmed verified run can fall back to a consistent agreeing path with ≥0.20 bias for a full second. No fallback across jumps or pauses. |

**Trim law** (`PR:317–391`). For ordinary lanes let `d=sign(x)`, `x0=0.05` and `C=max(0,−d h) clip(1.5v,12,45)`. Positive `C` represents projected return already in progress.

```text
E = max(0, abs(x) − x0 − C)
P = clip((abs(b) − 0.10)/0.10, 0, 1)
B = E                                      independent midpoint
B = E P                                    path or fallback
if tracking a path and abs(b)<0.15:
    R = max(0, abs(b) − 0.03)
    B = max(B, min(E,R) × 0.5 R / 0.12)
D = clip(1.25v,12,45)
H = min(0.0015, A/v²)                      A=0.12 ordinary, 0.06 selected wide side
target = d min(H, 2 B / D²)                apply remaining caps below
step = dt min(0.0003, 0.045/v²)
trim = clip(trim_previous + clip(target−trim_previous,−step,+step),−H,+H)
k_requested = k_model + trim
```

This is a rate-limited state approaching a geometric target. There is no persistent integral of lane offset. The separate torque PI integrates acceleration error. If projected return consumes the error, the target falls to zero. A cutoff can discard the entire correction immediately. The host curvature limiter and Toyota rate limiter may still spread the resulting steering change across ticks.

| Regime | Extra cap or ramp |
|---|---|
| Low speed | Curvature cap alone gives ≤0.024 m/s² at 4 m/s and ≤0.0375 at 5 m/s. In traffic with opposing base and positive closing distance also cap midpoint target to `max(0,0.0015−abs(k_model))`. For a verified non-midpoint growing below 0.00005, interpolate the initial rate from 0.0003 to `min(0.0006,0.045/v²)` with `clip((min(E,abs(b))−0.10)/0.10,0,1)`. |
| Ordinary midpoint | For `0<dt≤0.015`, no fallback, verified probability ≥0.90, `E≥0.10` and an already growing trim, use up to `min(0.0006,3×0.045/v²)` to reach `min(0.00075,0.012/v²)`, or `0.028/v²` in place of `0.012/v²` on a bend. A closing, decreasing trim can use this faster slew too. The first step remains ordinary. |
| Paced city | Once an actual city rate adjustment has latched, at 12–<22 m/s with midpoint and `abs(k_model)v²≤0.50`, target ≤**0.035 m/s²**. Before pacing the ordinary 0.12 ceiling can apply. The lower target is approached by ramp. The **0.25** m/s² check that decides whether to pace is on the **total** request. |
| Highway | At ≥22 m/s with midpoint and `abs(k_model)v²≤0.50` target ≤**0.045 m/s²**. Above 0.50 a qualifying bend can use the ordinary bound. On a verified path-only highway bias, confidence ≥0.95, closing projection <0.05, both errors ≥0.15, the initial rise can triple to 0.012 m/s² after ≥0.65 s evidence on mild roads or ≥1 s and boundary agreement on the inside of bends up to 1.5 m/s². |
| Outside drift | `H` is additionally bounded by the boundary margin and 0.06 m/s². Ordinary and special caps are ceilings, never guaranteed delivered acceleration. |

**Authority example.** At 30 m/s, 28 cm left, zero closing slope and a clear midpoint, `E=0.23`, `D=37.5`. The geometric target alone asks for 0.2944 m/s². The ordinary cap would allow 0.12, but the mild-highway target is 0.045, equivalent to 0.000050 m⁻¹. Against −0.08 m/s² base, the steady combined request remains −0.035. Against −0.04 it becomes +0.005. These signs describe curvature relative to straight ahead. Assess convergence using lane-relative heading and change in offset, especially on bends.


### 3.3 Other references

**One line.** `selfdrive/toad_modeld/single_line_clearance.py:9–39,85–149,158–205` and `PR:950–971,1216–1232`. In a weak-lines condition with clearance, 5–35 m/s and `abs(k_model)≤0.0015`, require one probability ≥floor, other ≤0.50 and visible std ≤0.25. Learn median width from 20 samples in 2.7–3.6 with span ≤0.15, valid for 10 s, default 3.09, without stepping outward on expiry. Half-body used for reporting is 0.91948. At 0, 5, 10 and L, `g_i = d(path_i−paint_i−0.04)` where `d=+1` for left paint and −1 for right and `path_0=0`. Gaps must be 1.08–2.10 with spread ≤0.20. First line step ≤0.15 and second difference ≤0.04. The weak opposite line can veto. Width must be 2.7–4.2 with spread ≤0.35. Apparent widening triggers extra matched, ≥3.7 width, ≤0.15 spread and ≥0.85 visible probability checks. For half-width `W`, the opposite marking must leave `W+max(0,W−g_i)` and the edge must add 0.25 plus three times far-edge std. A reliable near edge may not intrude >0.15.

```text
opening = max(0, −d(paint_5−paint_0)/5)
error = max(0, W − max(max(g_i), g_0 + opening × max(12,1.5v)))
target = min(0.0015, 0.06/v², 2 error / max(12,1.5v)²)
output = d × min(target, previous_magnitude + dt × min(0.0003,0.045/v²))
```

Start at ≥0.03 error, confirm for 1 s, require model age ≤0.15, controller interval (0,0.10], consecutive frames with 0.01–0.10 intervals, same side and ≤0.10 gap jumps. Stop at zero error or loss of checks. It can push away from paint only.

**Wide side.** `selfdrive/toad_modeld/wide_lane.py:20–196` and `PR:474–511,1060–1104`. A cue and an actual choice are different. Establish ordinary width 2.7–<3.7 with confidence ≥0.85, 13 frames spanning ≥0.55 s and width spread ≤0.15. Within 10 s require stable width 4.0–4.2 and widening ≥0.60 versus baseline, **after** any opening ends. The wider geometry must remain stable within 0.15. Offer after 5 frames / 0.20 s, ready after 13 / 0.55 s. While offered for 3 s, a neutral sample (≤25 driver units) within 0.15 s, a press or ≥60-unit pulse sustained ≥0.03 s, and neutral release 0.09–0.45 s after onset select a side. Acknowledgment lasts 1.5 s. Direction reversal, skipped or bad frames, driver intervention after selection or loss of clearance can clear it.

For side `s=+1` left or `−1` right, minimum center-to-line distance `G` is at least half the largest applicable default, learned and recent baseline width, retained monotonically during selection. `T(w)=s min(max(0.30,sx), w/2−G)`. Use `x−T(w_0)` and the smallest-magnitude shifted `b_i+T(w_i)` if signs agree. On the paint side use a 0.03 start threshold and zero residual target. Otherwise use ordinary thresholds. The acceleration cap is 0.06. Side selection is a driver-directed reference, never evidence for ordinary midpoint accuracy.

## 4. Torque command and feedback

### 4.1 From combined curvature to normalized steering

`controlsd.py:85–87,921–935,973–974,1007–1023` and `selfdrive/controls/lib/drive_helpers.py:287–324`. With `V=max(1,v)`, clamp requested curvature to previous desired ±`5×0.01/V²`, then to `[(−3+9.8r)/V²,(3+9.8r)/V²]` for roll `r`, then ±0.2. The reported curvature-limited flag covers the last two operations. A normal jerk clip can change the request with the flag clear. Equality with the target is therefore checked separately. While inactive, the target follows measured curvature to reduce re-entry steps.

`selfdrive/controls/lib/vehicle_model.py:67–122,226–230`, `CT:168–225,316–407`. Live stiffness and ratio are floored at 0.1. Let `aF,aR` be axle distances from center of mass, `cF,cR` axle stiffnesses, `l` wheelbase, `chi` rear steering ratio and `sr` live steering ratio. Use the steering angle in radians after subtracting live angle offset.

```text
sf = mass (cF aF − cR aR) / (l² cF cR)
k_wheel = −[(1−chi) angle / ((1−sf v²) l sr) + 9.8 r / (1/sf−v²)]
a_wheel = k_wheel v²                     omit roll term for abs(sf)<1e−6
a_des = k_des v²
J = (a_des − a_history)/delay
setpoint = delay J + a_history = a_des
L = (interp(v, [0,10,20,30], [15,13,10,5]) / max(1,v))²
e_raw = setpoint − a_wheel + eligible_model_delta
e_PI = e_filtered (1 + L/kp)
FF = a_des − 9.8 r + feedforward_adjustment − offset
     + factor × friction × clip(deadzone(e_filtered)/0.30,−1,1)
P = kp e_PI
I_candidate = I_prev + 0.3 × 0.01 × e_PI
u_initial = −clip(P + I + FF, −factor, factor) / factor
```

The delay identity matters. The buffer does not put a delayed setpoint in the proportional error. The controller uses 1–100 samples, valid seen/alive live delay in (0,1] plus 0.10 or CP delay plus 0.30. `CT:191–223` accepts finite positive factor and nonnegative friction, updates limits with the factor and can restore stock/custom parameters. `selfdrive/controls/lib/frogpilot_torque_pid.py:7–25,50–71` implements kp=1, ki=0.3, kf=1, kd=0. The measured-rate filter has time constant `1/(2π×2)` but its derivative gain is zero. The integral may unwind when the trial sum clips, with further growth in the saturated direction blocked. Freeze on prior general steering-limit flag, steering press, return ramp or speed <5. `selfdrive/car/interfaces.py:34` sets friction threshold 0.30. The captured angle deadzone is zero.

**A state-retention finding.** `controlsd.py:973–974` calls `LaC.reset()` on loss of activity. `CT` inherits `latcontrol.py:25–26`, which clears the saturation timer only. Its inactive update returns zero and clears several filters, but leaves the PI integral, measurement history and requested-acceleration buffer intact. In an isolated test at 16 m/s with zero roll, offset and measured curvature, 100 active ticks at +0.10 m/s² built I=+0.04470. After 100 inactive ticks calling `reset` each time, the first zero-error reactivation still requested **−0.02653 normalized, about −39.8 Toyota units**. Mirroring reversed the sign. This is a reproducible transition risk. No recorded causal link to the persistent bias has been established.

### 4.2 Filters and eligibility

`CT:27–165,255–429` and `PR:1331–1356`. These modify the base contribution, acceleration error or total torque at distinct places.

- **Steady** requires active at 2–35 m/s, valid CAN, no curvature saturation, faults, driver press/hold, return ramp, signals, brake, gas, lane change or turn, steering rate ≤6°/s in magnitude and absolute desired acceleration ≤0.25 below 22 or ≤0.50 above. A 22–35 gentle exception allows two ≥0.90 lines, no blind spots, same-sign desired no larger than base, base curvature ≤0.0015 in magnitude and base acceleration ≤1. Below 22 require both ≥0.85 and no blind spot. Below 8 require Drive, moving, ≥0.90, desired curvature magnitude ≤0.004 and speed step ≤0.5. The stricter highway flag also requires ≥0.90 and no blind spot.
- **Tracking filter** requires midpoint, active ≥12, matched fresh return, consistent path, no limit, pause, wide geometry or fallback, eight samples over ≥0.30 s, probability ≥0.90 on each (0.85 on qualifying city straights). Require room for the 0.12 ramp under the steady ceiling unless base opposes the correction. This is a smoothing flag, independent of the actual nonzero trim counter. CT additionally requires the unclipped target, steady conditions and base acceleration magnitude ≤0.50. Straight means ≤0.12 and curvature magnitude ≤0.00065. Average only model curvature over 15 ticks straight or 5 on a bend, reset the other history and discard steps ≥0.04 m/s² on highway or straight, ≥0.01 otherwise. `model_delta=(mean(k_model)−k_model)v²` clipped to ±0.02, or ±0.03 on highway straights spanning both signs. Add to error on straights or tracked highway, and to feedforward after two samples, suppressing a sign flip on bends. Otherwise spread a small base increase aligned with FF by subtracting the signed minimum of `abs(FF)`, half the change and `0.04−abs(change)`.
- **Error filter** applies at ≥8 under steady checks for `abs(e)<0.10`. Clear on consecutive difference ≥0.05. Use the last 3 samples in town or 5 on highway, bound adjustment to ±0.02, and use zero if it would reverse the current sign. Below 8 with finite model curvature magnitude ≤0.004 filter the model acceleration alone over 3 samples. Cap the added error by `factor×(0.02 below 5, else 0.01)/(kp+L)` and preserve sign.
- **Curve exit** uses 15 ticks at 8–18 m/s with valid CAN, no saturation, faults, driver hold/press/return, signal, brake or lane change. A growing signed magnitude or reversal clears history. For `d=sign(k_des)` compare `start=k_old d v²`, `target=abs(k_des)v²`, `excess=a_wheel d−target`. Require start ≥0.8, nonzero target, positive excess. Countersteer with drop ≥0.1 opens a 0.40 s window. For a rise back into the bend `R=−u d−max(0,−u_prev d)>0` add `d max(0,min(0.30,0.97R,2.5 excess,1.5(start−target),3(0.40−age)))`. Countersteer itself passes.
- **Rebound and request pacing.** On steady highway an isolated same-sign fall/rise of ≤0.03 below magnitude 0.5 loses at most `min(0.005,fall/2,rise/2)`. Stricter highway eligibility damps a rise `z` between 0.005 and 0.03 by `min(0.01,z−0.005,0.03−z)`, then splits a rise between 0.009 and 0.03 below 0.8 by `min(z/2,z−0.009,0.03−z)`. Same-direction magnitude below 0.5 can rise by ≤0.009/tick on tracking highway or eligible low speed <12 (Drive, moving, ≥0.90, base ≤0.0015 in magnitude). During actual highway correction a release of 26–31 units with new magnitude >0.05 is paced to 25. These operations precede the separate v37 city rule.
- **Driver yield.** Toyota `steeringPressed` is `abs(steeringTorque)>100` (`selfdrive/car/toyota/carstate.py:156`, `selfdrive/car/toyota/values.py:608`). `CT:226–253` stores driver direction and holds for `clip(int(delay/0.01),1,100)` ticks after release. Nonaligned torque returns zero and clears I, aligned torque can remain. After an opposing zero hold at ≥5 m/s the opposing return ramps by 0.01 normalized per tick. A further hard cutoff in the car controller uses 500 units. A driver press is neither an automatic lateral disengagement nor permission to retain midpoint trim.


### 4.3 Same-packet verification and the v37 city change

**Read the two feedback comparisons separately.** `card.py:170–176` assigns `co_send.carOutput.actuatorsOutput = self.last_actuators_output` before handling the new command. `controlsd.py:1291–1297` sets the general limit flag when the current normalized request differs from the available returned steer by **more than 0.01** (15 units). This is a cross-time comparison. `controlsd.py:1356–1364` records the active, CAN-valid publication with its monotonic timestamp. `PR:556–665` uses the target and returned value carried **together** in the older output and a two-request history.

| Name | What the code permits |
|---|---|
| Coherent | Valid, output age 0–30 ms, request bit true, finite target and return, `abs(target)<1200`, `abs(steer)<0.8` and `abs(1500 steer−returned)<0.001`. Inactive, nonfinite or ≥0.8 magnitude requests clear stored request history. |
| Matched / paired | Absolute packet error ≤15, stamp advancing or equal for the matched bit. Paired requires current and previous matched. A repeat cannot authorize output. Fresh advancing error ≤45 may preserve observation only. |
| Exact | Output age (0,15] ms, output interval and request interval 5–15 ms, older request age 14–26 ms, latest publication before returned packet and `round(1500 older.steer)==target==returned`. |
| Short aligned lag | While generally limited, require current **and previous** exact returns, no missed release and paired lag <100 ms. Pending normalized difference ≤0.01 passes. An already-active midpoint may instead have a same-sign release of 1–25 integer units. The very next check must match that pending request exactly. |
| Interrupt | Failure reasons include `invalid_return`, `repeated_return`, `target_error`, `inexact_pair`, `pending_step`, `sustained_limit`, `release_miss`. The observation-only exceptions in section 3 still supply zero trim. A packet may match perfectly while a newer pending step fails. |

**City pacing after CT** (`controlsd.py:1017–1023`, `PR:1345–1386`). Require active ordinary confirmed midpoint without fallback, 12≤v<22, clearance, matched fresh exact return, no limit/pause/wide evidence, both probabilities ≥0.90, original corridor consistent, `abs(k_model)≤0.0015`, `abs(k_model+trim)v²≤0.25`, target unchanged by clipping, valid CAN and no driver/pedal/signal/return hold. Both old pending and new rounded requests must have the same nonzero sign and magnitudes <750. Verify the pending command itself is reachable from the returned command given current motor torque. No projection through an existing mismatch.

```python
delta = abs(requested) - abs(previous)
if delta >= limits.STEER_DELTA_UP and abs(steer)*scale > abs(previous) + limits.STEER_DELTA_UP - .03:
  magnitude = abs(previous) + limits.STEER_DELTA_UP - .03
elif limits.STEER_DELTA_DOWN < -delta <= limits.STEER_DELTA_DOWN + 6 and abs(requested) > .05 * scale:
  magnitude = abs(previous) - limits.STEER_DELTA_DOWN
```

Excerpt omits counters and comments. Sign is restored, scale is 1500. Growth is limited to **14.97** extra units before rounding. A release of 26–31 above a remaining magnitude of 75 becomes 25. Other requests pass. Pacing latches the lower city target until recovery resets or confirmed midpoint/speed eligibility is lost. Pacing may therefore change both the next packet and the later build-up. A lower paint probability can still support midpoint trim yet disable this protection.

### 4.4 From software request to Toyota

1. `selfdrive/car/card.py:194–210` calls `CI.apply`, through `selfdrive/car/interfaces.py:255` to `selfdrive/car/toyota/carcontroller.py:257–275,388–394,515–535,580–585,792–807`. At the recorded cap the mapped target is `round(1500 clip(u,−1,1))`. Captured safetyParam 73 lacks the extended flag (`panda/python/__init__.py:197`). `selfdrive/car/toyota/values.py:18–38,49–64` sets 1500 max, 15 rise, 25 release and 350 motor-error allowance. The field name `toadPilotHighTorqueTargetCan` is also used at the ordinary ceiling.
2. `selfdrive/car/__init__.py:112–138`, `apply_meas_steer_torque_limits`. For previous command `q` and measured motor torque `m`, first clamp to `[max(min(m−350,−350),−1500), min(max(m+350,350),1500)]`. For `q>0` then clamp to `[max(q−25,−15),q+15]`. Otherwise use `[q−15,min(q+25,15)]`. Round to integer. A driver magnitude ≥500 or inactive lateral sets output to zero. `common_fault_avoidance` at lines 149–169 drops the request bit for one tick after 18 consecutive requested frames with steering rate magnitude ≥100°/s. A nonzero torque field can coexist with a false bit.
3. `selfdrive/car/toyota/toyotacan.py:6–14` packs `STEERING_LKA` on bus 0 with `STEER_REQUEST`, `STEER_TORQUE_CMD` and `SET_ME_1=1`. The host loop sends at 100 Hz. `panda/board/safety/safety_toyota.h:1–16,448–465` and `panda/board/safety.h:552` check address `0x2E4` for control permission, torque and rate, motor error, real-time change ≤450 in 250 ms and request-bit tolerance (18 valid, one invalid, 170 ms minimum interval). These are source limits. Device firmware identity and per-frame Panda acceptance were not logged.
4. `carControl.actuators.steer` is normalized software demand after CT and optional city pacing. `carOutput.actuatorsOutput` contains mapped target, constrained integer `steerOutputCan`, normalized return and request bit. The latter are **software outputs before proof of transmission or EPS actuation**. Actual wheel angle, EPS torque, wheel-model curvature, yaw rate and lane response are distinct observations. `latcontrol.py:28–37` accumulates its own saturation timer only above 10 m/s during raw torque near ±1 (within 0.001) or curvature saturation, without driver press or downstream limiting. Otherwise it counts down, clamped to 0–0.4 s. Reaching ±1500 and tripping the duration-based saturation flag are different statistics.

## 5. Recorded driving

### 5.1 Evidence and denominators

The measurements below are derived from **recorded vehicle data**. No simulated vehicle positions are mixed in. All times below are Pacific on 19 December 2026. Relative timing uses monotonic stamps and model image end-of-frame time. Log filenames begin with a pre-sync clock. Use `t` after clock sync to recover the drive window.

| Capture | Window | Deduplicated high-rate rows | Distinct model frames | Fresh distinct status publications |
|---|---|---:|---:|---:|
| v37, `9e07d003` | 19:23:51.389–19:43:30.831 | 117,244 | 23,588 | 3,516 |
| v36, `12ea4aba` | 18:13:16.868–18:48:29.182 | 208,434 | 41,874 | 6,788 |

- The v37 archive has five overlapping compressed captures, eleven rotating lightweight segments (5 Hz) continuing to 19:44:45 and 50 partial road-image archives. The local manifest covers 66 files. The last Park and zero-wheel-speed check was at 19:43:22. `selfdrive/frogpilot/diagnostics.py:170–232,246–321` describes the lighter signal set. `system/manager/process_config.py:84–86` comments out loggerd. The available standard route files predate these drives. There is no synchronized full video, complete CAN receipt history or instrumented road truth. Road stills are spot checks.
- v36 is the preceding recorded comparator, same model and confidence setting, manager `814927ee`. It has gaps around 18:33:56–18:34:07 and 18:42:22–30. We did not fill gaps with low-rate samples. Different routes, speed mix, visibility and live tuning preclude a causal before/after result. No verified “last known good” drive was established.
- The capture checked valid CAN and message health, vehicle/control/output/controls-state ages ≤60 ms and model age ≤150 ms. Merge in order by increasing car-state monotonic time, use the first geometry row per advancing frame ID, interpolate the recorded lines, path **and edges** with the pinned v37 `lane_geometry` at 0.70 for both drives. Weight a frame by time to the next image EOF only for consecutive IDs and 30–70 ms spacing. No weight for the final frame or a gap. Weighted quantile is the first sorted value reaching the requested cumulative weight. Exposures are correlated within a road segment. A frame count is not an independent trial count.
- **G, ordinary geometry** requires `latActive`, Drive, 2–35 m/s, no steering press, brake, gas, fault, blinker, blind spot, lane change or model turn, calibrated and valid localization/roll, valid sampled plan/pedal field, both probabilities ≥0.70, valid two-line fit and no reported selected wide side. It permits conflicting path and large offsets to avoid measuring only successful corrections. **H, high confidence** adds `clear_midpoint` and both probabilities ≥0.90. Neither condition demands a correction. The earlier unweighted summary had 3,880 G and 1,990 H frames. The consecutive-frame rule removes one from each.
- **E, observable midpoint opportunity** adds clear geometry to G, no opening, consistent or crossing path, model age ≤0.10, absolute offset and far bias ≤0.50, the turn and independent-boundary conditions in section 3, and a valid, no-junction health report aged [0,1.5) at ≥5 m/s. Below 5 require no wide evidence, moving and ≥0.15 offset. Use only reports already published at that sample. **E10** also requires `abs(x)>0.10`. These are pre-confirmation estimates. The capture omits the health report's onroad bit, exact cached timer, every control-cycle verification and some internal state. The traffic approximation omits continuation below 0.15. No exact per-tick eligibility percentage is recoverable.
- Steering status is sampled once per distinct publication with age 0–0.30 s. `controlsd.py:809–878,1002` publishes before the new steering calculation. `PR:1225–1329` maintains cumulative counters and only the **last** run and reset. Publications are event-dependent. Their frequency cannot be treated as duty cycle.

### 5.2 Position error and time in band

All errors in cm. Positive signed values are vehicle-left. The largest observation is the largest **accepted fit**.

| Drive / filter | Frames | Seconds | Mean abs | Median abs | P95 abs | Max abs | Mean signed | Median signed | Left / right time % |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| v37 G | 3,879 | 194.15 | 14.12 | 12.46 | 32.59 | 73.92 | +10.21 | +11.10 | 81.03 / 18.97 |
| v37 H | 1,989 | 99.46 | 12.59 | 11.24 | 28.93 | 60.52 | +9.90 | +10.02 | 82.74 / 17.26 |
| v37 E | 3,314 | 165.90 | 13.81 | 12.76 | 31.24 | 46.25 | +11.20 | +11.80 | 84.22 / 15.78 |
| v36 G | 12,042 | 602.18 | 11.21 | 9.96 | 27.34 | 81.80 | +6.69 | +7.80 | 74.48 / 25.52 |
| v36 H | 9,086 | 454.43 | 10.10 | 9.44 | 22.38 | 48.69 | +6.02 | +7.49 | 74.76 / 25.24 |
| v36 E | 10,479 | 524.10 | 10.74 | 9.93 | 25.09 | 48.69 | +6.67 | +8.06 | 75.83 / 24.17 |

| Drive / filter | ≤5 cm | ≤10 cm | ≤15 cm | ≤20 cm | ≤30 cm |
|---|---:|---:|---:|---:|---:|
| v37 G | 37.51 s (19.32%) | 77.12 (39.72%) | 114.44 (58.94%) | 147.06 (75.75%) | 180.13 (92.78%) |
| v37 H | 22.46 s (22.58%) | 44.73 (44.97%) | 63.86 (64.21%) | 79.58 (80.01%) | 95.09 (95.61%) |
| v36 G | 155.79 s (25.87%) | 302.58 (50.25%) | 450.98 (74.89%) | 531.32 (88.23%) | 579.74 (96.27%) |
| v36 H | 125.00 s (27.51%) | 242.05 (53.26%) | 361.38 (79.52%) | 417.76 (91.93%) | 447.99 (98.58%) |

v37 G spent 157.31 s left and 36.84 s right. H had **652** frames ≥15 cm left versus **59** right. The corresponding v36 H counts were 1,495 and 364. As a coordinate sensitivity calculation, subtracting 4 cm from the **same retained v37 fits** changes G mean signed error to +6.21 and absolute mean to 11.93, H to +5.90 and 10.29. It cannot remove the estimated bias. This calculation leaves selection and commands unchanged and does not validate a different camera calibration.

**Selection risk is large.** v37 has 736.90 weighted seconds of lateral-active Drive at ≥2 m/s. G covers 26.3% and H 13.5%. Of 14,739 active Drive frames at these speeds before the ordinary exclusions, 9,864 had `weak_lines` under the replayed geometry rule, which includes excessive uncertainty. Position during those frames is unavailable at the chosen evidence standard. v36 G covers 602.18 of 1,629.31 s. Restricting attention to confirmed trim would conceal many failures to acquire.

### 5.3 Curve tracking

Bins use the **absolute near lane curvature**, estimated from the same five-point fit, independent of the command. Cells contain **seconds / mean absolute offset / P95 absolute offset**, in s / cm / cm. A dash indicates no samples. Curvature thresholds are analytical bins. A noisy short fit, changed lane identity or construction shift can move a sample between bins.

| Drive and speed (m/s) | ≤0.0005 m⁻¹ | >0.0005 to 0.0015 | >0.0015 |
|---|---:|---:|---:|
| v37 [2,5) | 1.70 / 9.76 / 13.71 | 1.08 / 7.26 / 15.84 | — |
| v37 [5,12) | 21.23 / 11.76 / 24.06 | 2.05 / 28.06 / 43.76 | 2.10 / 41.42 / 71.52 |
| v37 [12,22) | 153.07 / 13.41 / 30.09 | 7.52 / 17.90 / 40.53 | 5.42 / 25.24 / 57.63 |
| v37 [22,35] | — | — | — |
| v36 [2,5) | 5.01 / 10.04 / 16.07 | 0.96 / 23.15 / 30.18 | — |
| v36 [5,12) | 34.28 / 10.79 / 28.53 | 5.63 / 10.18 / 18.42 | 4.11 / 11.29 / 19.67 |
| v36 [12,22) | 281.53 / 10.90 / 26.07 | 49.62 / 10.78 / 29.27 | 20.04 / 22.47 / 51.65 |
| v36 [22,35] | 180.02 / 10.00 / 19.76 | 20.99 / 16.62 / 44.14 | — |

For `abs(k_lane)>0.0005`, v37 leftward curves totaled 7.29 s with mean absolute error 28.38 cm (signed +28.16), rightward 10.88 s with 19.94 cm (signed −5.47). v36 leftward 31.45 s / 22.35 cm (+20.96), rightward 69.90 s / 10.83 cm (−3.64). This imbalance suggests checking inside bias, alignment and lane identity on matched turns. Short, unequal exposures and no matched route prevent a directional controller verdict. v37 G peaked at 21.68 m/s. Earlier freeway data cannot validate v37 at ≥22.


### 5.4 Midpoint exposure, latency and interruptions

A nonzero midpoint tick is counted at the **requested trim** stage before host clipping or actuator delivery. Choosing the reference, having sufficient evidence, requesting torque and moving closer are four different events.

| Recorded counter or estimate | v37 | v36 |
|---|---:|---:|
| Nonzero two-line ticks | 3,414 | 14,247 |
| Of which midpoint, excluding fallback | 3,311 (33.11 nominal s) | 12,675 (126.75 s) |
| Single / selected wide / outside-exception ticks | 0 / 0 / 0 | 0 / 0 / 0 |
| E exposure | 165.90 s | 524.10 s |
| Total midpoint seconds / E as an approximate upper comparison | 19.96% | 24.18% |
| Time allocation using adjacent status publications | **~19.8%** | **~24.0%** |
| Aligned inward increment on E frames, counting unreadable frames as no detection | 31.50 s (19.0%) | 122.35 s (23.3%) |
| Same check beyond 10 cm (E10) | 31.16 / 101.66 s (30.6%) | 108.82 / 260.04 s (41.8%) |
| Midpoint ticks as share of all two-line correction ticks | 97.0% | 89.0% |

For each cumulative counter increment, find the frame at or immediately before the earlier publication and include frames up to the later publication. Allocate the increment in proportion to the fraction in E. In v37, 3,158 ticks fell in all-E intervals and all 3,311 in intervals with some E. The allocation is about 3,282 ticks. In v36 the analogous numbers are 12,120 / 12,675 / 12,602. Different time bases and acquisition phase prevent these estimates from establishing rigorous bounds. v37 status showed 544 publications with midpoint selected and no trim versus 95 with midpoint and trim. Only 5 showed active model-reference trim. Dividing these publication counts would bias the estimate. The 41 v37 city rise adjustments and zero city release adjustments are distinct from the 31 successful pending-release checks and zero reported misses through run 104.

**Command-based latency.** On each geometry frame take the median of ≥2 distinct same-frame commands 14–52 ms after model publication, each following the preceding same-frame command by >5 and <16 ms, authorized by the Toyota request bit, ordinary controls, matching `controlsState.desiredCurvature` and `carControl.actuators.curvature`, and `abs(Δk) max(v,1)² < 5×0.009` to reject likely full jerk-limit steps. Define `a_extra=(k_CC−k_model)v²` and a detection as `sign(x) a_extra>0.00001`. This is an observable net change. It can include path support or partial clipping and can miss brief commands. It does not identify the reference on its own.

Split E frames at missing IDs, sign changes or falling below 10 cm. Require ≥8 consecutive frames and ≥80% readable. Of **59** v37 candidate episodes, **58** met coverage, **38** had an inward detection and **20** ended with none observed. All 38 also contained a same-side logged run start. First-detection delay from first eligible image had **median 0.404 s, P95 1.247 s** among responders. Median detected time per responsive episode was 0.488 s, possibly interrupted. With ≥13 consecutive frames, 34/45 responded. With ≥21, 27/31 did. For v36, 105/149 readable eight-frame episodes responded, median 0.388 s and P95 0.706 s, 18 already detected at the first frame. The corresponding v37 count at the first frame was zero. Delays use image times, with roughly one frame of resolution, conditioned on opportunity. Lost eligibility, short segments and crossing the 10 cm threshold after a ramp has already started complicate interpretation.

**Completed ordinary runs.** `PR:1269–1307` ends a run on no ordinary trim, direction change, changed reference or a control gap >30 ms. v37 counted 104 completed runs. The latest-record field recovered **88 distinct endings**, totaling 3,153 ticks. The other 16 reasons are unavailable. Median duration 0.135 s, P95 1.39 s, max 2.82 s. **51/88** were shorter than 0.20 s. Absolute peak supplemental acceleration per observed run had median 0.00677, P95 0.06529 and maximum 0.11330 m/s². 84 began left and 4 right. Among 84 with an end fit, 46 had lower absolute error at cutoff. The comparable v36 records captured 276 of 379, median 0.16 s and median absolute peak 0.00762. Run statistics use ordinary sample quantiles with interpolation.

| Observed end reason | v37 n / 88 | v36 n / 276 | Meaning |
|---|---:|---:|---|
| Limited feedback, pending step | 31 | 147 | Older packet exact, newer pending change too large for the aligned exception |
| Limited feedback, inexact pair / sustained lag | 1 / 1 | 6 / 0 | Missing exact history or lag ≥0.10 s |
| Confirming | 30 | 56 | Previous evidence no longer sufficient. This label alone cannot identify which check failed. |
| Waiting for path bias | 17 | 37 | Effective bias and trim have reached zero. On midpoint this can be heading discount even when offset is nonzero. |
| Midpoint exit / entry | 4 / 0 | 9 / 2 | Reference transition |
| Weak lines / unavailable geometry | 2 / 2 | 7 / 5 | Invalidated evidence |
| Centered or recovering / speed / driver | 0 / 0 / 0 | 10 / 1 / 1 | Other observed releases |

For all **31** v37 pending-step endings the earlier target equaled the returned command. Absolute difference to the pending integer command was **16–59 units, median 32**. Fifteen same-sign increases, twelve same-sign reductions and four zero/sign transitions were involved. A blanket rise cap would miss the latter two groups. Of 374 evidence resets recorded in the cumulative counter, many never led to a nonzero run. Among 3,516 distinct v37 status samples, gate counts included weak lines 2,150, changing width 212, limited feedback 156, geometry unavailable 144, turn 24, unpaired feedback 19, path crossing 17, steering feedback 12, excessive lane offset 10 and feedback timeout 1. These counts describe sampled conditions. Multiple publications can cover a single event.

### 5.5 Steering, opposition and achieved response

**Measured demand versus response proxies.** Same-frame, time-weighted, in m/s². `a_des` uses the latest controls-state desired curvature, `a_wheel` the calibrated steering/vehicle-model estimate, `a_yaw=v×angularVelocityCalibrated.z` when valid. Positive is right. Yaw rate times speed is a kinematic cross-check affected by timing, sideslip and sensor filtering. No directly measured tire force or ground-truth lateral acceleration was available.

| Cohort | Mean abs base | Mean abs desired | Mean abs wheel | Mean abs yaw | Signed desired−wheel | MAE / P95 abs desired−wheel | MAE / P95 abs desired−yaw |
|---|---:|---:|---:|---:|---:|---:|---:|
| v37 G | 0.0983 | 0.1001 | 0.0868 | 0.0849 | −0.0020 | 0.0345 / 0.0926 | 0.0506 / 0.1331 |
| v37 H | 0.0766 | 0.0798 | 0.0617 | 0.0577 | −0.0007 | 0.0335 / 0.0841 | 0.0484 / 0.1155 |
| v36 G | 0.1267 | 0.1297 | 0.1186 | 0.1208 | −0.0010 | 0.0315 / 0.0803 | 0.0496 / 0.1208 |
| v36 H | 0.1226 | 0.1265 | 0.1164 | 0.1199 | +0.0007 | 0.0297 / 0.0760 | 0.0490 / 0.1323 |

The v37 G same-time wheel error RMS was 0.0459 and peak 0.2785. Average absolute `(k_lane−k_wheel)v²` was 0.0573, P95 0.1519. Neither metric time-shifts signals to optimize the outcome. Wheel and yaw proxies correlated 0.985 in G. Both can disagree with lateral displacement while heading evolves.

**Where the base dominates.** For H frames ≥15 cm off center, use the aligned same-frame method above. “Outward” here compares sign to the correction relative to straight ahead. A turn or existing return heading may require that sign.

| v37 | Frames | Readable | Inward extra | ≥0.01 m/s² inward | Outward extra | Inward extra against opposing base | Combined still opposing | Of those, heading returning |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Left of center | 652 | 616 | 411 | 305 | 0 | 191 | 127 | 123 |
| Right of center | 59 | 55 | 28 | 17 | 0 | 18 | 13 | 13 |

Over all E, 3,182 frames were readable, 630 had inward extra, 307 of those opposed base and 213 still had opposing total curvature. In 209 of the 213 the slope already pointed toward center (`xh<0`). Thus the model **can** outweigh trim, but labeling every such frame a fight would misdiagnose recovery. Only four had the opposing total without that favorable heading. Compare with the no-detection episodes and time lost to interruptions before attributing the bias solely to authority.

**Toyota packet measurements.** Count each advancing `carOutput` stamp once, compare its integer mapped target and returned command. “Active” requires Drive, `latActive` and ≥2 m/s. Ordinary packet sample adds the ordinary driving exclusions and localization, with frame subsets G, H and E as above. The last row selects E frames with observed inward addition, so it favors successful delivery.

| v37 sample | Packets | Bit off | Mapped / returned at ±1500 | Any target error | Error >15 | P95 / max abs error | Current request vs older return >15 |
|---|---:|---:|---:|---:|---:|---:|---:|
| Active, including maneuvers | 73,044 | 32 | 758 / 236 | 12,980 | 7,459 | 48 / 1,680 | 16,318 |
| Ordinary packet sample | 55,221 | 0 | 47 / 8 | 8,162 | 4,068 | 26 / 1,260 | 10,653 |
| G | 19,218 | 0 | 0 / 0 | 1,765 | 825 | 12 / 276 | 2,411 |
| H | 9,836 | 0 | 0 / 0 | 390 | 167 | 0 / 276 | 603 |
| E | 16,422 | 0 | 0 / 0 | 1,268 | 548 | 8 / 276 | 1,759 |
| E with inward addition | 3,122 | 0 | 0 / 0 | 7 | 5 | 0 / 34 | 49 |

No steering fault was observed in the active packet sample. It includes 1,555 driver-pressed packets. In G, largest absolute target was 1,263 and return 1,234. In E with inward addition both peaked at 507. The **full-scale** limit was not the dominant constraint on those corrections. In the broader ordinary sample, 6,001 adjacent absolute-magnitude steps equaled +15 and 2,259 equaled −25 with output intervals <15 ms. An exact step size does not prove clipping. Reported PID saturation duration, Panda rejection count and EPS acceptance rate are unavailable. The rightmost column shows why comparing different command generations exaggerates apparent rejection.


### 5.6 Did the car return to center?

Use run starts from fresh last-run records, convert monotonic to capture time, take the closest fit at 0/1/3 s within 61 ms. Require ≥59 consecutive good frames to ≥2.95 s, choose starts ≥3 s apart. Then require >290 valid Drive and lateral-active ticks spanning the interval with endpoints within 23 ms, no inter-tick gap ≥40 ms and no signal, driver press, blind spot, pedal or steering fault. Ten v37 windows passed the camera test. Runs 73 and 78 failed the tick test. The eight retained windows can contain restarts, different trims and natural model recovery. Extend each while valid up to 6 s (≥96 valid control samples/s, same gap and endpoint checks). The extended portions can overlap. The first hit is the first sample inside ±10 cm. Settling is the first start of an uninterrupted ≥0.50 s inside that band. Overshoot is the peak on the opposite side. Count alternating crossings beyond ±5 cm to reject zero noise.

| v37 start | First trim s | Signed cm at 0 / 1 / 3 / 4 s | First hit / settled s | Max overshoot cm | Follow-up s |
|---|---:|---|---|---:|---:|
| 19:23:58.434 | 0.82 | −23.8 / −13.1 / +3.5 / +0.8 | 1.26 / 1.26 | 4.5 | 5.75 |
| 19:25:29.294 | 2.82 | +15.1 / +18.7 / +11.5 / +4.6 | 3.15 / 3.15 | 2.7 | 6.00 |
| 19:25:38.394 | 0.06 | +14.8 / +9.4 / +6.1 / +2.3 | 0.70 / 2.30 | 0 | 6.00 |
| 19:33:13.345 | 2.45 | +28.4 / +34.4 / +16.5 / +2.6 | 3.34 / 3.34 | 3.6 | 6.00 |
| 19:33:23.445 | 0.11 | +11.4 / +2.8 / −6.1 / −4.9 | 0.10 / 0.10 | 13.7 | 5.60 |
| 19:36:03.244 | 0.11 | +22.4 / +21.0 / +16.7 / +11.9 | 3.80 / — | 0 | 6.00 |
| 19:36:06.344 | 0.05 | +15.7 / +11.9 / +11.3 / — | 0.70 / — | 0 | 3.50 |
| 19:38:42.204 | 0.95 | +15.9 / +17.3 / +12.6 / — | — / — | 0 | 3.34 |

- **v37** median absolute offset 15.81 → 15.18 → 11.39 cm at 0/1/3 s. Five of eight closer at 1 s, eight of eight at 3 s, three of eight within 10 cm by the 3 s sample. Seven hit the band (conditional median 1.26 s), five settled (conditional median 2.30 s), one overshot by >10 cm, none crossed the opposite 5 cm threshold twice. Seven began left. Six already had a returning heading. Both initially non-returning cases worsened at one second and were still outside 10 cm at three.
- **v36** 33/47 closer at 3 s, 20/47 within 10 cm, 44 first hits (median 1.72 s), 31 settled (median 2.40 s), six overshoots >5 cm including two >10 cm, maximum 16.4 cm, one window with ≥2 reversals. Censoring and selection of uninterrupted, well-observed windows favor cleaner recoveries. No sustained oscillation spectrum, damping ratio or reliable settling-time distribution can be inferred from these samples.

### 5.7 Specific cases to review first

| Local time | Recorded sequence | Interpretation and limits |
|---|---|---|
| 19:26:47.245, 37–39 mph, right bend | Run 7 began 23.8 cm left, 25.7 at cutoff after 0.76 s, 23.1 at +1 s. Both lines about 94%. Two paced rises. Total requested acceleration 0.247 → 0.263 → 0.286. Target −367, return −367, pending −417, next return −382. The post-cut request fell to roughly −298. | Total passed the **0.25** pacing check before the 50-unit increase. Toyota allowed 15 and centering stopped on `pending_step`. No clean 3 s window. This demonstrates a threshold interaction without needing weak paint or full torque saturation. |
| 19:30:51–57, 21 mph, construction | A yellow line ended, a different pair appeared, right blind spot cleared. At frame 10484, 19:30:53.392, stripe projection at 8.89 m puts the midpoint 67.1 cm to camera right versus raw model 67.7. Frame 10494 at 7.62 m gives 48.2 vs 46.4 cm. At :53.792 near fit about +70 cm, probabilities 88/87%. By :56.6 about +8 cm. | The >50 cm gate rejects supplemental trim. The base already turned right, wheel about −8°. The selected paint agrees locally in these two frames. The identity of the intended corridor through the shift remains uncertain. Earlier frame 10444 gives −5.9 vs +15.0 cm, a caution against generalizing. |
| 19:33:13.345, 33 mph, run 31 | Right trim 2.45 s, peak 0.1133 m/s², ended on sustained limit. At onset and +0.8 s normalized request scaled to CAN units −292 → −435, return −295 → −432, wheel −4.05° → −5.02°, wheel estimate +0.016 → +0.071 m/s². Heading started closing near +1.5 s. By +2 s the model requested left while the combined request still turned right. | Offset initially **grew by 6 cm** despite the delivered rightward change. This case was not fixed by city pacing. Its counters did not advance. Frame 13298 at about 7.1 m gave paint/model centers about 25/31 cm right, frame 13338 at 9.9 m about 1/5 cm. Double-yellow stripe selection matters. |
| 19:35:22–27, 38–41 mph | Runs 33/35/36/38/39 ended on pending steps of +41, −32, +23, −32 and −31. Weaker probability about 84–89%. Run 33 lasted 1.26 s and ended at +32.4 cm. Run 38 lasted 0.98 s and reached 0.035 m/s². | The 70% floor supports measurement. The 90% city rule can drop out. Some steps also fail release, magnitude or direction checks. The separate 19:36:13–20 right blind-spot interval is excluded from G. |
| 19:37:50–19:39:03 | Paint repeatedly fell below 70%, with a return from ~20 to 10–12 cm left followed by renewed drift. Run 91 at 22 mph started +22.6 cm and ended +20.0 after 1.05 s on a pending release from −85 to −44. | 22 **mph** is 9.8 m/s, below the 12 m/s city pacing floor. No single speed threshold accounts for the full complaint. |

The two reviewed road stills and local calibrated stripe projections support the direction of some large errors. They cannot establish actual tire contact. The camera frame is shared with the perception stack. Neither the lane estimate nor the image projection is an independent surveyed reference.

**Was a reactivation responsible?** There were 12 observed v37 `latActive` rising edges, at 0.32–0.39 m/s. None of the 652 H frames ≥15 cm left occurred in the first 5 s after an edge. Within 10 s there were 110. Run 31 began 16.67 s after an edge, run 85 after 96.61 s. The integral persistence in section 4 deserves a transition test, but the timing weakens an immediate re-entry explanation for the sustained left bias. The ordinary capture did not include PID I on every tick.

## 6. Left and right symmetry

### 6.1 Historical signed-unwind defect

[Original StarPilot torque controller at `4a553da9ac22a14e34513c011aed04c1e93b4619`](https://github.com/StarPilotHQ/StarPilot/blob/4a553da9ac22a14e34513c011aed04c1e93b4619/selfdrive/controls/lib/latcontrol_torque.py#L284-L290), lines 52–53, 287–290 and 597–598, used the signed derivative of the lateral-acceleration setpoint. It classified a sufficiently fast decrease as unwind near zero and froze the integral. A negative turn **entering** has a negative derivative too. Leaving a negative turn gives a positive derivative. Equal and opposite motions therefore took different branches.

```python
# Historical predicate, equivalent notation
old = (current - previous) / dt < -1.0 and abs(current) < 0.3
# Magnitude predicate
fixed = (abs(current) - abs(previous)) / dt < -1.0 and abs(current) < 0.3
```

Local `selfdrive/toad_modeld/starpilot_response.py` at `a4311498:104,127` carried the signed test. `90bbb9c9:104–105,128` uses magnitude. Current lines 139–141 and 171 retain that fix. I evaluated the parsed `unwinding` expressions from all three local revisions at 10 ms. Each pair below is the positive example followed by its exact sign reflection.

| Setpoint change, m/s² | Original pair | Corrected pair at both later revisions |
|---|---|---|
| +0.10 → +0.25, entry | false / true | false / false |
| +0.25 → +0.10, exit | true / false | true / true |
| +0.10 → −0.10, same-magnitude reversal | true / false | false / false |
| +0.10 → 0 | true / false | true / true |

**Applicability matters.** Since `073c22f3` this Camry uses CT, whose PI freeze has no such derivative term. CT's separate `CurveExit` projects prior curvature, acceleration and torque onto the current turn direction. Fixing the historical file again would leave the active Camry path unchanged.

Current StarPilot stable is policy-specific. [Corolla policy lines 164–165 and 387–388](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/corolla_tss2_policy.py#L164-L166) use magnitude. [Upstream regression lines 17–35](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/tests/test_unwind_direction.py#L17-L35) exercise G70, GV70, Corolla TSS2 and Ioniq 6. [HKG-shaped policy lines 123,143](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/hkg_torque_policy.py#L123-L146) still use the signed derivative. [GenericTorquePolicy lines 21–25,48–81](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/generic_torque_policy.py#L21-L81) inherits and calls that implementation. [Controller selection lines 71–115,131–192,226–232](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/controller_selection.py#L131-L192) can resolve eligible unlisted torque platforms to generic. The four-platform test does not certify every policy. No actual stable Camry controller selection or torque trace was supplied.

### 6.2 Direction audit of the active path

| Calculation | Result under physical reflection | Remaining risk |
|---|---|---|
| Camera and lane fit | Swap inner and outer lines, probabilities, stds and road edges, reflect lateral positions around the vehicle, negate heading, yaw and curvature. With camera translation `c=0.04`, raw point reflection is `y′=−y−2c`. The fitted intercept, slope, quadratic, path bias and curvature then negate. | Blindly negating raw pixels or raw `y` produces an 8 cm pair residual. Actual mount yaw, calibration, roadway and network prediction need not mirror. |
| Midpoint, path and confidence | Min/max and width tests treat either lower-confidence side equally. The “asymmetric” uncertainty allowance searches **either** precise line. `xb`, `xk`, boundary ratios, `−sign(x)h`, closing distance, growth and outside margin are invariant. Direction and signed trim negate. | Strict sign tests at zero can classify tiny quantization residues differently. An inside and outside offset on the **same** bend are intentionally different. |
| Single line, road edges and chosen side | Flip paint sign and near/far edge indices. Positive correction moves away from a left marking, positive gesture torque selects the left side. Minimum gap, shift magnitude, gesture times and mirrored shifted biases are invariant. | Different blind-spot inputs, road-edge uncertainty or stripe quality change eligibility. A single-line tie is excluded by disjoint probability limits. |
| Host and PI | Negate angle, learned angle offset, roll, lateral acceleration offset, wheel torque, base and retained integral together. Roll-shifted limits, proportional, friction, clipping and anti-windup mirror. Gains and delay are scalar. | A fixed nonzero learned offset, gravity bias, unequal steering friction or residual I breaks the test's zero-state assumptions. Vehicle measurements must be reviewed independently. |
| Exit, rebound and override | Turn projection negates the relevant signs together. Magnitude checks, sign products, aligned driver hold and return ramp are symmetric. Zero target disables exit damping. | One direction can cross thresholds first as a result of input history. |
| Feedback, pacing, CAN | Error tests are absolute, exact checks use signed equality, rise/release compare magnitudes on the same sign, and rounding is odd for exact negation. Toyota's positive and negative rate branches map to each other, including zero. | Rise and release limits differ, as intended. This is not an intrinsic preference for left. Timing, quantization, signs near zero and EPS response still matter. |

### 6.3 Mirrored regression results

**Synthetic, active components.** Script in section 11. Each pair re-runs PR, the host clip, CT including feedback-dependent smoothing, city pacing and Toyota's software torque limiter for 1,100 ticks in each direction. There are **60 mirrored pairs, 132,000 computed control ticks**, across six geometry variants. No model inference, full vehicle dynamics, bus or EPS. Prescribe a fixed 22 cm error and wheel curvature delayed 250 ms behind base. Treat previous sent torque as motor torque. These choices stress the decision logic under prescribed motion. The mirror test checks the entire trace, including changes in flags.

At 100 Hz, tick ranges [0,100), [100,200), [200,350), [350,450), [450,550), [550,1050), [1050,1100) are approach, entry, hold, exit, straight, positive-to-negative S and finish. Each sign pair mirrors both curvature and vehicle offset. The “inside” case begins with the offset opposing base. Signs swap relative to the bend during the S. The table gives **nonzero requested trim ticks** in each selected phase, inside / outside, with float32 lateral coordinates, outward slope ±0.003 and a 2 cm agreeing path bias. Every mirrored pair in this table matched, including the flags.

| Speed | Peak abs k | Entry /100 | Hold /150 | Exit /100 | S /500 | Peak abs trim m/s² inside / outside |
|---:|---:|---:|---:|---:|---:|---:|
| 4 | 0.00100 | 100 / 100 | 150 / 150 | 100 / 100 | 500 / 500 | 0.024 / 0.024 |
| 16 | 0.00085 | 61 / 100 | 140 / 150 | 100 / 100 | 488 / 456 | 0.0732 / 0.1200 |
| 16 | 0.00300 | 11 / 22 | 20 / 0 | 38 / 15 | 79 / 110 | 0.03945 / 0.03945 |
| 16 | 0.00500 | 6 / 6 | 0 / 0 | 3 / 0 | 6 / 9 | 0.03945 / 0.03945 |
| 30 | 0.00090 | 6 / 18 | 100 / 0 | 38 / 25 | 105 / 171 | 0.0658 / 0.0459 |

In that suite maximum normalized steering reflection residual was ≤4.45×10⁻¹⁶ and returned integer residual zero. The 16 m/s, 0.005 test opened the curve-exit countersteer window on 10 / 13 ticks even though sustained midpoint trim was vetoed. A mirror pass can include failure to correct in **both** directions.

**Boundary counterexamples.** Float32 below applies to the synthetic lateral samples only. “Full pass” requires max absolute numeric pair sum ≤10⁻⁸ for requested extra acceleration, desired acceleration, steer, returned CAN and I, and identical feedback, tracking, clipping and exit flags. Each row has ten pairs.

| Mode | Path bias / slope | Full pass | Pairs with different returned CAN | Largest abs pair sum, CAN units |
|---|---|---:|---:|---:|
| `wiretiltsupport` | 2 cm / 0.003 | 10 | 0 | 0 |
| `wiretilt` | zero / 0.003 | 2 | 6 | 167 |
| `wiresupport` | 2 cm / zero | 4 | 6 | 81 |
| `wire` | zero / zero | 0 | 7 | 269 |
| `support`, double | 2 cm / zero | 8 | 2 | 17 |
| `neutral`, double | zero / zero | 2 | 6 | 193 |

Two mechanisms were traced.

1. `PR:499–508,1331–1356` uses a strict sign product for consistency. The conditional midpoint itself admits `path_crossing`, while the model smoothing and city pacing conditions require the original `consistent` classification. In `wiretilt` at 16 m/s, peak 0.00085, inside case, tick 110 classified far biases about −3.0×10⁻⁸ and +1.5×10⁻⁹ m differently. At tick 355 the paired normalized steering values were +0.15331 and −0.16382. At 356 one branch hit `pending_step` and discarded trim.
2. `PR:356–360,379–387` keys traffic taper and faster release to `closing_distance>0`. In the 4 m/s inside `wire` case at tick 185, both fitted slopes rounded to −6.81×10⁻⁹ instead of opposite signs. Only one branch counted as returning. In `wiresupport` the 16 m/s inside case also showed different release rates despite matching path classifications.

**Counterfactual geometry check on recorded inputs.** Refit raw lines, path and road edges after `float32(−y−0.08)` and swapping sides, probabilities and stds. Across 23,588 v37 and 41,874 v36 frames there were zero changes in validity, condition, clear midpoint, strong corridor or stable shape. In 4,688 and 17,425 mutually valid fits respectively there were zero slope or far bias sign failures. Maximum absolute reflected intercept residual was 6.29×10⁻⁸ m and 7.63×10⁻⁸ m respectively (rounded up). This tests geometry only. It neither reruns the network on mirrored imagery nor simulates the steering history. The synthetic discontinuities are reproducible and worth testing, but were not present in these recorded fits.

## 7. StarPilot comparison

**Upstream verified** · [StarPilotHQ/StarPilot `ca8a590ed6604506f637db6b032aae300d2e7d1f`](https://github.com/StarPilotHQ/StarPilot/tree/ca8a590ed6604506f637db6b032aae300d2e7d1f). Both HEAD and `refs/heads/stable` resolved to this revision on 20 December 2026 at 06:09:59 UTC. The comparison uses this source and RagePilot `ba6f6a52`. This repository's Git remote named `upstream` points to FrogPilot, so it is not the StarPilot reference.

### 7.1 What stable actually computes

- [Host and settings, `lane_runtime.py:14–124`](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/lane_runtime.py#L14-L124). Enabled is opt-in. Nominal settings are offset 0 (allowed ±0.30), E2E authority 0.5 (0–1), pause on signal, strength 1.5 (0.5–3). Require healthy and fresh car state, selfdrive state, model and vehicle parameters within 2.5 nominal source periods, no CAN timeout and valid time. A >50 ms host gap is a discontinuity. [`controlsd.py:214–221,761–827`](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/selfdrive/controls/controlsd.py#L761-L827) provides the current base, driver/axis state, measured curvature and available delay, applies common rate and curvature limits, recomputes a comparable baseline, then calls `guard_applied` on the actual incremental curvature. Body prediction and a specific hybrid Camry highway damping option depend on host configuration.
- [Path term, `lane_centering.py:23–46,182–258`](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/lane_centering.py#L182-L258). Minimum 5 m/s. Per-line probability ≥0.60, std ≤0.30. At `L=clip(v,8,35)` use midpoint of qualified lines (width 2.6–4.8) plus offset bounded to `min(0.30,max(0,width/2−1.10))`. Let `e=target_y−model_y`. Subtract a 0.08 deadband in magnitude, or a tracked single-line std clamped 0.04–0.08. With path std ≤0.35, scale residual by `1−authority×clip((abs(e)−0.15)/0.35,0,1)`. Raw curvature is twice the scaled signed residual divided by L². Clip raw to ±0.004, multiply by 0.30 and strength, cap at ±0.0012. [`lane_tracking.py:15–21,59–203`](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/lane_tracking.py#L15-L21) also supports single-line spacing, default 1.7, width expiry 5 s or 75 m, source gap 0.15 s and path disagreement cap 0.8.
- [Position term, `lane_centering.py:438–500`](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/lane_centering.py#L438-L500). With measured curvature, delay and valid tracking target, use near position error `x_s`. Acquire beyond `max(0.08,min(0.20,2×max_line_std))` for 0.5 s, then operate on signed residual beyond 0.08. Compare measured curvature with the delayed interval between nominal and corrected commands. Permit integration if the projected tracking error does not reinforce the residual or its magnitude is ≤0.10 m/s². The rate is `clip(0.5×residual×weight×strength/1.5,−0.10,+0.10)` m/s³. Weight is the attenuated/raw ratio in magnitude, 1 when the unattenuated path correction is zero. Opposed path/position terms, opposed existing position trim or zero weight clear position state. Integrate into acceleration bounded by ±`0.0012v²`. Add this term divided by v² to the damped path target and clamp again. A centered predicted path can therefore still trigger position correction.
- [Tracking and clearance, `lane_clearance.py:57–90,139–235`](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/lane_clearance.py#L139-L235). Simulate 16 intervals over `clip(1.5v,8,35)` m, blending from measured curvature after delay over 0.20 s. Project spacing error onto the predicted change with `clip(−error·delta/(delta·delta),0,1)`, damp recovery if applicable and check actual squared error, with up to three tries halving the factor. When supplied, body dimensions enable additional road-edge envelope checks. [`lane_centering.py:275–282,318–378`](https://github.com/StarPilotHQ/StarPilot/blob/ca8a590ed6604506f637db6b032aae300d2e7d1f/openpilot/starpilot/lateral/lane_centering.py#L318-L378) damps same-direction mild-road reinforcement up to 80%. Optional centered highway attenuation reaches 75% on the path term. Approach the target with `1−exp(−dt/0.4)`, limit change to `1.0 dt/v²`. Unqualified-model and signal release decay with `exp(−dt/0.2)` while clearing the position term and history. Driver override, invalid activity and lane-change resets can drop it immediately.

RagePilot's distinctive choice is direct, conditionally independent geometric feedback with heading discount, explicit frame histories and Camry packet verification. StarPilot has a predictive test of spacing improvement and can accumulate a stronger sustained position term. Both use model perception and retain base curvature. Neither architecture establishes independent ground truth or a collision-free path.


### 7.2 Same-input controller experiments

**Synthetic reference controllers only.** Run `compare.py` in section 11. Same effective lane geometry, fixed vehicle position, 3.30 m width, samples every meter through 60 m, probabilities 0.96, line std 0.10, path std 0.10, offset setting zero, speed 30 m/s, 100 Hz calls, 20 Hz source, no driver, no signal, fresh valid data. Translate RagePilot input by −0.04 to compensate its known intercept convention. RagePilot has a synthetic matched constant 150-unit packet and the recorded 70% floor. Stable uses enabled lateral-only control, default strength/authority, measured curvature equal to base and 0.40 s delay. Its optional body/damping host settings are off. Each receives the feedback its API needs. No common vehicle, torque controller, final host guard or EPS is in this comparison.

“Overshoot” is how far the **predicted path** extends past the midpoint, independent of the current offset. Detection means absolute added acceleration >10⁻⁷. Times are zero-based tick timestamps. The 50th 10 ms call is at 490 ms. The 200th call is the nominal two-second observation.

| Offset / predicted overshoot | Stable first | v37 first | Stable added at 2 s | v37 added at 2 s |
|---|---:|---:|---:|---:|
| 15 cm / 0 | none | 350 ms | 0 | 0.04500 |
| 28 cm / 0 | 490 ms | 350 ms | 0.11240 | 0.04500 |
| 28 cm / 9 cm | none | 350 ms | 0 | 0.04500 |
| 28 cm / 12 cm | none | none | 0 | 0 |

All four mirrored with zero measured residual in both controllers. At 28 cm and zero overshoot, added acceleration at nominal 0.5 / 1 / 1.5 / 2 s was 0.00002 / 0.02254 / 0.06466 / 0.11240 for stable and 0.01425 / 0.03675 / 0.04500 / 0.04500 for v37. Stable’s 15 cm result is **uncertainty-dependent**. Reducing line std to 0.05 yields 0.03934 at two seconds. Std 0.10 or 0.15 yields zero. Its acquisition threshold at std 0.10 is 20 cm. At 9 cm overshoot stable's opposing path term blocks the position integrator and tracking guard limits the outward correction. At 12 cm the RagePilot clear-midpoint crossing test also vetoes.

| Opposing base at 28 cm, m/s² | Stable total at 2 s | v37 total at 2 s |
|---:|---:|---:|
| −0.04 | +0.0724 | +0.0050 |
| −0.08 | +0.0324 | −0.0350 |
| −0.12 | −0.0076 | −0.0750 |
| −0.16 | −0.0476 | −0.1150 |

**Curve and fallback extensions.** Same setup at 16 m/s with 28 cm fixed offset, 2 cm predicted same-side bias, outward slope 0.003 and mirrored ±0.003 m⁻¹ peak on the section 6 time grid. Cells are mean added m/s² toward the initial center during the named phase. Mirrored errors were zero here. The ideal feedback and lane construction differ from the torque-chain stress test.

| Initial relation | Controller | Entry | Hold | Exit | S |
|---|---|---:|---:|---:|---:|
| Inside, opposing base | Stable | 0.04929 | 0.09115 | 0.19670 | 0.30675 |
| Inside | v37 | 0.05948 | 0.10929 | 0.12000 | 0.06146 |
| Outside, reinforcing base | Stable | 0.06600 | 0.18723 | 0.29049 | 0.30718 |
| Outside | v37 | 0.02714 | 0 | 0.00131 | 0.05542 |

The fixed error lets stable approach `0.0012×16²=0.3072` m/s². RagePilot rejects sustained outside tightening here because the peak exceeds the 0.0025 outside limit. Greater persistence could improve convergence or produce more overshoot. These inputs cannot distinguish those outcomes.

At 30 m/s after 2 s of the 28 cm case, both drop to zero on driver override for 0.50 s. With both line probabilities instead reduced to 0.20 for 0.50 s, stable starts release at 0.10692 and retains 0.00923 at the end. RagePilot is zero throughout loss. At the 50th restored call the figures are 0.00267 and 0.01425. Stable smooths loss of support and v37 cancels immediately. This creates different risks during an ambiguous transition. Neither test represents a vehicle avoiding an obstacle.

**Verdict by criterion.** v37 acquires earlier under the specified conditions and can reject large uncertain tightening. Stable can overcome a larger opposed base after sustained evidence and has a stronger explicit prediction-and-clearance test. A faster first increment, more authority after two seconds and lower actual lane error are three different objectives. There is no measured basis here to declare an overall winner.

## 8. Fixed-input replay and post-v37 work

**Offline replay, separate from the road statistics.** Executed during this audit using the exact v36 and v37 recovery and CT files from Git, identical local CP, paired clip inputs and initial integral seeds, 100 Hz calls, recorded geometry, speed, live tune, roll, driver signals, wheel estimate and motor torque. Sample the health report only when its publication is no later than the telemetry tick. Simulate two ticks of command latency and the stock 15/25/350/1500 software limiter. Seed the first desired and sent values from the clip. Float32 command/return conversion is included. Supply the latest valid delay plus 0.10, defaulting to 0.42. The earlier workspace harness passed raw 0.32 on some rows and 0.42 on others. The corrected rerun preserved the v37 aggregate cuts, request ticks and >15 errors. It changed some smaller step and blocked-tick counts. Use the rerun below.

The simulated steering cannot alter the recorded next wheel angle, heading, driver response, lane evidence or future network predictions. Initialization is approximate. These windows were selected to stress known failures and include overlapping excerpts. Neither the tick count nor a repeat of the same incident is additional road mileage.

| Matched inputs, v36 → v37 | Control ticks | Feedback cuts | Nonzero trim ticks | Packet errors >15 | Largest returned step on changed clips |
|---|---:|---:|---:|---:|---:|
| 17 earlier clips | 22,716 | 60 → 49 | 3,818 → 4,049 | 886 → 855 | 25 → 25 |
| 9 latest clips, includes overlaps | 24,830 | 53 → 36 | 2,881 → 3,050 | 1,684 → 1,657 | 25 → 25 |
| All 26 | 47,546 | 113 → 85 | 6,699 → 7,099 | 2,570 → 2,512 | 25 → 25 |
| 7 latest after excluding `mbend` and `mclear` | 19,404 | 44 → 30 | 2,309 → 2,457 | 1,072 → 1,047 | 25 → 25 |

Here a cut is a completed run whose reason is `limited_feedback`. An exit step is the absolute signed request difference in units of 1500 on a nonzero-to-zero trim transition. v37 changed the requests or returns on 14/26 clips. Accumulated `sum(abs(a_trim)×0.01)` increased 1.5644 → 1.7011 m/s. This is an integral of requested magnitude, with no direction or vehicle response implied. Very large exits >100 units remained at 13.

- **Improvement.** In the prior 36 mph repeat `prepeat`, cuts fell 6 → 4, errors >15 fell 120 → 112 and largest exit 126.90 → 63.48. The original matched trace shows first run 0.02 → 1.96 s. In `mearly`, cuts fell 3 → 1 and largest exit 159.93 → 13.50.
- **Shared failure.** The prior 31 mph case at 18:37:30 did not improve. In `mmiddle`, which contains run 31, cuts remained 4, errors actually increased 48 → 57, and peak 100 ms output change grew 179 → 230. In `mswing`, despite cuts falling 3 → 1, errors increased 214 → 216 and exit 96.31 → 119.58. The observed 0.25 crossing remains relevant.
- **Regression.** In the prior 30 mph right-drift case `pr30`, cuts fell 2 → 0 but the largest exit increased **42.13 → 97.40**. Select by direction, response and release behavior together. The unmatched road samples in section 5 cannot assign causality to this change.

### Candidate evidence after v37, without a deployed change

Two already-existing offline variants were rerun using the same corrected harness. The table is against **v37** on the 26 clips. No candidate was written into the repository or installed.

| Variant | Changed clips | Cuts | Trim ticks | Error >15 | Exit steps >100 | Integral of abs trim |
|---|---:|---:|---:|---:|---:|---:|
| Current v37 | — | 85 | 7,099 | 2,512 | 13 | 1.7011 |
| `strong`, both special targets 0.12 | 11 | 86 | 7,092 | 2,547 | 15 | 1.9314 |
| `v38`, qualified continuation | 3 | 81 | 7,155 | 2,505 | 12 | 1.7515 |

The higher-cap variant raised the previous repeat's largest exit from 63.48 to 192.75 and a freeway exit from 105.30 to 174.51. It made no output difference on `mmiddle`. This tests the concern about conservative authority directly. Removing both special caps increased integrated demand while worsening several delivery measures. It cannot tell us how a responsive vehicle would settle.

The lab-only `v38` source changes the version tag, adds growth-only continuation and counter/status fields to PR, passes a centering-limit flag from controlsd and includes it in CT's I freeze. At 70–<90% confidence, keep the other city guards and require ≥10 existing run ticks, ≥13 observations spanning ≥0.60 s, `abs(x)≥0.15`, `abs(b)≥0.10` and `xb<0`. Pace only increases ≥15 toward center. Freeze integration on subsequent ticks until the paced run ends. `mmiddle` cuts fell 4 → 2 and `mapproach` 6 → 4. In `pl37` errors fell by one but total returned variation grew 5,854 → 5,859. This is a narrow candidate with mixed secondary effects. It does not solve the high-confidence 0.25 crossing, weak lines or PI state on reactivation.

Earlier saved experiments used different clip sets. On 7 recent plus 17 prior clips a blanket 70% city floor reduced cuts 79 → 62 with four larger exit peaks, including 63 → 100. An 80% continuation after existing pacing made no recent delivery improvement. Extending the turn ceiling to 0.32 removed the selected bend interruption but increased prior `l37` >15 errors from 64 to 66. A saved faster ramp (0.09 m/s³ with both targets 0.12) increased cuts 31 → 33 and >100 exits 6 → 14 on nine clips. A separately selected 27-window confidence-dip comparison on the same drives found v38 cuts 77 → 68, errors 2,995 → 2,986 and one exit 20.51 → 21.37. These archived analyses are supporting sensitivity checks, with no independent holdout and different timing assumptions. They do not supersede the matched rerun.

## 9. Failure modes and competitive assessment

### 9.1 Failure analysis

| Situation | What currently happens | Residual weakness and discriminating test |
|---|---|---|
| Weak, disappearing or repainted lines | Confidence floor, uncertainty and history checks select midpoint, path support, separately qualified one-line clearance or zero trim. The model still steers when lateral remains active. | Two weak lines can leave no correction. Intermittent precision can alternate timing rules and repeatedly reset trim. Replay confidence sweeps on each boundary separately, including 0.69/0.70, 0.84/0.85 and 0.89/0.90 while holding geometry fixed. |
| Merges, exits, turn pockets | Width spread, jumps, opening detection, bias samples, edge checks and recent junction veto limit lane-first authority. | A smooth false branch can look like a good pair. Clearing the junction veto is weaker than identifying the intended route. Path support can survive loss of midpoint permission. Test ramps with delayed and missing navigation reports, gradual shifts and conflicting far paint. |
| Construction and large offsets | Edge conflict, width and 0.50 m offset gates reject many ambiguous scenes. The base may recover without trim. | The strongest apparent need for help may coincide with the least reliable reference. Frame 10484 is one spot check. Test successive old/new paint pairs, cones, occlusion and adjacent traffic with independently annotated intended lanes. |
| Wide or unusually narrow lanes | Wide side needs a stable baseline, timing, gesture and retained clearance. Narrow or extreme widths are rejected. | A valid wide road can be outside ordinary midpoint limits without a recognized choice. A sufficiently strong incidental tug can look like intent. Test stale baselines, blinker, driver torque near thresholds, expiry, narrowing and side release. |
| Conflicting model predictions | Midpoint may add trim against base despite prediction of a return. A crossing >0.10 beyond center can veto. Heading discounts an expected return. | The controller cannot tell helpful countersteer from a bad prediction from instantaneous sign alone. Small slope errors receive up to 45 m projection. Compare relative curvature, heading evolution, oscillation and clearance with fixed scene annotations. |
| Adjacent vehicles and obstacles | Blind spots restrict clearance, midpoint, special smoothing or side choice. The base model continues to supply avoidance behavior. Road edges and the one-line checks provide limited geometric vetoes. | PR receives no object occupancy, obstacle trajectory or explicit free-space plan. It has no general swept-body comparison between base and corrected paths. A lane-consistent avoidance offset can be opposed. A clear blind-spot bit is not proof of free space. No validated evasive-maneuver result is available. |
| Bends and S-curves | Inside unwind and outside tightening have different evidence and authority. Entry/exit clears or reshapes several filters. | Suppression of all outside correction can be symmetric yet undesirable. Test matched inside/outside trajectories through 0.0015, 0.0025, 0.004 m⁻¹ and the 0.25 / 0.50 / 1.5 m/s² surfaces. Include slope and bias near zero. |
| Driver, faults and feedback loss | Driver override clears the centering request. CT yields to opposing manual torque. Hard faults inhibit lateral. Missing or limited feedback loses trim, sometimes preserving observations. | Same-direction assistance may persist. A torque request can return after a hold or reactivation. Test sign changes during the hold, stale input, missing/repeated packets, brake/gas, onset from standstill and state carried across inactivity. |
| Speed boundaries and model calibration | Traffic, smoothing, city pacing, highway authority and projection change independently around 2, 5, 8, 12, 22 and 35 m/s. Camera translation, roll, torque offset and steering ratio affect different quantities. | A working confidence slider cannot remove these discontinuities. Audit state transitions on both acceleration and deceleration. Check offset and heading against independently calibrated paint before adjusting control to compensate for a sensor bias. |

### 9.2 Can this compete with Tesla-style centering?

Use “Tesla-style” as a requested quality target for continuous lane placement, smooth correction, stable curves and appropriate deference to other road users. **No comparable Tesla measurements, software version, route set or evaluation protocol were available.** There is no justified quantitative gap estimate or superiority claim.

The present architecture has useful ingredients for predictable marked-road tracking. It can distinguish predicted path from measured position, start early, discount a returning heading, measure delivery constraints and drop untrusted references. For selected clean lanes it is plausible that this approach could achieve a high-quality subjective result. Demonstrated coverage, bias, interruptions, unequal bend exposure, construction sensitivity, untested avoidance and sparse recovery windows do not establish consistent performance across an operating domain. Two estimates from one model do not provide independent perception redundancy.

A defensible comparison needs the same lane definition, vehicle reference point, matched speed/curvature and traffic, independent lane and clearance labels, matched entry errors, intervention policy and availability denominator. Report signed drift by direction, full error distribution, overshoot and time to settle, steering and lateral jerk, dropouts, minimum clearances and interventions per exposure. Keep all failed acquisitions. Use route-level or episode-level uncertainty estimates and held-out drives. Public anecdotes, camera overlays and open-loop gains cannot supply those data.

## 10. Next engineering priorities

1. **Make eligibility and execution observable on every tick.** Record aligned model ID, source timestamps, permission bits, reference, evidence count, `x/h/b_i`, heading discount, base/target/trim before and after all limits, active cap, raw P/I/FF, pending and returned command, EPS motor torque, angle, yaw and transition reason. Retain every run ending. This would replace the estimated duty fraction and distinguish missing measurement, denied authority, cancellation and slow response.
2. **Establish position accuracy and closed-loop response.** Cross-check the 4 cm translation, yaw, learned steering offset and actual vehicle center against calibrated independent lane measurements. Fit a delayed steering response from held-out torque/angle/yaw data with speed, roll, friction and driver state. Validate first on withheld commands and then measure offset decay. Do not fit a correction to the perception error used as its own validation target.
3. **Turn observed failure sequences into deterministic regressions.** Start with run 7, run 31, `pr30`, the confidence-dip sequence and the S-curve counterexamples. Assert both command smoothness and improved error/clearance where a validated plant permits it. Test the inherited PI state through off/on, low-speed hold and driver handoff. Test neutral slope and path handling at float32 resolution. Preserve the same physical torque, motor-distance, rate, override and safety constraints.
4. **Compare acquisition, sustained authority and release jointly.** Separate the 15 rises, 12 releases and 4 zero/reversal pending cases. Compare v37, base-only and any proposed continuation on identical inputs. Include shared failures, unaffected cases and new regressions. Reject a “more trim is better” conclusion based only on the peak. The v38 result changed three clips, so test on held-out events before inferring generalization.
5. **Validate fallback and hazard behavior before widening authority.** Quantify when the base is intentionally avoiding a hazard. Compare lane-relative recovery with predicted swept-body clearance and driver demand under paint conflicts, lane changes, adjacent traffic and obstruction. Match highway evidence separately. These are proposed engineering evaluations. No tuning or deployment is part of this document.

## 11. Reproduction

### 11.1 Environment and tests

Use a prepared openpilot checkout with the pinned behavior files, compiled cereal bindings, NumPy, pycapnp, pytest and zstandard. The audit used Python 3.11.4, NumPy 1.26.4, pycapnp 1.3.0, pytest 8.0.0 and zstandard 0.22.0. The scripts below are read-only with respect to the checkout. Run them offline. The audit document is the only added Git file. Local raw telemetry, camera frames, private analysis tools and experimental controller trees stay outside Git.

```bash
cd /data/openpilot
export PYTHONPATH=/data/openpilot:/data PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
W=$(mktemp -d)
export W
git status --short --branch
git log --oneline -20 ba6f6a52
git diff --stat 0609600a ba6f6a52
git diff ba6f6a52 -- selfdrive/toad_modeld/path_recovery.py \
  selfdrive/controls/controlsd.py selfdrive/controls/lib/frogpilot_camry_torque.py
git ls-remote https://github.com/StarPilotHQ/StarPilot.git HEAD refs/heads/stable
T=selfdrive/frogpilot/tests
python3 -m pytest -p no:cacheprovider -q --disable-warnings --tb=short --rootdir="$W" \
  "$T"/test_{diagnostics,starpilot_path_recovery,camry_low_speed_centering,frogpilot_camry_steering,single_line_clearance,camry_approach_centering,camry_v20,camry_parallel_traffic,wide_lane,lane_confidence,camry_recovery_windows,controlsd_curvature,camry_drive_regressions,centering_shadow,ragepilot_junctions}.py
```

**Audit result** · 1,859 passed in 107.86 s across these 15 files. This includes helper, integration and historical-path cases. The count covers targeted software tests. It gives no measure of independent road scenarios or full Panda/vehicle qualification. The zero-boundary counterexamples in section 6 were found by additional tests outside this suite.

### 11.2 Extract the standalone checks

From the repository root with `W` set above, extract the four marked Python blocks in this document. They require no existing lab directory for synthetic cases. The position script additionally requires the private captures.

```bash
python3 - <<'PY'
from pathlib import Path
import os, re
doc = Path('RAGEPILOT_LATERAL_AUDIT.md').read_text()
parts = re.findall(r'<!-- audit script ([a-z]+\.py) -->\n```python\n(.*?)\n```', doc, re.S)
assert {name for name, _ in parts} == {'mirror.py','compare.py','positions.py','reactivate.py'}
for name, code in parts:
    compile(code, name, 'exec')
    (Path(os.environ['W']) / name).write_text(code + '\n')
PY
cd "$W"
mkdir -p stable
rev=ca8a590ed6604506f637db6b032aae300d2e7d1f
base="https://raw.githubusercontent.com/StarPilotHQ/StarPilot/$rev/openpilot"
for file in lane_centering lane_tracking lane_clearance; do
  curl -fsSL "$base/starpilot/lateral/$file.py" -o "stable/$file.py"
done
curl -fsSL "$base/common/scalar_clip.py" -o stable/scalar_clip.py
git hash-object stable/{lane_centering,lane_tracking,lane_clearance,scalar_clip}.py
python3 compare.py
python3 reactivate.py
for mode in wiretiltsupport wiretilt wiresupport wire support neutral; do
  python3 mirror.py "$mode"
done
```

Expected Git blob hashes in that order are `bb4595bfd87cfb72c326ab210883f7135e867c58`, `77fb708ae8e40c1c24f501eed3dcebd3eb838801`, `24171f87dec83c91d36e5aff8dfbd12ce7cbbd5a` and `425ef7c2842758a6962d9b43cc6281a85217c43e`. Stable's controller imports the same local cereal enum through a module alias. This avoids substituting an approximation for StarPilot's actual centering code. The mirror program prints each phase count, peak added acceleration, exit-window ticks, five maximum pair residuals, total differing flag cells and first divergence. A dash means no divergence. Keep the counterexamples visible.


<details>
<summary>Mirrored active-component checks · <code>mirror.py</code></summary>

<!-- audit script mirror.py -->
```python
from types import SimpleNamespace as N
import numpy as np
import sys
mode = sys.argv[1] if len(sys.argv) > 1 else 'neutral'
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import model, strong_step
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import FrogPilotCamryTorque
from openpilot.selfdrive.car import apply_meas_steer_torque_limits as limit
L = N(STEER_DELTA_UP=15, STEER_DELTA_DOWN=25, STEER_ERROR_MAX=350, STEER_MAX=1500)

def trace(s, v, side, peak):
    p = N(kp=1.0, friction=0.11738, latAccelFactor=1.6846, latAccelOffset=0.0, steeringAngleDeadzoneDeg=0.0)
    cp = N(steerLimitTimer=0.4, steerActuatorDelay=0.12, lateralTuning=N(torque=p))
    c = FrogPilotCamryTorque(cp, None)
    r = ModelPathRecovery()
    cs = N(vEgo=v, steeringAngleDeg=1.0, steeringRateDeg=0.0, canValid=True, gearShifter='drive', steeringTorque=0.0)
    for name in 'steeringPressed brakePressed gasPressed standstill leftBlinker rightBlinker leftBlindspot rightBlindspot steerFaultTemporary steerFaultPermanent'.split():
        setattr(cs, name, False)

    def k(i):
        return s * peak * np.interp(i // 5, [0, 20, 40, 70, 90, 110, 130, 170, 190, 210], [0, 0, 1, 1, 0, 0, 1, -1, -1, 0])
    u = [0.0, 0.0]
    limited = False
    sent = des = 0.0
    out = []
    for i in range(1100):
        t = 10.005 + i * 0.01
        base = k(i)
        m = model(offset=s * side * 0.22, slope=0.003 * s * side if 'tilt' in mode else 0.0,
            path_bias=-s * side * 0.02 if 'support' in mode else 0.0)
        for l in m.laneLines + [m.position]:
            l.y = [y + 0.5 * base * x * x for x, y in zip(l.x, l.y)]
            if 'wire' in mode:
                l.y = list(map(float, np.float32(l.y)))
        m.action = N(desiredCurvature=base)
        target = round(u[-2] * 1500)
        sent = limit(target, sent, sent, L)
        packet = N(steer=sent / 1500.0, steerOutputCan=sent, toadPilotHighTorqueTargetCan=target, toadPilotSteerRequest=True)
        blocked, paired, _ = r.feedback.check(packet, t - 0.004, t, True, limited)
        want = strong_step(r, m, i, limited=blocked, matched_output=paired, speed=v, curvature=base, lane_first=True,
            traffic_centering=v < 5)
        des, cl = clip_curvature(v, des, want, True, 0.0)
        vm = N(calc_curvature=lambda a, v, roll: -k(i - 25) if a else 0.0)
        req, _, log = c.update(True, cs, vm, N(angleOffsetDeg=0.0, roll=0.0), limited, des, cl, 0.42, None, m, None,
            centering=r.tracking_midpoint and des == want)
        if not cl and des == want:
            req = r.pace_city_request(req, sent, L)
        r.feedback.record(t + 0.001, req, True)
        limited = abs(req - packet.steer) > 0.01
        u.append(req)
        out.append([(want - base) * v * v, des * v * v, req, sent, log.i, blocked, paired, limited, r.tracking_midpoint,
            cl, c.curve_exit.countersteer_age < 0.4])
    return np.array(out)
for v, peak in [(4, 0.001), (16, 0.00085), (16, 0.003), (16, 0.005), (30, 0.0009)]:
    for side in [-1, 1]:
        a, b = [trace(s, v, side, peak) for s in [1, -1]]
        err = np.max(abs(a[:, :5] + b[:, :5]), axis=0)
        flags = np.count_nonzero(a[:, 5:] != b[:, 5:])
        ix = [0, 100, 200, 350, 450, 550, 1050, 1100]
        counts = [sum(abs(z) > 1e-09) for z in np.split(a[:, 0], ix[1:-1])]
        print(v, peak, side, counts, round(max(abs(a[:, 0])), 6), int(sum(a[:, -1])), err, flags, flush=True)
        bad = np.where((abs(a[:, :5] + b[:, :5]).max(axis=1) > 1e-08) | (a[:, 5:] != b[:, 5:]).any(axis=1))[0]
        print('first flag or output', bad[0] if len(bad) else '-', 'mirrored counts',
            [sum(abs(z) > 1e-09) for z in np.split(b[:, 0], ix[1:-1])], flush=True)
```

</details>

<details>
<summary>Inactive-state probe · <code>reactivate.py</code></summary>

<!-- audit script reactivate.py -->
```python
from types import SimpleNamespace as N
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import model
from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import FrogPilotCamryTorque

def probe(s, v=16.0):
    p = N(kp=1.0, friction=0.11738, latAccelFactor=1.6846, latAccelOffset=0.0, steeringAngleDeadzoneDeg=0.0)
    cp = N(steerLimitTimer=0.4, steerActuatorDelay=0.12, lateralTuning=N(torque=p))
    c = FrogPilotCamryTorque(cp, None)
    cs = N(vEgo=v, steeringAngleDeg=1.0, steeringRateDeg=0.0, canValid=True, gearShifter='drive', steeringTorque=0.0)
    for name in 'steeringPressed brakePressed gasPressed standstill leftBlinker rightBlinker leftBlindspot rightBlindspot steerFaultTemporary steerFaultPermanent'.split():
        setattr(cs, name, False)
    m = model(offset=0.0, path_bias=0.0)
    vm = N(calc_curvature=lambda *a: 0.0)
    for i in range(201):
        active = i < 100 or i == 200
        k = s * 0.1 / v ** 2 if i < 100 else 0.0
        m.action = N(desiredCurvature=k)
        if not active:
            c.reset()
        z, _, _ = c.update(active, cs, vm, N(angleOffsetDeg=0.0, roll=0.0), False, k, False, 0.42, None, m, None)
        if i in (99, 199, 200):
            print(s, i, c.pid.i, z, z * 1500)
for s in (-1, 1):
    probe(s)
```

</details>

<details>
<summary>Paired StarPilot and RagePilot reference checks · <code>compare.py</code></summary>

<!-- audit script compare.py -->
```python
import importlib.util, sys
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from cereal import log
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery
import cereal
sys.modules['openpilot.cereal'] = cereal

def module(name):
    spec = importlib.util.spec_from_file_location(name, Path('stable') / (name.split('.')[-1] + '.py'))
    obj = importlib.util.module_from_spec(spec)
    sys.modules[name] = obj
    spec.loader.exec_module(obj)
    return obj
module('openpilot.common.scalar_clip')
module('openpilot.starpilot.lateral.lane_tracking')
module('openpilot.starpilot.lateral.lane_clearance')
lc = module('openpilot.starpilot.lateral.lane_centering')

def scenario(tag, offset, overshoot, sign, authority=0.5, speed=30.0, base=0.0, delay=0.4, std=0.1, n=200, case='fixed',
    curve=0.0):
    is_rage = tag == 'v37'
    center = offset * sign - (0.04 if is_rage else 0.0)
    xs = [float(i) for i in range(61)]

    def line(side):
        return NS(x=xs, y=[center + side] * len(xs), yStd=[0.1] * len(xs))
    m = NS(frameId=0, laneLines=[line(-4.95), line(-1.65), line(1.65), line(4.95)], laneLineProbs=[0.1, 0.96, 0.96, 0.1],
        laneLineStds=[0.1, std, std, 0.1], position=line(overshoot * sign), roadEdgeStds=[0.5, 0.5],
        roadEdges=[line(-5.0), line(5.0)], meta=NS(laneChangeState='off' if is_rage else log.LaneChangeState.off,
        turnDirection='none'))
    pulse = NS(steer=0.1, toadPilotHighTorqueTargetCan=150, steerOutputCan=150, toadPilotSteerRequest=True)
    control = ModelPathRecovery() if is_rage else lc.LaneCenteringController()
    settings = lc.LaneCenteringSettings(True, e2e_authority=authority)
    b = base * sign / speed ** 2
    a = []
    for i in range(n):
        frame = i // 5
        m.frameId = frame
        now = 100.005 + 0.01 * i
        if case == 'bend' and i % 5 == 0:
            b = sign * curve * np.interp(frame, [0, 20, 40, 70, 90, 110, 130, 170, 190, 210], [0, 0, 1, 1, 0, 0, 1, -1, -1, 0])
            for l, shift in zip(m.laneLines + [m.position], [-4.95, -1.65, 1.65, 4.95, overshoot * sign]):
                l.y = [center + shift + 0.003 * sign * x + 0.5 * b * x * x for x in xs]
        if case == 'loss' and 200 <= i < 250:
            m.laneLineProbs = [0.1, 0.2, 0.2, 0.1]
        else:
            m.laneLineProbs = [0.1, 0.96, 0.96, 0.1]
        press = case == 'driver' and 200 <= i < 250
        if is_rage:
            limited, paired, _ = control.feedback.check(pulse, now - 0.004, now, True, False)
            v = control.update(m, speed=speed, curvature=b, now=now, model_time=100.0 + frame * 0.05, model_valid=True,
                enabled=True, active=True, override=press, blinker=False, conditional=True, confidence_pct=70,
                driver_time=now - 0.003, matched_output=paired, clearance_allowed=True, lane_first=True, limited=limited)
            control.feedback.record(now + 0.001, 0.1, True)
            trim = v - b
        else:
            obs = lc.LaneCenteringInput(m, frame, True, b, speed, lc.ControlMode.LATERAL_ONLY, True, settings, 0.01,
                measured_curvature=b, lateral_delay_s=delay, driver_override=press)
            r = control.update(obs)
            trim = r.correction
        a.append(trim * speed ** 2 * sign)
    return np.array(a)

if __name__ == '__main__':
    for off, over in [(0.15, 0), (0.28, 0), (0.28, 0.09), (0.28, 0.12)]:
        for tag in ['stable', 'v37']:
            a, b = [scenario(tag, off, over, s) for s in (-1, 1)]
            print(off, over, tag, 'ms', next((i * 10 for i, t in enumerate(a) if abs(t) > 1e-07), None), 'ay',
                np.round(a[[49, 99, 149, 199]], 5), 'mirror error', np.max(np.abs(a - b)), flush=True)
    for std in [0.05, 0.1, 0.15]:
        v = scenario('stable', 0.15, 0, 1, std=std)
        print('15cm std sensitivity', std, v[-1])
    for base in [-0.04, -0.08, -0.12, -0.16]:
        for tag in ['stable', 'v37']:
            a = scenario(tag, 0.28, 0, 1, base=base)
            print('base', base, tag, 'total at 2', round(base + a[-1], 5))
    for case in ['driver', 'loss']:
        for tag in ['stable', 'v37']:
            a = scenario(tag, 0.28, 0.0, 1, n=330, case=case)
            print(case, tag, np.round(a[[199, 200, 249, 250, 299, 329]], 6), flush=True)
    for k in [-0.003, 0.003]:
        for tag in ['stable', 'v37']:
            a, b = [scenario(tag, 0.28, -0.02, s, speed=16.0, n=1100, case='bend', curve=k) for s in [-1, 1]]
            print('bend', k, tag, 'mean', np.round([p.mean() for p in np.split(a, [100, 200, 350, 450, 550, 1050])], 5),
                'mirror', np.max(abs(a - b)), flush=True)
```

</details>

<details>
<summary>Time-weighted position metrics from archived captures · <code>positions.py</code></summary>

<!-- audit script positions.py -->
```python
import io, json, sys
from pathlib import Path
from types import SimpleNamespace as N
import numpy as np
import zstandard as zstd
from openpilot.selfdrive.toad_modeld.path_recovery import lane_geometry

def records(files):
    last_tick, last_id, last_geom = -1, -1, -1
    for path in files:
        with Path(path).open('rb') as src:
            decoder = zstd.ZstdDecompressor().stream_reader(src, read_across_frames=True)
            for line in io.BufferedReader(decoder, 131072):
                x = json.loads(line)
                if 'frame' not in x or x['ts'][0] <= last_tick or x['frame'] < last_id:
                    continue
                last_tick, last_id = x['ts'][0], x['frame']
                if 'lines' not in x or last_id == last_geom:
                    continue
                last_geom = last_id
                yield x

def fit(x):
    left, right, path = [N(x=a, y=b) for a, b in x['lines']]
    m = N(laneLines=[None, left, right], laneLineProbs=[0]+x['prob'],
          laneLineStds=[0]+x['std'], position=path, roadEdgeStds=x['rstd'],
          roadEdges=[N(x=a, y=b) for a, b in x['road']])
    return lane_geometry(m, x['v'], confidence_floor=.70)

def ordinary(x):
    s = x.get('s') or {}
    chosen = 0 <= x['t'] - s.get('published_at_unix', 0) <= .30 and s.get('wide_lane_side')
    return (x['lat'] and x['gear']=='drive' and 2 <= x['v'] <= 35
            and not (chosen or x['blink'] or any(x['blind']) or x['pressed']
                     or x['gas'] or x['brake'] or x['fault'])
            and x['lc']=='off' and x['turn']=='none' and x['cal']=='calibrated'
            and x['roll'] is not None and 'longi' in x and not x['longi'][4])

def rows(files):
    it = records(files)
    x = next(it)
    for y in it:
        dt = (y['frameEof']-x['frameEof'])*1e-9
        if y['frame']==x['frame']+1 and .030 <= dt <= .070 and ordinary(x):
            g = fit(x)
            if g.valid and min(x['prob']) >= .70:
                yield dt, 100*g.lane_offset, g.clear_midpoint and min(x['prob']) >= .90
        x = y

def stats(a):
    w, x = a[:,0], a[:,1]
    t, e = w.sum(), abs(x)
    def quantile(z, p):
        i = np.argsort(z)
        return z[i[np.searchsorted(w[i].cumsum(), t*p)]]
    print(len(w), np.round([t, w@e/t, quantile(e,.5), quantile(e,.95), e.max(),
                            w@x/t, quantile(x,.5), 100*w@(x>0)/t], 3))
    print([(cm, round(w@(e<=cm),2), round(100*w@(e<=cm)/t,2))
           for cm in [5,10,15,20,30]])

a = np.array(list(rows(sys.argv[1:])))
stats(a)
stats(a[a[:,2] > 0])
```

</details>

### 11.3 Private capture and replay commands

Evidence is local under `/data/toadpilot`. A reviewer with only the repository can reproduce the code audit and synthetic checks. Recomputing vehicle measurements requires authorized access to the original captures. No route files, device secrets, video, personal locations or candidate patches are included in this commit.

```bash
V37=/data/toadpilot/v37-drive-GGbyXlUP
V36=/data/toadpilot/watch-sPPmn43b
A=/data/toadpilot/lateral-audit-ZNgjemNo
(cd "$V37" && sha256sum -c capture.sha256)
python3 "$W/positions.py" "$V37"/live-{1,2,3,4,5}.zst
python3 "$W/positions.py" "$V36"/live-{2,3-restored,4,5}.zst
```

The manifest's SHA-256 is `560159df512c8d75aafdde04e8421a2b250622c3e9f9ec096ac26f995370c94a`. Each script result gives G then H, frame count, seconds, absolute mean/median/P95/max, signed mean/median and left percentage, followed by band/seconds/percent tuples. The independent compact script recovered the four published frame counts and band rows directly from the originals.

The following reruns the more detailed measurements using private analysis scripts in a scratch directory. Use the **full** subdirectory, whose geometry includes road edges. The retained reports are `full/stats.txt`, `extra.txt`, `trans.txt`, `reflection37.out`, `reflection36.out` and `action_check.out`.

```bash
mkdir -p "$W/measure"
cd "$W/measure"
cp "$A/full/"{collect,stats,extra,transitions,reflection,action_check}.py .
for version in 37 36; do
  python3 collect.py "$version"
  python3 reflection.py "$version"
done
python3 stats.py 37 36
python3 extra.py
python3 transitions.py
python3 action_check.py 37
```

The strict window analysis used the earlier capture's `extract37.py`, `ticks.py`, `report.py`, `check_windows.py` and `settling.py`. To recheck the last two from frozen model frames and high-rate validity flags, copy the Python readers and use the archived data read-only. The files `final.report`, `windows.json`, `check_windows.log`, `settling.log`, `previous_settling.log`, `paint_check.log`, `middle_check.log`, `swing-status.log` and `delivery.log` identify the windows and cross-checks. Some derived archives were produced with the original extraction filters, so the run table is kept separate from the EOF-weighted population.

```bash
mkdir -p "$W/windows"
cd "$W/windows"
cp "$V37"/{read,report,check_windows,settling}.py .
ln -s "$V37"/live-*.frames "$V37"/live-*.ticks "$V37"/live-*.runs .
cp "$V37/final.report" .
python3 check_windows.py
python3 settling.py v37
(cd "$V36" && python3 "$W/windows/settling.py" v36)
```

For matched commands, `$A/replay/bench.py` is the isolated timing-corrected reader and `grade.py` scores equal-length, identical-time arrays. The script `run.sh` uses a private list of 26 inputs and initializes each side from the same `offsets.json`. The following operates only inside disposable directories and reads the existing source revisions using Git. Existing v38 and strong source trees are loaded in isolated Python processes. They are not checkout branches.

```bash
mkdir -p "$W/replay"
cd "$W/replay"
cp "$A/replay"/{run.sh,bench.py,suite.py,counts.py,grade.py,cp.bin,offsets.json} .
for rev in 814927ee ba6f6a52; do
  for file in selfdrive/toad_modeld/path_recovery.py selfdrive/controls/lib/frogpilot_camry_torque.py; do
    mkdir -p "$rev/$(dirname "$file")"
    git -C /data/openpilot show "$rev:$file" > "$rev/$file"
  done
done
bash run.sh
BASE=814927ee python3 grade.py ba6f6a52 mearly mswing mmiddle mflurry mapproach mhigh mbias
export B="$V37/lab"
for tag in strong v38; do
  ln -s "$B/$tag" "$tag"
  SIDE="$tag" python3 bench.py $(python3 -c 'import json; print(*json.load(open("offsets.json")))')
  BASE=ba6f6a52 python3 grade.py "$tag"
done
```

For the original unwind provenance, inspect the predicate on each revision and evaluate the four mirrored inputs from section 6.

```bash
cd /data/openpilot
for rev in a4311498 90bbb9c9 ba6f6a52; do
  git show "$rev:selfdrive/toad_modeld/starpilot_response.py" | grep -n unwinding
done
python3 - <<'PY'
import ast, subprocess
from types import SimpleNamespace
for rev in ['a4311498','90bbb9c9','ba6f6a52']:
    src = subprocess.check_output(['git','show',rev+':selfdrive/toad_modeld/starpilot_response.py'])
    expr = next(n.value for n in ast.walk(ast.parse(src)) if isinstance(n,ast.Assign)
                and ast.unparse(n.targets[0]) == 'unwinding')
    check = compile(ast.Expression(expr), '<unwind>', 'eval')
    for a,b in [(.10,.25),(.25,.10),(.10,-.10),(.10,0.)]:
        print(rev, a, b, [eval(check, dict(self=SimpleNamespace(dt=.01, previous_setpoint=a*s),
                                          setpoint=b*s)) for s in [1,-1]])
PY
```

**Evidence boundary.** The strongest supported conclusion is conditional midpoint control with real, frequent interruptions and a remaining leftward estimate. Full-scale saturation, the historical unwind predicate and a universally opposing model are each inadequate as single explanations. The available data cannot isolate the contributions of network bias, camera alignment, heading prediction, learned steering parameters, road geometry and actuator delay. The next review should try to falsify each explanation on matched inputs and independent position measurements.
