# RAGE PILOT · Camry handoff · December 23, 2026

**Mission** — Make Aggressive feel like an attentive human driver. Pull away promptly, keep accelerating through the midrange, and follow at a small, steady gap without surging or braking late. Center the car reliably in ordinary lanes. In a genuinely wide single lane, let the driver choose the left or right side and hold that position while clearance remains good. Default to center without a choice.

## December 23 · centering v21 · offline only, not yet driven

**What was wrong.** Centering v20 worked in bursts. It waited for a confirmed offset, ramped a small correction, then dropped it to zero the moment the car neared the midpoint or any check blinked (a 1% steering-return mismatch, a blind spot, a path sample crossing). The driving model then steered back to the side it prefers and the cycle restarted. That is the stream of small corrections, and it is why the car never settled in the middle.

**What changed.** `SteadyCentering` in `selfdrive/toad_modeld/path_recovery.py` replaces the two-line confirm-and-release logic with one continuous trim. It keeps a slow running total of the measured offset, so it finds the steady correction that cancels the model's preference and holds it. Its bound is raised from 0.12 to 0.30 m/s² so it can overrule a model that keeps pulling to its own line; the 0.0015 1/m curvature bound is unchanged (it is the tighter limit below about 14 m/s). The 0.10 m/s³ ramp is unchanged, so the full bound takes 3 s to reach. One-line clearance stays at 0.12 m/s² and a wide-lane side at 0.06 m/s². Toyota and Panda limits are untouched.

- Doubt about the lane (weak paint, changing width, a bend beyond 0.0015 1/m, steering-return mismatch) freezes the trim for 1 s, then fades it at 0.03 m/s³.
- A signal, lane change, braking, low speed or stale data fades it at 0.5 m/s³ (gone within a quarter second).
- Driver steering, a wide-lane side change and a confidence-slider change still end it at once.
- Blind spots and the junction window no longer pause two-line centering. They still gate wide-lane choice and one-line clearance.
- A wide-lane side is held by the same law at its existing 0.06 m/s² bound. It starts moving as soon as the tug is accepted, not a second later.
- The strong-lane, retained, persistent and outside-bend shortcuts are removed with the timers they fed. Curves beyond 0.0015 1/m now only freeze and fade.

**Offline result.** `PYTHONPATH=. python3 tools/ragepilot_centering_sim.py` runs the real module against a synthetic model that keeps steering back to a line 22 cm off the midpoint, with paint jitter and steering-return mismatches.

| | v20 | v21 |
| --- | ---: | ---: |
| Separate correction bursts per minute | 27 | 0 |
| Abrupt releases per minute | 22 | 0 |
| Average distance from the midpoint | 16 cm | 1 cm |
| Total back-and-forth of the correction (m/s² per minute) | 2.6 | 0.3 |

The synthetic model is a guess at how the real one responds. Treat these numbers as evidence the burst cycle is gone, not as a prediction of on-road centering.

**Check on the next drive.** Confirm `path_recovery_version` is 21 before comparing.

1. On a straight road with clear paint, `centering_lat_accel` should rise smoothly over roughly 10 to 20 s and then sit nearly still. `centering_filtered_offset_m` should settle inside about 3 cm.
2. If `centering_at_limit` stays true while the offset stays large, the model is pulling harder than 0.30 m/s² can cancel. That is the case for a lane-midpoint controller that replaces the model's curvature on marked straights, not for a higher bound.
   The higher bound also means a wrong lane reading can push up to 0.30 m/s². Watch faded paint, tar seams and exits for a sideways push before the hold and fade take over.
3. A slow side-to-side weave with a period of several seconds means the gains are too high for the real model. Halve `KI` first, then `KD`.
4. Watch exits and merges. A lane that widens gently (under 25 cm across the view) moves the midpoint, and the trim follows it at up to the bound.
5. `centering_last_reset` now records each time a correction was withdrawn and why.

The HUD lane tile uses the existing states. "Correcting" now means the car is outside the 2 cm band. A stored trim that only holds position shows as standby.

## December 14 follow-up · v20 awaiting activation

The next restart should load FrogPilotCamryTorque with centering version 20. The last observed manager was 38c0bd43 with v19. Check the boot ID, manager revision and live steering status before comparing runs. Keep Pop v2, 70% lane confidence, Aggressive and Sport for comparison. The new controller and planner changes have only run offline. Local measurements and rollback files are in /data/toadpilot/v19-drive-FImvFOi6/RESULTS.md and its sibling fix/rollback directory.

- Measure both sides of ordinary lanes. Sustained bias can now be measured during steering ramp mismatches. Correction still requires a fresh exact return, a paired unrestricted tick and current clearance. On one fixed-input replay the supplement ran for 2.74 s instead of 1.21 s over 14,977 ticks. On the earlier capture the requests were identical. The peak change was small. Check actual lane response, driver input and steering return separately. Check the straight-road rebound filter against steering angle and returned torque.
- No measured wide-lane choice was available. Synthetic tests cover a nearly centered path, both tug directions and cancellation on a real crossing. Check wide_lane_last_end for the most recent cancellation. The width and widening thresholds have not changed.
- Only the first marked event was a good gap. It occurred while slowing in traffic. The later events were unrelated. The main complaint concerns Aggressive on the freeway. The lightweight recorder now saves user_flag_ns when a fresh valid marker arrives during recording. Align to sample mono using seconds. Record both lead IDs and relative speeds around the mark.
- Aggressive can advance the rising part of an existing acceleration plan by up to 50 ms after paired, opening radar observations beyond the full gap. The 1.0 s profile, distance allowances, Standard and Relaxed are unchanged. In simulation the opening gap fell by 0.55 m at 10 s. In one slower cut-in the simulated minimum fell by 0.20 m. Compare close approaches, cut-ins and lead braking as well as opening gaps before any further tuning.
- The v19 lead launch reached 10 mph in 3.4 s with a request of 1.99 m/s². A clear launch and uninterrupted 40 and 45 mph times are still missing. The v20 Sport taper and stationary stop checks have no on-road evidence. Separate no-lead holds from releases behind a moving lead. The earlier close stop cannot be attributed to the left signal from the active planner evidence. Radar association at a target switch is also unresolved.

### Freeway follow-up after f2ba086d

The matched-speed Aggressive reference is one second plus 4 m when the full moving discount applies. A separate relative-speed term and radar qualification affect the planner. The screen can show a whole-metre pre-discount value. A new change helps recover excess distance on steady leads with a small adjustment to an already positive acceleration plan. It leaves the time setting and distance limits unchanged. Compare radar_leads time_gap_s and gap at similar vRel values, acceleration and speed. Log both tracks. The simulated lead profile and the actual Camry parameter snapshot are recorded locally in /data/toadpilot/v19-drive-FImvFOi6/freeway/. Use the 0.05 s Camry planner delay from that snapshot for comparisons. The generic fixture used 0.15 s. No on-road results for this change yet.

## Earlier handoff · v19

### Start here

The device checkout is /data/openpilot. Publish this work to **origin/RagePilot**. The local branch is named ToadPilot and tracks a different remote branch. Use `git push origin HEAD:refs/heads/RagePilot` after confirming ancestry.

At handoff, the latest control revision was `d51590a6`. The running manager still reported `a3745293` with FrogPilotCamryTorque v18. Neither `94e42837` nor `d51590a6` ran on this drive. No restart was issued. After the developer restarts, verify the manager revision, boot ID, steering controller and v19 status before comparing drives. Keep the Pop v2 model, 70% lane confidence, Aggressive personality and Sport acceleration settings consistent for the first comparison.

## Next drive priorities

1. **Launch and pickup.** Compare a clear launch with one behind an accelerating lead. Record release to wheel motion and times to 10, 20, 30, 40 and 45 mph. Compare the effective cruise target, acceleration ceiling, plan, request, returned command and measured acceleration. Mark pedal overrides separately. At 13:16:26–30 Pacific the measured gap opened from 6.5 to 20.1 m. The request reached 1.70 m/s² while the lead kept pulling away.
2. **Aggressive following.** Compare radar distance and measured time gap at matched speeds and relative lead motion. Record both tracks, lead braking, traffic blend, effective headway, standstill allowance and moving discount. The nominal 1.0 s setting alone does not describe the measured gap. Preserve Standard and Relaxed. Check lead braking, cut-ins and stop recovery alongside any pickup change.
3. **Ordinary centering is unresolved.** Compare correction onset, duration, magnitude, interruption and actual lane response on both sides. At 13:09:38 the estimate reached 36 cm left. At 13:10:15 a feedback mismatch reset 0.957 s of evidence near a fork. At 13:15:28 the estimate reached 44 cm left on a right bend. Capture both boundary fits, driver input, blind spots, junction state, requested and estimated curvature, steering request and return, and reset reasons together. Check latActive directly. Separate base model steering from supplemental correction.
4. **Wide lanes.** Test a stable widening, both deliberate tug directions, no choice, narrowing and a fork. Track cue, acknowledgment, selected side, target offset, actual clearance and why the selection ended. Current selection requires recent ordinary width, at least 60 cm of widening, and 4.0–4.2 m of stable width. The prompt lasts three seconds. Check whether those conditions exclude the intended roads. The last live window showed zero wide-side requests. Keep a selected side distinct from unintended drift and from a lane change.

## What changed and what remains open

- The December 9 switch to FrogPilot longitudinal planning brought a 1.70 m/s² low-speed combined limit. In a reconstructed launch the previous StarPilot planner requested 2.21 at 10 mph. December 12, December 13 and the drive revision each requested 1.70. Historical settings and the earlier physical response are unverified.
- `94e42837` delays the clear-road Sport taper, confirms stationary no-lead releases and adds v19 centering logic. Offline clear-road time from 10 m/s to 48 mph fell from 13.4 to 12.4 s with assumed 0.3 s lag. Steering replay gained only one 10 ms request in 36,485 cycles. The outside-bend change was exercised on synthetic geometry only.
- `d51590a6` restores rolling pickup up to the Camry's existing 2.00 m/s² command limit for eligible straight, clear or confirmed opening-lead conditions. Two reconstructed departures reached 1.97 and 1.96 near 10 mph. The solver can still choose less. The installed focused suite passed 126 tests. Physical improvement remains unverified.
- At 13:06:07.35 the planner began slowing. No driver brake press was recorded. The stop scene appeared by 13:06:07.39 and the final hold flag at 13:06:23.65. The cause of the close finish remains open. The separate two-frame release pulse was suppressed in replay.
- At 13:11:33 the planner followed a slower radar return. There was no driver braking or stop flag. Compare the new raw vision and fused lead records by model timestamp before judging the association. Radar filtering stayed unchanged.

## Evidence on the device

Read /data/AGENTS.md and the RESULTS.md files in the directories below. The last two contain rollback copies and reversible patches. Raw drive data stays on the device.

- /data/toadpilot/drive-dec14-OFGXjWPe/
- /data/toadpilot/camry-drive-fix-8dnqQbGX/
- /data/toadpilot/takeoff-eF51eUFB/
