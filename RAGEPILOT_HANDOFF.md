# RAGE PILOT · Camry handoff · December 16, 2026

**Next drive — watch Aggressive freeway spacing and ordinary lane centering. Both remain open.** The driver wants a clearly shorter, predictable gap controlled by the chosen profile, like the frozen FrogPilot build for the C3 Lite. A few centimetres do not resolve the complaint. Local Mr One logs identify modified FrogPilot e5b06fa5. The exact 4 m modification is unverified. The driver remembers occasional left drift on an otherwise better Star Pilot build. Preserve Standard and Relaxed.

**Development preference.** Test changes large enough to measure. Compare response to the selected gap, stopping clearance, abruptness and interruptions together. A small braking change alone does not invalidate a solution. Separate existing failures from regressions. Report the measured outcome directly.

Read `/data/AGENTS.md` and **`/data/toadpilot/NEXT_DRIVE.md`** on the device. When asked to monitor, start the read-only capture immediately. The previous subscriptions ended. No restart was issued.

- **Check activation first.** The installed control revision is `f4cf48a0` with path recovery v26. Revision `0affd9ad` adds centering interruption records. Verify `centering_last_run` and `centering_run_ticks` on the next watch. At handoff the manager reported `761725b9` and a fresh FrogPilotCamryTorque v25 status on boot `4b6cd2bf-fc27-412a-bfc5-ddb21a637ec1`. Record the manager revision, boot ID and fresh controller version separately. A documentation commit may follow the control commit. The comparison drive used South Carolina, 70% lane confidence and acceleration profile 2.
- **Gap.** From 12:32:34 to 12:33:09 Pacific, all 700 valid samples showed Aggressive, 1.0 s, Experimental Mode off and Traffic Mode blend zero. Among 136 steady samples at 67–69 mph, median radar spacing was 34.675 m or 1.15 s. The normal equal-speed moving reference at 67 mph is about 34 m. Trace the profile through the planner's allowances and limiting obstacle. Compare actual radar distance, relative motion, acceleration request, output and vehicle response. The 12:33:18.837 marker was under accelerator override. Its 31.26 m gap is a comparison point only.
- **Centering.** At 12:30:10.447 the fitted position was 35 cm left at 68 mph. Lateral assist was active. Neither a driver press nor a wide-lane choice explained the drift. The supplemental correction counter stayed flat. Markings weakened later and the right blind spot became active. Tire contact is unverified. Check when a correction starts, how long it lasts, the returned command and whether the measured offset actually falls.
- **What changed.** v26 recognizes outward drift that the steady-offset check could discard. Aggressive now retains the shorter comfort target when the positive acceleration plan would be unchanged. Offline replay added 0.10 s of centering requests and reduced the median gap by 0.10 m over the 32-second comparison. The steady-speed simulations were unchanged. Neither improvement has been demonstrated on the car. Measure the remaining error before changing control logic again.

A later offline Aggressive trial shortened the 67 mph simulated gap by 2.28 m. Both the baseline and trial reached the lead at 75 mph in the 0.45 s response stress test. No shorter-gap trial was installed. See `/data/toadpilot/centering-now-CHuifm7a/RESULTS.md`.

The longest measured freeway offset in the reviewed windows was 12:33:05.861–12:33:18.869. Median offset was 27.8 cm left and the predicted path was 24.6 cm left. The two-line counter gained just 3.54 s across 13 s. See `/data/toadpilot/centering-now-CHuifm7a/episodes.log`.

Local evidence and rollback are in `/data/toadpilot/monitor-xoTTRfmz/`. See `RESULTS.md`, `paths`, `rollback/` and the checksum manifests. Earlier drive comparisons are in `/data/toadpilot/drive-gap-r3FDsk/RESULTS.md`.

---

<details>
<summary>December 14 history · superseded settings, activation and release notes</summary>

## December 14, 2026 archive

**Mission** — Make Aggressive feel like an attentive human driver. Pull away promptly, keep accelerating through the midrange, and follow at a small, steady gap without surging or braking late. Center the car reliably in ordinary lanes. In a genuinely wide single lane, let the driver choose the left or right side and hold that position while clearance remains good. Default to center without a choice.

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

</details>
