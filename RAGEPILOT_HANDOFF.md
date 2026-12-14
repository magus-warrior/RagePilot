# RAGE PILOT · Camry handoff · December 14, 2026

**Mission** — Make Aggressive feel like an attentive human driver. Pull away promptly, keep accelerating through the midrange, and follow at a small, steady gap without surging or braking late. Center the car reliably in ordinary lanes. In a genuinely wide single lane, let the driver choose the left or right side and hold that position while clearance remains good. Default to center without a choice.

## Start here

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
- At 13:06:07.35 the planner began slowing. No driver brake press was recorded. The stop scene appeared by 13:06:07.39 and the final hold flag at 13:06:23.65. The earlier stop adjustment excluded the active left signal. The close finish remains open. The separate two-frame release pulse was suppressed in replay.
- At 13:11:33 the planner followed a slower radar return. There was no driver braking or stop flag. Compare the new raw vision and fused lead records by model timestamp before judging the association. Radar filtering stayed unchanged.

## Evidence on the device

Read /data/AGENTS.md and the RESULTS.md files in the directories below. The last two contain rollback copies and reversible patches. Raw drive data stays on the device.

- /data/toadpilot/drive-dec14-OFGXjWPe/
- /data/toadpilot/camry-drive-fix-8dnqQbGX/
- /data/toadpilot/takeoff-eF51eUFB/
