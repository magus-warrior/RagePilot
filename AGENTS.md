## Steering changes

**Fix the decision that first went wrong.** When the user asks for an inline correction, change the calculation that makes that decision. Do not substitute a downstream hold, cooldown, re-entry delay, display change or extra correction after the model takes over. An offline proposal or handoff does not fulfill an implementation request.

1. **Identify what ran.** Read the current handoff. Check the running controls process, its checkout and start time, boot ID, fresh controller status, model, mode and settings. A saved preference, version number or file on disk alone cannot establish which code ran. Preserve the failing recording and baseline before editing. Develop unverified steering changes in an isolated worktree so a restart cannot load them.
2. **Locate the first failure.** Trace the active calculation on the reported event. Separate a display change, a real lane exit, model fallback and drift during continuous tracking. Compare position and estimate from the same publication. Join camera frames by model timestamp and pair steering returns with the earlier requests that produced them. Treat stale or missing data as unknown. State what would disprove the suspected cause.
3. **Test the mechanism.** Reproduce the failure on the original build. Compare the candidate on identical inputs, with the same model and settings. For a regression include the last known good version when available. Isolate changes so each claimed improvement has its own evidence. Add a regression test that fails on the original behavior and passes on the candidate.
4. **Verify the outcome before installation.** Record the failing window, before and after measurements, regressions and rollback location. Passing tests alone cannot establish a steering improvement. Fixed-input replay can establish a decision change. Use a closed-loop comparison to evaluate predicted motion and fresh drive data to claim actual improvement. If the candidate never activates, measurements are unchanged, the failure persists or a new regression appears, keep that candidate out of both the source install and the running device checkout. Continue diagnosis with a different test or hypothesis. Keep unrelated verified fixes separate.
5. **Report accurately.** Distinguish proposed, implemented, installed, loaded and verified on the vehicle. Say which requested behavior remains unresolved. A general request to install or push everything does not establish experimental performance. If the user explicitly requests a particular unverified build for evaluation, identify the uncertainty and preserve the baseline and rollback. Never present the experiment as a verified fix.

### Apex width and swing checks

- For widening, trace both the short width check and the longer opening detector. Record left and right boundary motion, midpoint, confidence, uncertainty, history resets and the first condition that failed. Test parallel paint jitter, a temporary dip aging out of history, repeated threshold crossings and genuine splits on both sides.
- For hysteresis, specify and implement the entry and clear conditions in the detector itself. Test both directions around each threshold on distinct camera frames. Show whether a false **first exit** was prevented. A longer recovery wait can reduce switch counts while increasing time on model steering. Measure both, plus time to full lane authority. Reject delayed detection of real forks or loss of driver override, evidence checks, steering feedback checks or vehicle limits.
- For swings, follow the measured midpoint through the estimate, road curvature, feedback, final request, returned command and wheel response. Compare first-second and full-run offset, time outside 10 and 20 cm, time to return within 5 cm, overshoot and repeat drift. A steady Apex label or matching command values alone cannot establish improved centering.

## Copying and installing files

- Copy and install verified files in the source and device checkouts for the next start without waiting for cruise MAIN off, a gear selection, Park, standstill, wheel speeds, inactive commands, fresh vehicle telemetry or an offroad transition. This applies while driving too. Keep the steering verification and rollback requirements above.
- A file install leaves the current processes running. When the user asks for a pending restart, leave activation for later. Apply the reboot checks below only when performing a reboot and honor any explicit approval already given.

## Web app reboot

- Never require Park, standstill, a gear selection or a wheel-speed check for a device or model reboot. Use cruise MAIN off as the vehicle condition. Cancel alone leaves MAIN on. Keep the reboot action available in Drive for urgent use.
- Confirm fresh telemetry and inactive steering and acceleration commands, including Always-On Lateral. Preserve pairing and explicit confirmation. Never trigger a reboot just to test the button.
- Check the running screenless web app and the source checkout. Verify both the prompt and backend with cruise MAIN off in Drive. Keep Park requirements for unrelated body controls separate.

## Orange Pi and Apex Vision

For accessory, perception and 3D replay work, start with [the shared handoff](APEX_VISION_HANDOFF.md). Use its sync check to read the latest Pi notes before editing shared files. Use [the steering handoff](APEX_HANDOFF.md) for Apex steering work.
