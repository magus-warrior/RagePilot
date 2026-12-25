# Next drive · UI, reboot and Hal

- **Parked first.** The checked-in `ui-abrasax` predates these UI edits. Build and verify the [native UI](tools/native_ui/README.txt) on AGNOS 10.1, retain the working binary and confirm the selected model, camera streams and inference before driving. Skip the drive if startup or alerts look wrong.
- **Still parked.** With fresh telemetry, check both reboot paths. Cruise MAIN on must block them even after Cancel. Cancel the pending request and verify the model stays put. With MAIN and assistance off, check the prompt clears and a confirmed restart works. Missing telemetry should time out. Check Hal at Tools → Hey Hal over trusted HTTPS, including cancellation and music playback.
- **During a normal drive**, leave controls and phone alone. Have a passenger observe the smaller centering symbols, lane marks and lead marker. Check alert visibility and UI lag. After parking, note time, model and any mismatches for log review. No steering or safety changes in this update.

# Camry steering handoff · v66

After acquisition, Apex gives measured lane motion more weight when both the midpoint and the filtered motion disagree with the estimated position and the fitted bend opposes the correction. Inside the bend it can also reduce the bend contribution by up to 0.12 m/s² within the existing feedback limit. Brief confidence and width dips keep the v65 response. Pulse, Solo, driver override, lane checks and Toyota limits are unchanged.

## Steering mode

Go to **Settings → RAGE PILOT → STEERING → Steering mode**, above Lane Confidence. The selection saves immediately. Switch Toyota cruise MAIN fully off and back on. [Controls](selfdrive/controls/controlsd.py) switches modes with MAIN off once cruise, steering and acceleration control are inactive and a fresh steering return is zero. Cancel alone leaves MAIN on. The next drive also reads the saved selection.

- **Apex** is the default when the setting is unset. It follows the two-line midpoint and checks for disagreement with the model.
- **Pulse** shares the motion estimate with Apex and uses its own response and fallback corrections.
- **Solo** follows the model through the Camry torque loop.

Verify a fresh `path_recovery_version=66` and `centering_mode=apex`. Loading the new code requires a software restart. Cruise MAIN applies mode choices within the running version.

## Next drive

On December 23 at 44 mph, v65 tracked both lines for 11.8 seconds but drifted 29 cm right. When the measured midpoint put the car 13 cm right, Apex estimated 8.5 cm right and requested a right turn. The v66 target at that snapshot points left. Check `rate_error_mps`, `arc_trim_mps2`, both boundaries, the final request and the paired return. Measure the peak, time beyond 20 cm and how far the car crosses on return. Some stress simulations increased the opposite peak by up to 2.3 cm. The marked crossing and width handoffs remain open.

## Room to correct in a firm bend (December 24, undriven)

The total request was capped at 0.85 m/s², the value up to which the road arc is accepted. At 0.8 m/s² that left 0.05 m/s² of correction and the car slid outward in the simulator. `SteadyLaneReference.CEILING` is now 1.0. With lines that show the bend ahead (`run(..., preview=True)`), at 27 m/s the peak fell from 46 to 32 cm when the bend is read correctly and from 64 to 37 cm when read at 85%. Straight road and gentler bends are unchanged. The same change is on `feature/camry-lane-midpoint`, with the Pulse and Apex comparison in its controller handoff.
