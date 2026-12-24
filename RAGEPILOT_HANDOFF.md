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
