# Camry steering handoff · v65

Apex can keep tracking through a brief confidence dip on both lines. It requires an existing lock, both probabilities at least 80% and at or above the selected floor, both standard deviations at most 12 cm, width spread at most 5 cm ahead and at most 15 cm across eight frames. It continues to measure both lines. The 200 ms window runs from the last trusted frame and cannot renew on a dip. Width, disagreement, driver and steering return vetoes remain. Pulse and Solo are unchanged.

## Steering mode

Go to **Settings → RAGE PILOT → STEERING → Steering mode**, above Lane Confidence. The selection saves immediately. Switch Toyota cruise MAIN fully off and back on. [Controls](selfdrive/controls/controlsd.py) switches modes with MAIN off once cruise, steering and acceleration control are inactive and a fresh steering return is zero. Cancel alone leaves MAIN on. The next drive also reads the saved selection.

- **Apex** is the default when the setting is unset. It follows the two-line midpoint and checks for disagreement with the model.
- **Pulse** shares the motion estimate with Apex and uses its own response and fallback corrections.
- **Solo** follows the model through the Camry torque loop.

Verify a fresh `path_recovery_version=65` and `centering_mode=apex` before scoring. The first load needs a software restart. Cruise MAIN applies mode choices within the running version.

## Next drive

On December 23, Apex v64 twice switched to the model while 16–17 cm left. In a four-second simulation, v65 reduced mean offset from 11.7 to 7.8–8.0 cm and briefly crossed by up to 3 cm. Check both peaks and time within 5 cm. The earlier marked crossing persisted. Three freeway replays were unchanged. A longer city replay added two discrepancies over 15 CAN units after fallback. Check the two-publication delay, EPS torque and pending command at the next handoff. Pulse stays on hold.
