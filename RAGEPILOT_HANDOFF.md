# Camry steering handoff · v64

On `feature/camry-lane-midpoint`, Apex and Pulse compare observed lane motion with estimated drift and reduce the steering bias carried out of a bend. The position update stays at 9%. Solo, the speed floor, driver override, model disagreement checks, Toyota limits and following distance are unchanged.

## Steering mode

Go to **Settings → RAGE PILOT → STEERING → Steering mode**, above Lane Confidence. The selection saves immediately. Switch Toyota cruise MAIN fully off and back on. [Controls](selfdrive/controls/controlsd.py) switches modes with MAIN off once cruise, steering and acceleration control are inactive and a fresh steering return is zero. Cancel alone leaves MAIN on. The next drive also reads the saved selection.

- **Apex** is the default when the setting is unset. It follows the two-line midpoint and checks for disagreement with the model.
- **Pulse** shares the motion estimate with Apex and uses its own response and fallback corrections.
- **Solo** follows the model through the Camry torque loop.

Verify a fresh `path_recovery_version=64` and `centering_mode` before scoring. The faster position estimate was an offline experiment. It has no UI switch.

## Next drive

The December 23 marks were on Apex v63. At 38 mph the offset grew from 12 to 50 cm left during 6.9 s of continuous tracking. At 76 mph Apex twice reported disagreement before driver input. Compare `drift_mps` with `projected_rate_mps` and `push_mps2` with `applied_push_mps2`. Check both boundaries, the actual center crossing, both peaks, recovery time and the return paired two publications back.

The v64 simulation reduced the slower peak to 21–24 cm across three responses. The faster replay had one reversal and no disagreement exits, with a slightly larger initial left peak. Six freeway replays had four more discrepancies over 15 CAN units at handoff or fallback than v63, zero during direct tracking and more command variation. Recheck those transitions. The first v64 drive is pending.
