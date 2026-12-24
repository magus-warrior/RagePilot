# Lane midpoint controller design and test plan

Read [the current handoff](RAGEPILOT_HANDOFF.md) first. This updates [Claude's December 23 design](https://github.com/magus-warrior/ToadPilot/blob/35ad2080497c99f7f112ed4db5979576a6873c40/RAGEPILOT_LANE_CONTROLLER_HANDOFF.md) for the merged `RagePilot` branch.

## Apex implementation

On `feature/camry-lane-midpoint`, `LaneMidpointController` implements the experimental law below with ω = 0.60 rad/s, a 0.30 s filter, bounded conditional integral and a one-second authority ramp. It uses the existing two-line arc and per-tick achievable step. A sustained widening with one stationary boundary, a path bias above 0.50 m, or lane/model acceleration disagreement ends acquisition or tracking. Withdrawal on a fresh unequal steering return is limited to 150 ms and moves toward fallback. A driver or invalid-evidence veto is immediate.

The first matched simulation against Pulse v60 at 20 and 27 m/s reduced mean absolute offset from 2.82 and 2.88 cm in Pulse to 2.47 and 2.59 cm in Apex. Request reversals increased. A steady 0.05 m/s² lateral disturbance increased the mean absolute error from 2.87 to 4.13 cm. Matched delayed-response tests improved some rightward peaks and worsened some left rebounds and slowdown recovery. These are open tuning problems for Apex. Three recorded freeway windows had zero >15-unit return mismatches during active direct tracking; there were added and removed mismatches during fallback. Use the same recorded windows when changing the gains.

## Corrected Pulse comparison

The merged Pulse v61 estimator from `47391087` learns a neutral lateral acceleration from measured lane direction and displacement. It propagates changes in preview curvature without using the absolute preview as motion evidence. Apex continues to estimate drift from the observed lane tangent and midpoint. Both use recovery version 61 and report their selected mode. Compare the controllers on separate actual and observed arc functions with the simulator's `bend=(road, seen)` argument.

## Goal and starting point

With two trustworthy lines the Camry should approach the painted midpoint once and then hold it. A model that prefers a different position can keep steering back there when a correction switches off. Look for a remaining signed bias, repeating bursts, and crossings of the midpoint. Report each one separately.

Claude's v21 `SteadyCentering` keeps a slow integral to oppose a persistent model bias. Its ordinary cap is 0.30 m/s² and its curvature cap is 0.0015 m⁻¹. A bend can cause it to hold and fade. It needed about 25 seconds to reach the 5 cm band on the matched straight-road case. Its full-strength fade on weak paint takes up to 11 seconds. Keep this historical law isolated while testing alternatives.

On the Camry torque path, v60 uses `SteadyLaneReference` to select absolute lane curvature from 10 to below 35 m/s. It estimates offset, drift and a sustained lateral acceleration from the lane boundaries and wheel response. Compare highway tracking with the v59 fallback above 25 m/s. Count a brief hold of the last curvature separately from direct tracking.

## Proposed experiment

Compute the desired curvature from a lane feedforward term and a feedback term. Positive lane offset means the car is left of the painted midpoint. Positive curvature turns right. Positive Toyota steering effort turns left. Verify both signs with mirrored cases.

```text
e          = filtered(lane_offset - target)
e_dot      = speed * lane_slope
a_feedback = Kp * e + Kd * e_dot + integral
k_lane     = lane_curvature_feedforward + a_feedback / speed²
k_out      = k_model + w * (k_lane - k_model)
```

When the weight `w` reaches 1 the model's preferred line drops out of the target. Use the following values as offline hypotheses.

* Begin with a critically damped response at ω between 0.5 and 0.6 rad/s, Kp = ω² and Kd = 2ω. Sweep steering delay from 0.1 to 0.5 s. Check ω times delay, including combinations above 0.25.
* Compare a 0.3 s filter and a 2 cm soft band against the current continuous gradient. Update the measurements once per fresh camera frame. Recompute the achievable steering step on every control tick.
* Reserve a small conditional integral for steady disturbances. Stop integration on saturation, rapid closing, lost evidence or a limited return. Reset it for a changed reference or driver intervention.
* Estimate road curvature independently from both boundaries. The near fit uses five samples over 10 m. Compare it with the existing longer preview and a filtered estimate on shallow bends and curvature ramps. Document the effect of any extra lag.
* Test a one-second rise of `w` with valid geometry, consistent width, exact fresh steering returns and no maneuver. For doubtful evidence compare controlled withdrawal with immediate fallback. Driver steering must end authority on the same tick. Never use a repeated camera frame to extend permission.

## Disagreement and handoff

A planned deviation can indicate a fork, a parked vehicle, construction, an obstacle or a lane ending. Track both path bias and `abs(k_lane - k_model) * speed²`. Compare gentle bias with sustained and rising disagreement. The original proposal suggested a 0.5 m path offset, a 0.5 m/s² difference sustained for 0.3 s, and an absolute 0.6 m/s² disagreement envelope. These are simulation inputs. They have no authority over the live limits.

Test the delay between withdrawal and actual wheel response. A blind extension of lane authority worsened the 46 mph bend replay. Check the first 150 ms after confidence falls. For a single widening boundary, measure which edge moved, how the midpoint shifted, and whether a side was explicitly selected. Keep single-line clearance and wide-lane choice separate.

## Source map

| Purpose | File |
| --- | --- |
| Active selection, signal freshness and final curvature clipping | `selfdrive/controls/controlsd.py` |
| Two-line measurement history, bend entry and achievable step | `selfdrive/toad_modeld/camry_lane_reference.py` |
| Lane geometry, matched steering feedback and background recovery | `selfdrive/toad_modeld/path_recovery.py` |
| v60 lane estimate, target, feedback hold, slowdown adjustment and final publication | `selfdrive/controls/lib/ragepilot_camry.py` |
| Underlying torque loop | `selfdrive/controls/lib/frogpilot_camry_torque.py` |
| Continuous v21 law and wrapper | `tools/ragepilot_offline/steady_centering.py` |
| Offline benchmark | `tools/ragepilot_centering_sim.py` |
| Recorded steering status | `selfdrive/frogpilot/diagnostics.py` |

## Acceptance tests for the next experiment

1. Run `PYTHONPATH=. python3 tools/ragepilot_centering_sim.py --compare` for the matched straight-road benchmark. Run without `--compare` for the v21 speed, stiffness, damping and delay sweep. Report cases unstable even with the model alone.
2. Extend the simulator to constant and varying curvature, roll or crosswind, slowly diverging paint, deliberate model departures and mid-bend handovers. Include blinker, brake, driver steering, stale data, a changed confidence setting and a missing publication.
3. On straight roads with preferred positions 22–35 cm to either side, aim for absolute mean bias under 2 cm and RMS under 3 cm within 5 s of full lane authority. Report mean absolute error too. On bends up to the experimentally supported gate, aim for RMS under 6 cm.
4. Measure change in selected lateral acceleration separately from change in correction. Investigate steps over 0.01 m/s² per 10 ms except immediate driver overrides. During a deliberate departure, aim for `w` below 0.2 within 0.5 s. Log weight, path disagreement, feedforward and withdrawal reason.
5. Recheck wide-lane, single-line, lane-confidence, diagnostics and driver tests. Preserve the Toyota and Panda limits, UI state names, model selection, longitudinal profiles and sign limiter. Compare the request, reachable pending step, paired software return, observed wheel, yaw and actual midpoint on matched recordings.
