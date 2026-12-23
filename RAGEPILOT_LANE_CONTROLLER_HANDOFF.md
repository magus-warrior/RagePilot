# RAGE PILOT · lane-midpoint controller · handoff

Written December 23, 2026 for whoever builds the next lateral controller on the Camry (TSS2 Hybrid). Branch `claude/dreamy-mayer-y8a2dg`, based on `RagePilot`. Read the December 23 section of `RAGEPILOT_HANDOFF.md` first; this file is the plan for what comes after it.

## The problem in one paragraph

The driving model picks its own lateral position in the lane. On this car it often sits left of the painted midpoint and stays there. Everything built so far is a small correction added to the model's `desiredCurvature`. The model re-plans back toward its preferred line every frame, so a correction is in a permanent tug of war with it. The driver's requirement is simple: on a marked lane the car goes to the midpoint once and stays there until the lane lines stop being trustworthy.

## Where things stand

- **v20 (retired):** confirm, ramp, hard reset. Produced a stream of small corrections and never settled. Kept as class `PathRecovery`, reachable only with `conditional=False`, which the Camry never uses.
- **v21 (current, `SteadyCentering`):** one continuous trim with a slow integral that learns the steady correction cancelling the model's pull. Bound 0.30 m/s² and 0.0015 1/m. Simulated only; the driver is testing it now.
- **Why v21 is not the end state:**
  - It can only cancel the model, so it is limited by its bound and slow to arrive (the integral takes 10–20 s).
  - It only measures on near-straight road (`|model curvature| ≤ 0.0015 1/m`); in a bend it freezes and fades, and the model's bias returns.
  - The stiffest synthetic model still leaves about 10 cm.

No on-road data exists for v21 yet. If the drive log shows `centering_at_limit` true with `centering_filtered_offset_m` off zero, or the offset returning in every gentle bend, that is the evidence for this controller.

## What to build

A lane-midpoint controller that **computes the steering curvature from the lane lines** when they are trustworthy and hands back to the model when they are not. The model's preferred line does not enter the command while the lane controller holds authority.

### Command

Work in lateral acceleration, convert to curvature with `1/v²`, as `SteadyCentering` does.

```
a_feedback   = Kp * e  +  Kd * e_dot  +  integral
k_lane       = lane_curvature_feedforward  +  a_feedback / v²
k_out        = k_model  +  w * (k_lane - k_model)        # w in [0, 1]
```

- `e` is `geometry.lane_offset - target` (metres, filtered). `e_dot` is `speed * geometry.lane_slope`, the car's lateral speed relative to the lane. Both already exist in `lane_geometry()`.
- `lane_curvature_feedforward` is the lane's own curvature (`geometry.lane_curvature`). This is what lets the controller keep authority through gentle bends, which v21 cannot.
- Start from a critically damped second-order response: `Kp = ω²`, `Kd = 2ω` with `ω` about 0.5–0.6 rad/s (so `Kp ≈ 0.25–0.36`, `Kd ≈ 1.0–1.2`). Steering delay on this car is roughly 0.25–0.4 s; keep `ω × delay` under about 0.25.
- The integral is now only for steady disturbances (road crown, crosswind, steering offset), not for fighting the model. Keep it small and conditional, as in v21 (`KI`, `SETTLED_SPEED`, anti-windup).
- Keep v21's 2 cm soft dead band and 0.3 s filter as a starting point. Lane paint jitters by a centimetre or two per frame.

Writing the output as `k_model + w * (k_lane - k_model)` means it still fits the existing plumbing: `ModelPathRecovery.update()` returns `curvature + trim`, and the trim is `w * (k_lane - k_model)`. Nothing downstream needs to change.

### Hand-over weight `w`

- Ramp `w` toward 1 over about 1 s when all of these hold; this is v21's `measure` mode: two confident lines, consistent geometry, sane and steady lane width, speed 5–35 m/s, no blinker, no lane change, steering not limited, driver not steering.
- Raise the curvature gate. v21 uses 0.0015 1/m on the model's curvature. With feedforward the limit should be on what the lane fit can represent; start near 0.004 1/m and let simulation and logs decide.
- Ramp `w` toward 0 over 1–2 s on doubt (v21's `hold` conditions), quickly on a manoeuvre (`release`), and to 0 at once for the driver (`driver`).
- When `w` falls, do **not** let the car slide back to the model's line in one move. Fall back to v21's stored trim (keep `SteadyCentering` running in the background as the fallback layer) or fade slowly.

### Disagreement guard (the main new risk)

With `w = 1` the model no longer steers. If the model is deviating on purpose (a fork, construction, a parked vehicle, a cyclist, a lane that ends), the lane controller would hold the paint and ignore it.

- Track `|k_lane - k_model| * v²`. Small, steady disagreement is the bias being removed and is fine. Large or growing disagreement means the model sees something the lines do not.
- Start with: above about 0.5 m/s² for more than 0.3 s, or `|geometry.path_bias| > 0.5 m` (already a `hold` gate), drop `w` and give the model the wheel.
- Bound the trim itself as a hard envelope as well (for example 0.6 m/s²), so a bad lane fit cannot command more than that away from the model.

### Lane measurement limits to know about

- `lane_geometry()` fits a quadratic to five samples over 0–10 m. That is a short baseline for curvature; `lane_curvature` will be noisy. Either filter it (0.5 s) or extend the fit further ahead before trusting it as feedforward. Compare it against the model's curvature in logs on clean bends to judge its quality.
- Geometry returns `valid=False` when either line probability is under the confidence slider (default 90%) and reports `changing_width` at exits and merges. Those cases must hand back.
- A lane that widens slowly moves the midpoint with it. Exits with a gently diverging line are the classic way a lane-following controller follows the wrong line. Test this case explicitly.

## Code map

| What | Where |
| --- | --- |
| Entry from the control loop | `selfdrive/controls/controlsd.py`, `_camry_path_curvature()` (line ~879) and its caller (~999) |
| Wrapper, gating, wide-lane and one-line logic | `ModelPathRecovery.update()` in `selfdrive/toad_modeld/path_recovery.py` (~587; mode selection ~720–745) |
| Current law | `SteadyCentering` in the same file (~247) |
| Lane measurement | `lane_geometry()` and `LaneGeometry` in the same file (~371–490) |
| Steering-return check | `CamryCenteringFeedback` in the same file |
| Downstream limits | `clip_curvature` in `selfdrive/controls/lib/drive_helpers.py` (5 m/s³ jerk, 3 m/s² lateral acceleration) |
| Torque controller | `selfdrive/controls/lib/frogpilot_camry_torque.py` |
| Status for logs and the UI | `ModelPathRecovery.status`, `selfdrive/frogpilot/diagnostics.py` |

**Sign convention** in `path_recovery.py`: positive lane offset means the car is left of the lane midpoint, and positive curvature steers right. `test_steady_centering.py` pins this down; check against it before trusting any sign in this file.

**Suggested shape:** add a `LaneMidpointController` class next to `SteadyCentering`, call it from the `conditional` branch of `ModelPathRecovery.update()` where `self.steady.update(...)` is called now, and select between the two with a param so the driver can A/B them on the same road. Bump `path_recovery_version` to 22 when the new one is active.

## Do not change

- Toyota and Panda safety limits, and the torque controller. This work is entirely upstream of `clip_curvature`.
- Driver override: steering torque from the driver ends lane authority in the same tick.
- Wide-lane side choice (0.06 m/s² bound) and one-line clearance (0.12 m/s²). They are separate features sharing the wrapper; keep their tests passing.
- UI status vocabulary. The prebuilt C++ UI reads `centering_condition`, `path_recovery_state` (`recovering`, `centered_or_recovering`, `paused`, `gated`), `path_recovery_active` and `path_recovery_curvature_delta`.

## Testing offline

The device's compiled modules are ARM-only. `tools/ragepilot_offline/` holds a small stand-in for them so the Python tests import on a desktop.

```bash
PYTHONPATH=tools/ragepilot_offline:. python3 -m pytest selfdrive/frogpilot/tests/test_steady_centering.py selfdrive/frogpilot/tests/test_lane_confidence.py selfdrive/frogpilot/tests/test_single_line_clearance.py selfdrive/frogpilot/tests/test_wide_lane.py selfdrive/frogpilot/tests/test_diagnostics.py selfdrive/frogpilot/tests/test_starpilot_path_recovery.py -p no:cacheprovider -q
```

```bash
PYTHONPATH=tools/ragepilot_offline:. python3 tools/ragepilot_centering_sim.py
```

Packages needed: `pycapnp numpy pytest setproctitle libusb1 smbus2 pyzmq casadi sentry_sdk tqdm pycryptodome flask requests`.

Known state: 34 longitudinal tests in `test_camry_v20.py` and `test_camry_drive_regressions.py` fail under the stand-in, before and after the centering work. They were not diagnosed; run them on the device before treating them as real.

### The simulator needs extending

`tools/ragepilot_centering_sim.py` drives the real `ModelPathRecovery` at 100 Hz against a synthetic model that behaves like a spring toward its preferred line. It is straight-road only. For the new controller add:

1. Curved road: constant-radius bends and curvature ramps, so feedforward and the raised curvature gate are exercised.
2. A model that deliberately leaves the lane (fork, obstacle avoidance), to prove the disagreement guard hands back in time.
3. A slowly diverging line (exit) and a width change, to prove the controller does not follow the wrong line.
4. Hand-over events mid-bend: paint fading, blinker, driver override.
5. Roll or crosswind as a steady lateral disturbance, to exercise the integral.

The synthetic model is a guess. Use it to rule out oscillation, steps and wind-up, not to predict on-road centring.

### Acceptance targets

- Straight, model preferring 22–35 cm to either side: mean offset under 2 cm, rms under 3 cm, reached within 5 s of `w` reaching 1.
- Bends up to the new curvature gate: rms under 6 cm with no step when authority changes.
- No step larger than 0.01 m/s² per 10 ms tick except on driver override.
- Stable across the simulator's sweep of speed, model stiffness, damping and 0.1–0.5 s steering delay.
- Deliberate model deviation: `w` under 0.2 within 0.5 s.
- Existing wide-lane, one-line, lane-confidence and diagnostics tests still pass.

## Suggested order

1. Read the v21 drive log first. It tells you how hard the real model pulls and how noisy `lane_curvature` is, which sets `ω`, the filter and the curvature gate.
2. Extend the simulator (items 1–5 above) and confirm v21 behaves as expected in the new cases.
3. Build `LaneMidpointController` behind a param, straight road only (`w` gated exactly like v21's `measure`), and match or beat v21 in simulation.
4. Add feedforward and raise the curvature gate.
5. Add the disagreement guard and the fallback to v21's trim on hand-back.
6. Tests in the style of `test_steady_centering.py`, status keys for the new law (`w`, disagreement, feedforward, reason for each hand-back), then a first drive on a clear, straight, well-marked road with hands on the wheel.
