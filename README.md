# RagePilot

**Built and tuned for the 2022 Toyota Camry Hybrid.** RagePilot is a personal fork of [FrogPilot](https://github.com/FrogAi/FrogPilot) and [openpilot](https://github.com/commaai/openpilot), built for drivers who want responsive, predictable control and a choice of driving models.

## Conditional lane centering

On the Camry, open **Settings → FrogPilot → Driving Controls → Steering → Lane confidence**. Drag the slider from 70% to 90% in one-point steps, or tap **Reset to 90%**. Releasing the slider saves the percentage. The controller starts a fresh confirmation period when it picks up a change. Missing or invalid settings fall back to 90%.

The threshold applies to each reliable marking in both one-line and two-line correction. Lower values admit more estimates, including potential false markings. The road-edge, width, driver-input and steering-limit checks still apply. The driving display uses the controller's reported percentage.

The Camry uses FrogPilot torque steering. With two reliable markings in an ordinary lane, the controller compares the model path with the lane midpoint before applying a bounded correction. It checks both lane lines, path agreement at 5 m, 10 m and the speed-dependent lookahead, lane width changes and model frame timing. Conflicting evidence cancels the correction and requires fresh confirmation. Steering input, braking and signaling also cancel the correction. The same checks apply across model selections.

With two steady markings at 5 m/s or faster, the Camry normally checks for a vehicle offset over 10 cm lasting one second. On straight roads and gentle bends, a prediction that stays on the same side can move closer to center without restarting that timer. The correction tapers with the predicted offset and the vehicle's heading. A prediction within 3 cm of center or a vehicle offset within 5 cm ends the correction. The controller uses the same limits in both directions.

For larger offsets on straight roads and gentle bends, correction can start after 0.60 seconds and 13 consecutive model frames. Both markings must meet the configured threshold and reach at least 85% confidence. The vehicle and predicted path must be on the same side, at least 15 cm and 10 cm from center respectively. The lane must stay between 2.7 and 3.6 m wide with no more than 15 cm of variation. Early correction also requires matched steering feedback, valid localization, a clear junction report and no blind spot indication. The same steering limits and correction ramp apply.

When the lane is especially clear, correction can start after **0.35 seconds and eight consecutive model frames**. The path must stay at least 10 cm off center at all three sampled distances, with both line uncertainties at most 25 cm. The width checks apply throughout the sampled path. A lateral change over 8 cm, a return of 6 cm toward the midpoint or a skipped frame restarts the shorter timer. The 0.60-second and one-second checks remain available when their own conditions hold.

A brief steering mismatch cancels the extra command. If the current steering return is fresh and within 3% of the requested command on the full steering scale, the controller can keep the visual measurements for less than 50 ms. The faster check then requires 100 ms of paired feedback within the usual 1% tolerance and a fresh unrestricted model frame. Missing or stale vehicle data cancels confirmation. Diagnostics record the number of control cycles with an extra correction from the shorter window in `strong_early_ticks`.

With one reliable marking, the Camry can request a small correction away from that marking on either side. The reference distance from the **center of the car** to the marking is half the lane width. The controller learns width from 20 stable two-line frames between 2.7 and 3.6 m. The fallback width is 3.09 m, the median of 156 qualifying two-line samples on this Camry. That gives a reference of 1.545 m. After ten seconds without a fresh measurement, wider references fall back to 3.09 m and narrower ones stay narrow until new evidence or a reset.

The one-line check runs from 5 to 35 m/s. The car and its predicted path must both be too close for a full second before correction begins. The controller checks the opposite road edge, other paint, steering feedback, blind spots, calibration, location and junction reports. A reported fork, exit or merge blocks this correction. Missing map coverage can leave a split undetected. The extra lateral acceleration is capped at 0.06 m/s². This correction can reduce an offset without reaching the reference distance. The controller reserves room for the full proposed shift, a 25 cm buffer and three times the model's reported opposite-edge uncertainty at each sampled distance. The margin is a heuristic. It cannot establish actual free space. An uncertainty at least as large as the half-width blocks correction.

Weak markings can flag an apparent widening, but only stable two-line observations can teach a new width. A span over 4.2 m blocks one-line recovery. With a recent measured width, the check also flags spans over 3.6 m that exceed that measurement by more than 50 cm. After a flagged widening, clearance can resume only with matched steering returns, at least 85% confidence in the primary line and a fresh second of consistent evidence. The wider span must stay between 3.7 and 4.2 m and vary no more than 15 cm across the sampled path and over time. The opposite line can veto a correction. It cannot authorize movement toward the primary line. Diagnostics separate the reference from the car center and the estimated body-to-line gap. The one-line and two-line counters count control cycles with a requested correction between process startup and the latest status update.

### Wide lanes and openings

When both lane markings meet the confidence setting and reach at least 85%, the Camry can offer a side choice in a wide lane or while the lines are separating ahead. The controller checks five consecutive model frames over at least 0.20 seconds and uses a three-second input window. The display shows **Tug left or right** or **Tug for side**. A short steering press and release selects that side. It requires a neutral sample first, at least two same-direction samples 30 ms apart at 60 driver torque units or more, and a return to neutral within 90–450 ms of the start. The display acknowledges the selection for 1.5 seconds.

Without a selection, a marking with at least a five-point confidence advantage in 10 of 13 consecutive frames becomes the reference. A tie preserves the previous side. An initial tie keeps the midpoint. The choice is temporary and only applies to the current continuous pair of markings. Losing a marking, a steering override after selection, braking, signaling, a reported junction or a break in the required inputs clears the choice.

A widening can collect a preference early. It cannot authorize steering through a split. A side correction requires 13 consecutive frames of parallel markings between 3.7 and 4.2 m apart, with at most 15 cm of width variation. The controller checks the selected line at 5 m, 10 m and the lookahead, then needs a full second of persistent error. The reference gap from the center of the car is half the learned ordinary lane width with a minimum reference of 1.545 m. The controller can move its reference up to 30 cm from the midpoint. It can keep a closer existing position if the gap permits. The additional acceleration is capped at 0.06 m/s². These are model-based references. They cannot guarantee a physical clearance.

A single trusted line can request extra clearance away from the line. Lane changes, merges and freeway exits remain separate from the side preference.

### Display and diagnostics

The driving display reports the latest centering state. The controller checks two consecutive Toyota steering returns against the corresponding requests. A brief timing mismatch counts as resolved only when both returns match exactly and the latest request is within 1% of the returned command. A repeated fresh return can preserve lane observations briefly while correction pauses. Stale feedback, an unresolved steering limit, or loss of steering authority blocks correction.

On the Camry, Traffic Mode blends back toward the selected driving headway between 2 and 6 m/s. If the traffic setting already gives more room, it is preserved. A lead pulling away no longer divides the selected following time.

With responsive takeoff and improved stop-and-go enabled, a confirmed Camry restart can suppress residual braking bias in the Toyota controller for up to one second at standstill. The correction follows the rate-limited request and ends on motion, cancellation or driver input. In Traffic Mode, if wheel motion precedes the model clearing its stop, the planner can retry the transition from creep for up to 0.20 seconds from the last stopped radar sample. It updates the solver once, only after the stop clears and the same lead is still pulling away with sufficient room.

The driving display shows a direction for fresh route instructions at forks and exits, and a traffic reminder at merges. Without route guidance it can flag a possible split after two consistent matches to local one-way map geometry. Nearby parallel roads, missing tiles or stale location data can suppress hints. The map describes road connections without identifying the current lane. The driver chooses and steers through the branch. While a fork or exit hint is visible, a brief steering press and release can show “Left tug detected” or “Right tug detected” for 1.5 seconds. A green check marks the acknowledgment. On this Camry, the display also recognizes lighter pulses of at least 60 driver torque units. It requires neutral input before and after the pulse, at least two samples in the same direction and a duration of 90–450 ms. The steering controller's driver override threshold is unchanged. The acknowledgment confirms an input only. The driver still steers through the split.

Trip diagnostics record junction source, distance, direction and camera evidence alongside steering input and the reason for withholding correction. The optional `RAGEPILOT_SHADOW=1` recorder is off by default and is independent of the active controller.

The repository, storage keys and API retain the ToadPilot name for compatibility.

## Live diagnostics

From the checkout, run `PYTHONPATH=. python3 tools/ragepilot_watch.py --seconds 300 > /tmp/ragepilot-watch.jsonl`. Read that one file for additional analyses. The monitor checks reader capacity before connecting and uses the copy of vehicle state in `frogpilotCarState` with the original timestamp. The steering-delay learner uses that copy too. Opening too many direct `carState` readers can reset subscribers and interrupt calibration and localization. If the monitor reports a full queue, use the existing recordings under `/data/toadpilot/diagnostics/`.

## Driving icons

The [driving display](docs/assets/ragepilot/drive-display.jpg) shows a pair of icons below the speed sign. The left icon describes the extra lane correction. The right icon shows automatic speed control. A navigation cue temporarily replaces the right icon. Large alerts take priority.

[View icon examples](docs/assets/ragepilot/drive-icons.png)

| Left icon | Meaning |
| --- | --- |
| Green inward arrows | The latest controller sample requested a centering correction. |
| Green line and arrow | The line marks the reliable side. The arrow shows the requested correction away from it. |
| White car between lane lines | No extra correction was requested. This does not establish the actual lane position. |
| Blue dots | Checking whether the offset persists. |
| Amber pause with dashed lines | Lane confidence is too low. |
| Amber steering wheel | Steering limit reported. |
| Amber pause with solid lines | Another condition paused correction, such as braking, low speed or a maneuver. |
| Gray slash or question mark | Off or unavailable, respectively. |

The blue dial means automatic speed control is active. A blue car with two bars means the radar service also reports a lead. The two bars have a fixed size regardless of following distance. A gray slash means speed control is off. A question mark means current control data is unavailable.

## Which Camrys?

| Vehicle | Status |
| --- | --- |
| **2022 Camry Hybrid** | Primary development and testing vehicle |
| **2021–2024 Camry Hybrid** | Related years using the same `TOYOTA_CAMRY_TSS2` platform; each vehicle still needs verification |
| 2018–2020 Camry Hybrid, 2025+ Camry, other Toyota/Lexus models | Outside this build's validated scope |

The reference device is a **comma C3 Lite running AGNOS 10.1**. Sharing a vehicle fingerprint does not prove that another year's steering firmware or behavior matches. This fork also contains steering research tied to specific EPS and Panda firmware; those settings are not a general upgrade for every Camry. See the [vehicle definitions](selfdrive/car/toyota/values.py) and [safety information](docs/SAFETY.md).

## What you get

- **Smoother braking:** releases mild braking gradually to reduce abrupt changes. Stronger requested braking takes effect immediately.
- **Smoother stop finish:** softens the last part of a gentle stop while preserving the stop request and standstill hold.
- **Stop-and-go improvements:** responsive takeoff, restart handling, and optional automatic Traffic Mode.
- **Optional research controls:** steering-delay learning, longitudinal coordination, accelerator-override learning, hill compensation, and camera timing checks.
- **Model choices:** North Dakota as the legacy fallback, plus ten integrated modern models.
- **Rainbow Road styling:** vivid rainbow accents, dark purple surfaces, and a matching web interface. Rainbow Path is a separate display option.

## Getting started

This is a device-specific research branch, not a fully packaged clean-device installer. **Start with a working, compatible comma installation and keep a backup.** Model downloads and their matching runtimes are separate from the Git checkout.

1. Use repository **`magus-warrior/ToadPilot`**, branch **`RagePilot`**. The original `frogpilot.download` URL installs upstream FrogPilot, not this fork.
2. Follow the [manual setup guide](docs/TOADPILOT_SETUP.md). Keep the car off while installing or changing models.
3. Confirm that the device correctly recognizes your Camry. Do not force a fingerprint to bypass a mismatch.
4. On the same Wi-Fi network, open **`http://<device-IP>:8082/tools`** on your phone or computer. Find the device IP in its network settings.
5. Review the RagePilot controls there. Keep unfamiliar research settings off until you understand them. Change one setting or model at a time.

Existing installations keep their saved driving settings. A new user's defaults can differ from the development car's settings.

## Models

**North Dakota** is the retained legacy fallback. The modern choices are:

| Model family | Choices |
| --- | --- |
| Regret Driven Framework | V4, V5, V6 |
| Other modern models | Pop Model V2, South Carolina, MacroStiff, Watermelon Indigo V11, Terrific Super Fantastic Do Over, Rebellious Hope, Deep RL 3 V2 |

Only installed modern models appear in the selector. Each needs its exact model file and matching runtime; copying a `.pkl` into `/data/models` is not enough. Follow the [model installation guide](selfdrive/toad_modeld/README.md). Select modern models explicitly; they are excluded from random selection. North Dakota remains available when its fallback file is installed.

The catalog excludes older model downloads. On the development car, **South Carolina** is currently selected. This is a comparison starting point, not a claim that it is best for every driver.

## Testing and limits

The seven latest model additions passed synthetic inference, message serialization, and offroad camera checks on the reference device. The relevant model/control tests passed **60 tests**, and the web interface passed **41 tests**. Short camera runs do not establish road quality or sustained driving performance.

This software assists a responsible, attentive driver. It does not make the car autonomous. Experimental Mode can still slow unexpectedly, and the driver must be ready to take over. Read the [limitations](docs/LIMITATIONS.md) before use.

## Help, credits, and license

Report problems in [this repository's issues](https://github.com/magus-warrior/ToadPilot/issues), including your vehicle year/trim, device, selected model, settings, and relevant logs. Do not post account tokens or private routes.

Thanks to the openpilot, FrogPilot, StarPilot, tinygrad, and contributing communities. The [original FrogPilot README](README.frogpilot.md) preserves upstream information and credits. See [LICENSE](LICENSE) and individual component licenses. This is research software supplied without warranty.

## Offline steering experiments

Run `PYTHONPATH=. python3 tools/ragepilot_sim.py` in the checkout. It compares a biased model path with conditional centering, then tests a temporary position preference in widening lanes. The choice timer controls selection. Widening ending, decreasing clearance or a missing boundary cancels the temporary target. The simulated car takes time to settle afterward. The experiment uses idealized geometry and a synthetic vehicle. It has no connection to steering, navigation or CAN.
