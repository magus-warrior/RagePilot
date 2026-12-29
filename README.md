<p align="center"><img src="docs/assets/ragepilot/banner.png" width="100%" alt="RAGE PILOT by Abrasax Technologies. openpilot, reimagined. It drives with you, not instead of you."></p>

<h1 align="center">RAGE PILOT: lane centering for openpilot</h1>

<p align="center">
  <a href="#how-to-solve-lane-hugging-on-openpilot"><b>🎯 Fix lane hugging</b></a> ·
  <a href="#the-idea"><b>💡 The idea</b></a> ·
  <a href="#what-makes-rage-pilot-different"><b>🔥 What's different</b></a> ·
  <a href="#hardware-and-vehicle-support"><b>🚗 Vehicles</b></a> ·
  <a href="#getting-started"><b>🏁 Get started</b></a> ·
  <a href="#help-credits-and-license"><b>🙏 Credits</b></a>
</p>

> [!CAUTION]
> # ⚠️ EXPERIMENTAL AGGRESSIVE DRIVING
>
> **THIS IS NOT FULL SELF-DRIVING. IT DRIVES WITH YOU, NOT INSTEAD OF YOU.**
>
> RAGE PILOT is **assistive technology**. The goal is to make *you* a better driver: aggressive, sharp and safe, with you in charge the whole time.
>
> - **Hands on the wheel, eyes on the road, foot ready to brake.** Always.
> - **It can steer, accelerate or brake hard, and it can get it wrong.** Be ready to take over at any moment.
> - **It may not be watching you.** The development setup has no driver-facing camera, so nothing there checks that you are paying attention.
> - **You are responsible** for every mile, for obeying the law and for everyone around you.
>
> Yes, it steers, accelerates and brakes. You are still the driver. If you want to stop paying attention, this is not for you.

RAGE PILOT is a highly aggressive, experimental driver-assistance fork of openpilot. It builds on the work of [FrogPilot](https://github.com/FrogAi/FrogPilot) and [StarPilot](https://github.com/StarPilotHQ/StarPilot), with [openpilot](https://github.com/commaai/openpilot) at its foundation. Both lateral control (steering) and longitudinal control (acceleration and braking) are experimental.

![RAGE PILOT dashboard showing the active model, Camry, Rainbow Road artwork and driving controls](docs/assets/ragepilot/dashboard.png)

*Offroad dashboard with example trip data.*

<img src="docs/assets/ragepilot/rainbow.png" width="100%" alt="">

## The idea

**RAGE PILOT is openpilot reimagined.** It has a reimagined interface, new driving logic and **thousands of miles of real on-road testing** behind it. It is also interactive: you pick a side of a wide lane with a tug on the wheel, and the display shows what the car is doing about it.

**Driving models already see lanes well.** They can still ride left or right of center, and that can spoil a good model within minutes. RAGE PILOT uses what the model already sees, the lane lines, to improve that one piece and bring the car back to the center.

**The model is still there underneath.** When the lines are unclear or the lane check does not hold up, RAGE PILOT drops its correction and falls back to the model.

**So you can judge a model on what matters.** With centering handled separately, you can rate how a model handles curves, traffic, stops and overall feel. You don't have to give up on a good one, or put up with a worse drive, even a short one, because it can't stay centered.

**The speed controller gets the same treatment.** It has its own logic for closing gaps, following, slowing for traffic and pulling away from a stop, with an Aggressive setting for people who want it to keep up.

**The idea is not tied to one car.** Lane lines and models work the same way everywhere, and the goal is to bring this to more cars. RAGE PILOT has been developed over thousands of miles in a Camry Hybrid. [Other supported cars](#other-cars) now get centering, single-line, wide lanes and the speed logic too, through their own steering and brakes. That part is new and has only run in simulation so far. See [vehicle support](#hardware-and-vehicle-support).

<img src="docs/assets/ragepilot/rainbow.png" width="100%" alt="">

## How to solve lane hugging on openpilot

**Lane hugging** (also called lane bias) is when openpilot keeps riding too close to the left or right lane line instead of the center. Common causes are the driving model's own preference, an off-center camera mount and bad calibration.

**Try the simple fixes first:**

1. **Check the mount.** Make sure the device is straight and centered, then reset calibration.
2. **Try another driving model.** Some lean more than others, and it can change from road to road.
3. **Adjust the camera offset**, if your fork has one. A fixed offset can help with a constant lean. It can't adapt when the lean changes with the road.

**What RAGE PILOT does:** most lane centering starts with the driving model's path, then smooths it or nudges it. The model's lean can still come through. **Apex**, our controller for the Camry Hybrid, steers for the middle of the lane lines instead. Once it locks on, the model's path is no longer part of the steering target.

The model stays on as a safety check. If it and the lines disagree too much, or the lines aren't clear, Apex lets go and the model takes over. When only one line can be trusted, a smaller correction uses the remembered lane width to keep the car off it.

**See it for yourself:** drive the same road with the same model in **Solo**, then in **Apex**. Switch under **Settings → RAGE PILOT → STEERING → Steering mode**.

**How well does it work?** Development driving has been good on clear roads, but it isn't perfect. On [other cars](#other-cars), centering is gentler and has not been road-tested yet.

<img src="docs/assets/ragepilot/rainbow.png" width="100%" alt="">

## What makes RAGE PILOT different

RAGE PILOT was inspired by FrogPilot and StarPilot. These three features are its own.

<p align="center">
  <a href="#1-aggressive-lane-centering-with-its-own-controller"><img src="docs/assets/ragepilot/card-centering.png" width="32%" alt="1. Aggressive centering with its own controller, Apex"></a>
  <a href="#2-single-lane-line-driving"><img src="docs/assets/ragepilot/card-single-line.png" width="32%" alt="2. Single-lane-line driving: works with the line it can trust"></a>
  <a href="#3-splits-and-wide-lanes"><img src="docs/assets/ragepilot/card-splits.png" width="32%" alt="3. Splits and wide lanes: tug left or right to pick"></a>
</p>

### 1. Aggressive lane centering with its own controller

**Apex** is the RAGE PILOT steering controller and the default mode. It reads both lane lines, estimates where the car is and how it is drifting, and steers for the middle of the lane. The driving model's path is used while Apex locks on and as a check afterward, so a model that likes to ride one side does not set the target. If the lines and the model disagree too much, Apex lets go.

Change it in **Settings → RAGE PILOT → STEERING → Steering mode**. **Solo**, which follows the model without lane centering, and **CarrotPilot** are also available.

### 2. Single-lane-line driving

When only one marking can be trusted, RAGE PILOT can still use it. It remembers the lane width it measured while both lines were clear, works out how close the car should be to the remaining line, and adds a small correction away from the paint when the car stays too close. The far road edge and any other paint can block that correction.

### 3. Splits and wide lanes

When a lane opens up, RAGE PILOT can ask which side you want. A quick tug left or right picks it, and with no tug it stays with the middle. At a routed fork or exit it shows which way to go and holds back its extra corrections. You steer through the split. [How wide lanes work](#choosing-a-side-in-a-wide-lane).

## Also in this build

- **Gas and braking** use the FrogPilot longitudinal planner with its own following, approach braking, stop finishing and restart behavior. Sudden stops can still produce hard braking.
- **A redesigned interface** pairs Rainbow Road with the Abrasax compass and red and yellow accents. The dashboard puts the active driving model, **Gas / Brake** and **Driving controls** up front. The [driving display](#driving-icons) shows when the controller is checking the lane, correcting or paused.

### A small steering fix for left and right turns

While porting StarPilot's steering response, we found that a quick turn in one direction could be mistaken for a turn that was ending. That paused the built-up steering correction at the wrong time. RAGE PILOT [compares the size of the turn](selfdrive/toad_modeld/starpilot_response.py#L139-L141), so both directions are treated the same.

This applies to the StarPilot-based steering response. Apex has its own controller and doesn't use that check.

## Choosing a side in a wide lane

When **Wide lane · Tug left or right** appears, briefly press the wheel in the direction you prefer and release within the three-second choice window. **Left selected** or **Right selected** acknowledges your choice. With no tug, the midpoint stays the reference. A stronger marking alone cannot choose a side.

The camera first measures the ordinary lane over 13 consecutive frames spanning at least 0.55 seconds. It uses their median width. If the first and last four frames differ by more than 1.5 cm on average, the controller keeps the previous reference and lets it age. When the last 13 widths span more than 3 cm and 13 earlier frames are available, it also checks that the two median widths agree within 3 cm. This helps keep a slow widening from raising its own trigger. Within the next 10 seconds, the lane must widen by **at least 65 cm** and measure **4.05 to 4.2 m** at the car and at all five points ahead. The prompt requires eight consecutive frames spanning at least 0.35 seconds. Once open, the full-width check allows 4.0 m with 60 cm of growth. A brief narrower reading can retain the prompt alone while steering evidence resets. Width variation across those distances and frames must stay within 15 cm. Both markings must meet the selected lane confidence for the ordinary measurement, the prompt and the selected side. A wide lane also requires line position standard deviations of at most 0.25 m. Lines fanning out toward an exit do not qualify.

An unanswered prompt has one three-second window. An interruption clears any partial tug and cannot extend the deadline. The next window requires 13 steady frames in an ordinary lane at most 3.6 m wide. A lost selection always requires another tug.

The controller waits for 13 steady frames and a persistent offset before requesting a correction. It can move the reference up to 30 cm from center or retain a closer position when clearance permits. Losing either line, braking, signaling, steering override or a reported junction clears the preference. The acknowledgment confirms the input. Steering still depends on the measured offset. The steering status includes the ordinary width and its age, the latest time that a maneuver or loss of clearance cleared it, the minimum and maximum candidate widths, and the reason a prompt was withheld.

A fresh route can show **Route left** or **Route right** without waiting for a turn signal. Merges get a traffic reminder. An offline fork requires three consistent approaching reports and a distance within six seconds of travel or 150 m, whichever is shorter. An existing hint can remain within eight seconds or 200 m while matches continue. The steering veto still starts on the first matched pair. A tug acknowledgment at a fork only confirms that the display detected driver input.

## Toyota diagnostics and parked controls

Open **`http://<device-IP>:8082/tools`** on the same network. **Trip diagnostics** shows the steering and speed-control history recorded by this build. **Windows and moonroof** opens the [vehicle controls](selfdrive/frogpilot/fleetmanager/templates/vehicle_controls.html) at `/vehicle-controls`.

On the development Camry, the experimental Toyota diagnostic service supports all four windows individually, in pairs or together. Each window has open, close and short-step controls. The 25%, 50% and 75% positions are timed estimates that start by closing the window. The moonroof has slide open, open step, close slide, tilt up and lower tilt controls.

The [authenticated service](selfdrive/frogpilot/window_control/server.py) must be installed and running. It requires fresh vehicle data, Park, standstill and inactive driving controls. **Diagnostic motor commands bypass factory jam protection.** Keep openings clear. The interface requires confirmation for closing and percentage moves.

<img src="docs/assets/ragepilot/rainbow.png" width="100%" alt="">

## Hardware and vehicle support

**Keep the installed AGNOS version.** Launch and app updates follow the running OS, including a fallback slot. Start with the [runtime check and installation guide](tools/agnos_runtime/README.md) on comma 3, 3X and compatible Lite devices. If a newer OS lacks the legacy prebuilt libraries, the guide includes an optional bench runtime. Hardware support still needs verification on each model.

The [C3 Lite 20.8 upgrade](tools/c3_lite_agnos/README.md) is a separate bench experiment for one TICI revision. Normal installation never runs it. The [screenless startup guide](tools/agnos_runtime/README.md#screenless-startup) covers the offroad web dashboard on this revision.

**One install, automatic startup.** The manager checks the driver camera stream, speaker output and microphone input independently. Missing devices skip their corresponding services. The manager retries as devices come online. The UI and road camera processes can start without those peripherals.

**Standard comma 3/3X is the default configuration.** This is an unverified hardware target. On a car, the manager starts the driver monitoring model, attention monitoring, microphone and alert playback. Missing monitoring data, missing processes or an offline sound card at startup block engagement. A hardware failure never selects Lite mode automatically.

**The optional Lite bench configuration** is only for units built without both the cabin camera and audio. While parked, create the empty file `/data/ragepilot-lite` before launching and restart the software. The marker survives repository updates. Remove it and restart to restore standard mode. Lite has **no camera-based attention checks or audible takeover alerts**. Keep it to bench testing. Never use the marker to clear a fault on a standard device.

Before testing on standard hardware, verify the driver preview, both road streams, live driver monitoring, microphone readings and audible warnings while parked. Check that a missing monitoring process blocks engagement in a bench setup. A running sound process alone cannot confirm speaker output.

The development setup is a **C3 Lite clone running AGNOS 10.1** with road and wide-road cameras and **no driver-facing camera**. This build runs on that setup without a cabin stream. Camera-based driver monitoring is inactive in this configuration. Other C3 Lite units and clones need compatible camera streams, firmware and model runtimes. Hardware sold under the same name can differ.

| Vehicle | Status |
| --- | --- |
| 2022 Toyota Camry Hybrid | Development car, with thousands of miles of on-road testing |
| 2021–2024 Camry Hybrid | Shared `TOYOTA_CAMRY_TSS2` platform. Verify each vehicle and its steering firmware separately. |
| Other cars openpilot supports | [Centering, single-line, wide lanes and the speed logic](#other-cars). New, and not road-tested on other cars yet. Apex and the high-torque steering stay Camry-only because they need its hardware. |

This is supervised research software. The driver remains responsible for steering and stopping. See [limitations](docs/LIMITATIONS.md), [vehicle definitions](selfdrive/car/toyota/values.py) and [safety information](docs/SAFETY.md).

### Other cars

Centering, single-line, wide lanes and the speed logic are all on by default. The car's own steering controller, brakes and limits still do the work.

- **Centering** learns how far the driving model rides from the middle of the lane and slowly shifts it back, by at most 0.12 m/s². It needs two clear lines, 10 to 35 m/s (about 22 to 78 mph) and a fairly straight road.
- **Single line** only moves away from the trusted line, never toward it, by at most 0.06 m/s².
- **Wide lanes** show **Tug left or right**, just like the Camry. Your car's own steering sensor decides what counts as a tug.
- **The speed logic** needs openpilot to control the gas and brakes, plus radar for most of it. The stop-and-go launch and stop smoothing is tuned to the Camry's brakes and stays there for now.
- **It lets go at once** when you steer or signal.
- **To turn the lane features off**, choose **Solo** in **Settings → RAGE PILOT → STEERING → Steering mode**. It then only logs `ragepilot_lane_assist`.

These are new on other cars and have not been road-tested there yet. Start on an easy road and keep your hands on the wheel.

## Driving modes

Pick one and drive. Set your **Aggressive** following distance and the other two follow it.

| Mode | Following distance | Best for |
|---|---|---|
| **Aggressive** (default on a new install) | Yours, 1.25 s unless you change it | Keeping up |
| **Standard** | Aggressive + 0.20 s | Rain, with **Regret Driven Framework V6** |
| **Relaxed** | Aggressive + 0.40 s | Taking it easy |

Standard and Relaxed also speed up and slow down a little more gently. If you set your own distance or response for either one, that value is kept. Rain needs far more room to stop, so if yours is set short, raise it.

**Automatic Traffic Mode** is on by default. It tightens up in slow traffic and eases back out as things get moving. Turn it off under **Driving settings → Automatic traffic mode** on the device's web page.

<img src="docs/assets/ragepilot/rainbow.png" width="100%" alt="">

## Getting started

1. Use [magus-warrior/RagePilot, branch RagePilot](https://github.com/magus-warrior/RagePilot/tree/RagePilot). Some stored settings, device folders and compiled parts still use an older internal name so existing installs keep working.
2. Start with a working, compatible device and a backup. Follow the [manual setup guide](docs/RAGEPILOT_SETUP.md). Model files, matching runtimes and the parked diagnostic service require separate setup.
3. Confirm the detected vehicle and installed model. Open **Driving controls → Steering → Lane confidence** to review the 60–90% threshold. Saved settings carry over on update.

### RagePilot Cockpit

On the same trusted Wi-Fi network, open `http://<comma-ip>:8082/` in a phone browser. The Drive view fits landscape or portrait. Telemetry charts the last minute of device readings. Trips lists completed recording segments. Tools contains vehicle controls, recordings, navigation, phone setup and the display unit selector.

Tap **Free space** to switch between percent and decimal GB. Tap **Model** to review installed models and reboot warnings. Confirmation queues the same gated reboot as the device picker. Reopen Model to cancel a pending request. Without fresh vehicle and control data the request expires after two minutes.

Choose **Install app** while offroad or **Tools → Install RagePilot**. Complete phone setup below and open the trusted cockpit at `https://<comma-ip>:8443/`. Follow the iPhone or Android steps there. The app needs a live connection. If the IP address changes, reopen setup and install from the new address.

While parked and offroad, open **Controls** to change Speed Limit Controller, Automatic Traffic Mode, entry delay, traffic speed threshold and response preferences. The page shows saved settings. The car and selected configuration determine which features apply. Changing cockpit units affects only that browser. The traffic speed threshold is always in mph.

The display uses the diagnostic recorder’s existing samples. Drive recording must be enabled for live driving measurements. A dash indicates missing or unreliable data. The road illustration is decorative. Only the numeric readings come from telemetry. The older Fleet Manager API paths still work for installed clients.

### One-time cruise MAX changes on the Camry

On HTTPS, tap **Cruise** under the speedometer. While offroad, open **Settings → Overview** on the comma, tap **Pair this phone**, and approve the matching code on the comma. Pair from the installed app if you use it. Pairing replaces the previous browser and lasts up to 30 days. Use **Unpair** to remove access.

With active Camry TSS2 longitudinal control and Speed Limit Controller, select a speed and tap **Set** within eight seconds. “Hey Hal, set cruise to 50” preselects a speed for the same tap confirmation. No command engages cruise. MAX changes once by up to about 5 mph. Increases require a current accepted sign and stay within its offset-adjusted MAX. The wheel buttons and new posted limits continue to work. Driver input and stale data invalidate open selections.

### Hal on iPhone and Android

On a private Wi-Fi network, open **Tools → Trust this device** in Fleet Manager. Setup uses the comma’s Wi-Fi IPv4 address on port 8083. The QR code opens the same page on another phone. Hal uses HTTPS on port 8443 at `/hal`. Other Fleet Manager pages, including diagnostics, remain on HTTP port 8082.

**Check the certificate before trusting it.** The setup page uses HTTP. Independently compare the downloaded certificate’s SHA-256 fingerprint with the output from a trusted device terminal.

```sh
openssl x509 -in /data/ragepilot-hal/authority.pem -noout -fingerprint -sha256
```

A trusted root can authorize other websites. Skip installation if you cannot verify it. Never share either PEM file in `/data/ragepilot-hal`. Both contain private keys. Remove the root from each phone if the unit is sold, lost, reset or compromised. Only the public certificate is served for download.

The Hal service starts on TICI with a private IPv4 address on wlan0. It reissues the server certificate under the same root when the address changes or expiry approaches. Reopen setup at the new address or reserve an address on your router. The certificate does not grant microphone permission or add local speech recognition to a browser. If local recognition is unavailable, **Use browser speech** lets you opt into your browser’s speech service for this page. It may send audio for remote processing, including speech before the wake phrase. Keyboard dictation is also available.

## Models

**North Dakota** is the retained legacy fallback. The modern catalog includes these models.

| Model family | Choices |
| --- | --- |
| Regret Driven Framework | V4, V5, V6 |
| Other modern models | Pop Model V2, South Carolina, MacroStiff, Watermelon Indigo V11, Terrific Super Fantastic Do Over, Rebellious Hope, Deep RL 3 V2 |

The selector lists installed models. Each modern model needs its exact model file and matching runtime. Follow the [model installation guide](selfdrive/toad_modeld/README.md). Random selection excludes modern models. Select them explicitly. North Dakota remains available when its fallback file is installed.

## How centering works

<details>
<summary>Confidence, confirmation timing and clearance checks</summary>

On the Camry, open **Settings → RAGE PILOT → Driving Controls → Steering → Lane confidence**. Drag the slider from 60% to 90% in one-point steps, or tap **Reset to 90%**. Releasing the slider saves the percentage. The controller starts a fresh confirmation period when it picks up a change. Missing or invalid settings fall back to 90%.

In Apex with lane memory, 60% lets a fading marking contribute less as its confidence drops, even below 60%. At 61–90%, each marking must meet the selected percentage to contribute. If neither qualifies, Apex releases. Changing the setting clears the remembered width and starts fresh lane confirmation.

For ordinary centering without lane memory and for the wide-lane choice, the threshold applies to each marking. Separate checks for early confirmation, tight bends, torque smoothing and one-line clearance can require higher confidence. Lower values admit more estimates, including potential false markings. The road-edge, width, driver-input and steering-limit checks still apply. The driving display uses the controller's reported percentage.

The Camry uses FrogPilot torque steering. When lateral control becomes inactive it clears the torque integral and steering history while retaining the current tune. With two reliable markings in an ordinary lane, the controller compares the model path with the lane midpoint before applying a bounded correction. It checks both lane lines, path agreement at 5 m, 10 m and the speed-dependent lookahead, lane width changes and model frame timing. Conflicting evidence cancels the correction and requires fresh confirmation. Steering input, braking and signaling also cancel the correction. The same checks apply across model selections.

For an eligible lane midpoint, each marking must meet the selected threshold. Below 90% confidence, a normal midpoint measurement uses at least 13 frames spanning 0.60 seconds. At 90% or higher, it can use eight frames spanning 0.35 seconds. Additional checks apply in traffic and on curves. With path-based guidance at 5 m/s or faster, the Camry normally checks for a vehicle offset over 10 cm lasting one second. On straight roads and gentle bends, a prediction that stays on the same side can move closer to center without restarting that timer. The correction tapers with the predicted offset and the vehicle's heading. A prediction within 3 cm of center or a vehicle offset within 5 cm ends the correction. The controller uses the same limits in both directions.

For larger path-supported offsets on straight roads and gentle bends, early correction can start after 0.60 seconds and 13 consecutive model frames. Both markings must meet the configured threshold and reach at least 85% confidence. The vehicle and predicted path must be on the same side, at least 15 cm and 10 cm from center respectively. The near width must be between 2.7 and 3.6 m and stay within a 15 cm range over the confirmation window. Early correction also requires matched steering feedback, valid localization, a clear junction report and no blind spot indication. The same steering limits and correction ramp apply.

When the lane is especially clear, correction can start after **0.35 seconds and eight consecutive model frames**. The path must stay at least 10 cm off center at all three sampled distances, with both line uncertainties at most 25 cm. All sampled widths must be between 2.7 and 3.6 m with a spread of at most 15 cm. A prediction under 10 cm at any sampled distance restarts this check. A lateral change over 8 cm, a return of 6 cm toward the midpoint or a skipped frame restarts the shorter timer. The 0.60-second and one-second checks remain available when their own conditions hold.

At 12–22 m/s (upper bound excluded), a confirmed midpoint correction can limit the next request to a reachable Toyota command. Above 0.25 and up to 0.50 m/s² of combined demand, only a same-direction increase can be reduced. This requires a previously paced correction that reached its 0.035 m/s² ceiling, exact feedback, at least 90% confidence, matching boundary curves, and evidence from both heading and path that the car is returning to center. The next return still needs verification.

A brief steering mismatch cancels the extra command. If the current steering return is fresh and within 3% of the requested command on the full steering scale, the controller can keep the visual measurements for less than 50 ms. Only consecutive unpaired returns count toward the 50 ms cutoff. The full pause, including periods of matched feedback while steering remains limited, must stay under 100 ms. In a clear ordinary lane the one-second check can keep counting through this interval, but any new correction starts from zero on a fresh model frame after steering feedback matches. The 13-frame and eight-frame checks can also keep counting clear lane measurements through this brief interruption. Both need 100 ms of paired feedback within the usual 1% tolerance and a fresh unrestricted model frame before a correction can restart. Missing or stale vehicle data cancels confirmation. Diagnostics record the number of control cycles with an extra correction from the shorter window in `strong_early_ticks`.

On a moderate bend, the controller can only reduce the turn when the car and predicted path are biased toward the inside marking. It still needs a full second of evidence. During a brief steering mismatch, one camera frame below 85% confidence can preserve the timer if both markings meet the configured minimum and the lane shape remains stable. The frames immediately before and after must have strong lane evidence and matched steering feedback on the same bend. The correction stays at zero during the interruption and ramps up from zero if those checks pass.

With one reliable marking, the Camry can request a small correction away from that marking on either side. The reference distance from the **center of the car** to the marking is half the lane width. The controller learns width from 20 stable two-line frames between 2.7 and 3.6 m. The fallback width is 3.09 m, the median of 156 qualifying two-line samples on this Camry. That gives a reference of 1.545 m. After ten seconds without a fresh measurement, wider references fall back to 3.09 m and narrower ones stay narrow until new evidence or a reset.

The one-line check runs from 5 to 35 m/s. The car and its predicted path must both be too close for a full second before correction begins. The controller checks the opposite road edge, other paint, steering feedback, blind spots, calibration, location and junction reports. A reported fork, exit or merge blocks this correction. Missing map coverage can leave a split undetected. The extra lateral acceleration is capped at 0.06 m/s². This correction can reduce an offset without reaching the reference distance. The controller reserves room for the full proposed shift, a 25 cm buffer and three times the model's reported opposite-edge uncertainty at each sampled distance. The margin is a heuristic. It cannot establish actual free space. An uncertainty at least as large as the half-width blocks correction.

Weak markings can flag an apparent widening, but only stable two-line observations can teach a new width. A span over 4.2 m blocks one-line recovery. With a recent measured width, the check also flags spans over 3.6 m that exceed that measurement by more than 50 cm. After a flagged widening, clearance can resume only with matched steering returns, at least 85% confidence in the primary line and a fresh second of consistent evidence. The wider span must stay between 3.7 and 4.2 m and vary no more than 15 cm across the sampled path and over time. The opposite line can veto a correction. It cannot authorize movement toward the primary line. Diagnostics separate the reference from the car center and the estimated body-to-line gap. The one-line and two-line counters count control cycles with a requested correction between process startup and the latest status update.

For a wide-lane choice, the controller checks for a neutral start, two same-direction input samples at least 30 ms apart, then a neutral release 90–450 ms after the press began. It checks the chosen marking at 5 m, 10 m and the speed-dependent lookahead. The side chooser measures the ordinary lane over 13 stable frames. It uses half the wider of that recent measurement and the 20-frame clearance estimate, with a minimum of 1.545 m from the car’s center to the marking. The controller keeps that minimum gap for the current uninterrupted choice. After a 3.50 m ordinary lane, a 3.80 m lane is too narrow to prompt. At 4.15 m, a confirmed choice can place the reference 30 cm from the midpoint if the gap permits. The reference stays there when the previous lane measurement expires, provided the lane and the car’s position remain unchanged. Extra lateral acceleration is capped at 0.06 m/s². A requested correction does not establish physical clearance.

</details>

## Steering feedback and stop-and-go

The driving display reports the latest centering state. The controller checks two consecutive Toyota steering returns against the corresponding requests. A brief timing mismatch counts as resolved only when both returns match exactly and the latest request is within 1% of the returned command. A repeated fresh return can preserve lane observations briefly while correction pauses. Stale feedback, an unresolved steering limit, or loss of steering authority blocks correction.

After the Camry yields to steering input, an opposing request can return at up to 1% of full scale per 10 ms starting at 5 m/s. The existing release delay stays the same. Extra centering pauses during this ramp. The Toyota controller still limits the returned command separately.

With Human Acceleration enabled, the Camry uses the current cruise target to taper acceleration. The speed target and acceleration limit update together when a sign, curve or stop changes the plan. The planner can request less acceleration than the profile allows.

Traffic Mode blends back toward the selected driving headway between 2 and 6 m/s. If the traffic setting already gives more room, it is preserved. A lead pulling away no longer divides the selected following time.

With **Aggressive** set to **1.00 s**, the Camry planner checks consecutive radar updates above 22 m/s and up to 35 m/s in normal cruise. When every detected lead is pulling away beyond the full following reference, the planner can ease a small residual braking bias toward coast. When a close lead brakes sharply, the planner can start braking earlier. The time setting and stopping allowance stay the same. Actual distance varies with relative speed, braking and vehicle response. Standard and Relaxed keep their existing behavior.

With responsive takeoff and improved stop-and-go enabled, a confirmed Camry restart can suppress residual braking bias in the Toyota controller for up to one second at standstill. The correction follows the rate-limited request and ends on motion, cancellation or driver input. In Traffic Mode, if wheel motion precedes the model clearing its stop, the planner can retry the transition from creep for up to 0.20 seconds from the last stopped radar sample. It updates the solver once, only after the stop clears and the same lead is still pulling away with sufficient room.

The steering log keeps the most recent centering timer reset in `recovery.last_reset`. It records the count, monotonic time, duration of the previous observation window, reason and steering feedback state. Trip diagnostics record junction source, distance, direction and camera evidence alongside steering input and the reason for withholding correction. The optional `RAGEPILOT_SHADOW=1` recorder is off by default and is independent of the active controller.

## Live diagnostics

From the checkout, run `PYTHONPATH=. python3 tools/ragepilot_watch.py --seconds 300 > /tmp/ragepilot-watch.jsonl`. Read that one file for additional analyses. The monitor checks reader capacity before connecting and uses the copy of vehicle state in `frogpilotCarState` with the original timestamp. The steering-delay learner uses that copy too. Opening too many direct `carState` readers can reset subscribers and interrupt calibration and localization. If the monitor reports a full queue, use the existing recordings under `/data/ragepilot/diagnostics/`.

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

<img src="docs/assets/ragepilot/rainbow.png" width="100%" alt="">

## Help, credits, and license

Report problems in [this repository's issues](https://github.com/magus-warrior/RagePilot/issues), including your vehicle year/trim, device, selected model, settings, and relevant logs. Do not post account tokens or private routes.

RAGE PILOT exists because of the projects that inspired it:

- **[FrogPilot](https://github.com/FrogAi/FrogPilot)** is the base fork, and the source of the torque controller and longitudinal planner this build started from.
- **[StarPilot](https://github.com/StarPilotHQ/StarPilot)** inspired the model runtime and driving-control work.
- **[CarrotPilot](https://github.com/ajouatom/openpilot)** is the source of the optional CarrotPilot steering mode.
- **[openpilot](https://github.com/commaai/openpilot)** by comma.ai is the foundation under all of it.

Thanks also to tinygrad and the contributing communities. The [original FrogPilot README](README.frogpilot.md) preserves upstream information and credits. See [LICENSE](LICENSE) and individual component licenses. This is research software supplied without warranty.

## Offline steering experiments

Run `PYTHONPATH=. python3 tools/ragepilot_sim.py` in the checkout. It compares a biased model path with conditional centering, then tests a temporary position preference in widening lanes. The choice timer controls selection. Widening ending, decreasing clearance or a missing boundary cancels the temporary target. The simulated car takes time to settle afterward. The experiment uses idealized geometry and a synthetic vehicle. It has no connection to steering, navigation or CAN.
