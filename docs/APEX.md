# Apex development

Use the `RagePilot` branch of [magus-warrior/RagePilot](https://github.com/magus-warrior/RagePilot/tree/RagePilot) for changes on both computers. Check the revision before comparing results. The running manager may still have older Python modules in memory. Device notes, private routes, credentials, model files, diagnostic logs and rollback archives stay on their respective devices.

## Where to work

- [Steering instructions](../AGENTS.md) apply to the Camry controller and observer. Read the local `APEX_HANDOFF.md` for the selected experiment and its rollback before changing them.
- [Apex Vision](../tools/orange_pi/) contains the comma bridge and Orange Pi work. On a paired bench read the latest local `APEX_VISION_HANDOFF.md` first. It records which build is actually loaded, recent measurements, failures, and how to restore the last working version. Use the older board journals for history.
- The [cockpit](../selfdrive/frogpilot/fleetmanager/) and [screenless server](../system/manager/headless.py) share the device settings interface. Keep pairing, driver overrides, command limits and the reboot checks intact.

## Baseline on January 1, 2027

The installed bend experiment extends the precise two-line prediction by 0.13 seconds and estimates a missing turn from the change in lane direction. The recorded S-bend simulation improved from 7.9 to 7.0 cm mean error and 30.6 to 25.0 cm peak error. Other simulations regressed, including up to 2.2 cm more mean error in one segment. Vehicle performance is unverified. The owner selected the experiment for evaluation.

Apex Vision uses a paired USB link with a Wi-Fi fallback. The released receiver returns 2D observations. A separate replay uses road masks, depth, object tracks and time-matched trajectory samples. Fitted scenes can use later frames. Keep these estimates separate from evidence available at the time of a decision. The white minivan turn did not establish a braking trigger. Most samples lacked a trajectory long enough to reach the vehicle.
