# Installing RagePilot on AGNOS

RagePilot reads the running OS version on launch and during app updates. It follows a fallback boot too. A missing or malformed version on an AGNOS device stops the launcher. Remove stale AGNOS_VERSION overrides. App updates leave both OS slots alone.

The intended targets are ARM64 comma 3, 3X and compatible Lite hardware. Version matching cannot prove hardware or binary compatibility. Standard hardware keeps driver monitoring and audio requirements. The Lite marker is only for a bench unit built without those peripherals. See [hardware requirements](../../README.md#hardware-and-vehicle-support).

## Check the native runtime first

Use a trusted checkout of the RagePilot branch on the device. From its root, in a shell with the device profile loaded, run the following.

```bash
source /etc/profile
bash tools/agnos_runtime/runtime.sh check
```

This imports the manager and checks the UI and camera daemon libraries without starting the manager. If it passes, use the normal launcher. If it fails, save the error. The prebuilt files depend on the Python 3.11 and Qt 5 environment shipped on 10.1. Newer OS images may lack those libraries.

## Optional compatibility image for bench tests

For a missing legacy runtime, create a verified 10.1 userspace file on a Linux computer with Python 3.10+, curl and rsync. Allow 16 GiB of temporary space. The image is 10 GiB logical and roughly 4.3 GiB when sparse. The device needs space for the sparse upload and a separate verified copy. Use a dedicated power supply. Replace `comma` with your SSH host.

```bash
python3 tools/agnos_runtime/prepare.py "$HOME/ragepilot-10.1.img"
rsync -S --progress "$HOME/ragepilot-10.1.img" comma:/data/ragepilot-10.1.img
```

For screenless use on the maintenance launcher, skip the following installation block and go to [Screenless startup](#screenless-startup). Pick one installation mode.

For normal launch, with the vehicle disconnected, run from the checkout under /data. The installer refuses to replace an existing runtime. It verifies the copy and runs dependency checks before enabling it for this OS version.

```bash
sudo -n bash tools/agnos_runtime/runtime.sh install /data/ragepilot-10.1.img
sudo -n bash tools/agnos_runtime/runtime.sh check-compat
```

Once installation succeeds, the upload can be removed. At the next normal launch the manager and its children use the read-only image in a private mount namespace. They share the host kernel, devices, data and OS version. This isolates dependencies. It provides no security boundary. No OS partition, bootloader, slot choice or maintenance launcher changes. To disable it before the next launch, rename the flag with `sudo mv /data/ragepilot-runtime/enabled /data/ragepilot-runtime/disabled`.

## Screenless startup

On the tested TICI the kernel exposes a fixed DSI connector even with the panel unplugged. The normal launcher checks the Samsung touchscreen on the 894000.i2c bus before starting display-dependent services. It looks for input events independent of their number and requires five seconds of continuous absence with the known controller unbound. A failed controller can look like a disconnected panel. Unknown hardware keeps the usual launch path. The display check never changes the Lite profile.

The archived 20.8 Lite deployment runs the manager with the cockpit and Panda ignition monitoring. It verifies the attached Panda against the packaged firmware before launching the native process. It never runs the firmware update wrapper. The dashboard shows the ignition state, stopped processes and live controls alerts. The manager requires valid ignition and hardwared startup checks before it starts the onroad processes. In this mode the car interface always selects passive mode and noOutput. An ignition edge locks web writes and releases any parked preview before the driving cameras start. No steering or braking is enabled.

The legacy `headless` runtime remains available for offroad web access without a managed deployment marker. It runs only the web server and diagnostics. Use the local SSH tunnel for settings in either mode. Writes require same-origin requests while parked.

### Use a phone as the temporary display

Open **Drive** directly at `https://<comma-wifi-ip>:8443/` on the same Wi-Fi. Bookmark `https://<device-hostname>.local:8443/` where the network supports mDNS. The managed display follows private IPv4 changes on wlan0. It uses the existing RagePilot certificate. If needed, open `http://<comma-wifi-ip>:8083/` for certificate setup. Verify the certificate fingerprint against the device before trusting it.

Anyone on that Wi-Fi subnet can see the dashboard and request the road camera without pairing. Use a trusted Wi-Fi network. Vehicle settings, trips, logs and stored footage remain available only through the local tunnel.

Tap the expand icon for a full driving display. The sliders open per-browser display options. **Match comma** uses the saved path style. The options include automatic expansion, automatic camera selection at ignition, an optional wake lock and a split view on tall phones. The phone can show speed, cruise MAX, a Toyota dashboard speed sign, lead gap, turn signals, blind spots and live text alerts when available. Vehicle and model settings stay locked at ignition.

With the engine on and the manager started, **Camera** subscribes to the running encoder. The browser draws the calibrated narrow-camera overlay only when frame IDs agree within five frames and the model data is fresh. Missing calibration leaves plain video. **3D** uses the same live lane lines, road edges, path and lead data without camera calibration. The two displays work with trip recording off. If the encoder is disabled, use 3D. The phone display is passive and may lag or disconnect.

### Preview the road camera offroad

Open **Drive → Camera** in Chromium over HTTPS or the local SSH tunnel. Allow a few seconds for the encoder to produce a keyframe. The expand button enlarges the view. **Stop**, choosing **3D**, leaving Drive, hiding the tab or closing the page releases the camera and encoder. Only one viewer can stream at a time. The preview is local, has no driving overlays and starts no recorder. It requires fresh offroad diagnostics and CPU temperature below the offroad limit. If the camera is busy or diagnostics go stale, the preview stops or refuses to open.

The 20.8 maintenance service uses AGNOS's application CPU group and a real-time priority limit of 99 for the camera and model processes. Restart an existing service through the start script after changing its unit settings. The separate HTTPS paired-phone view continues to use an existing onroad encoder.

### Using accepted B in maintenance

The [one-command post-upgrade installer](../c3_lite_agnos/README.md#after-acceptance) automates the following manual steps. On a device using the [Lite maintenance launcher](../c3_lite_agnos/README.md), keep a trusted checkout at `/data/ragepilot-bench`. Leave the fallback checkout alone. After uploading the verified image as above, run the following on the device.

```bash
cd /data/ragepilot-bench
sudo -n bash tools/agnos_runtime/runtime.sh install-bench /data/ragepilot-10.1.img
sudo -n bash tools/agnos_runtime/runtime.sh check-headless
sudo -n bash tools/agnos_runtime/runtime.sh check-stack
bash tools/agnos_runtime/start-screenless.sh
systemctl status ragepilot-headless --no-pager
```

The installer creates the `bench` compatibility marker. Manual copies without `.ragepilot-commit` stay web-only. Use the post-upgrade script with `--refresh` to install the managed build. Remove the uploaded copy after successful installation. The current maintenance template calls the start script on subsequent accepted B boots. A pending trial still uses its original rollback timer. Earlier launchers need the start command manually. The service stops the failing display compositor for this boot only. With the screen connected or an unknown controller the maintenance launcher stays in maintenance. Revalidate the normal manager separately before restoring its launcher.

For settings on a trusted laptop, keep this tunnel running and open [the cockpit](http://127.0.0.1:8082/). Port 8082 only accepts loopback connections. Reconnect the tunnel after a device reboot.

```bash
ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:8082:127.0.0.1:8082 comma
```

To stop maintenance autostart, rename `/data/ragepilot-runtime/bench` to `/data/ragepilot-runtime/disabled` as root and stop `ragepilot-headless.service`. To restore it, move the marker back and rerun the start command. This does not change any firmware or boot flags.

### Validation

Run `python3 tools/agnos_runtime/test_headless.py` on Linux for fixture checks. On one 20.8 C3 Lite with a disconnected panel, the installed 10.1 userspace image passed the manager import, UI and camera library checks, and the screenless service served live readings and saved an existing offroad preference. The extended stack check exercises manager preimports, executable availability and ELF dependencies. It does not execute wrappers, initialize vehicle hardware or validate inference. Chromium decoded the main road preview at 526 × 330 and about 20 fps on this bench unit. For a parked check, confirm Park and zero wheel speeds, then inspect `/ragepilot/health` for fresh manager and ignition state, no stopped processes and fresh vehicle, model and planner streams. Check power stability under camera and model load. Do not treat a working preview as an inference test.
