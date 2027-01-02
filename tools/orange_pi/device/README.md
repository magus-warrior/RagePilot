# RagePilot Apex Vision

Local developer kit for the 4 GB Orange Pi 5 running Arch Linux ARM. The Pi receives video and calculates display observations. There is no vehicle command path.

For a fresh paired Pi, prepare the verified INT8 assets in `offline/` and follow [one-command setup](CUSTOMER_SETUP.md).


## Quick restore

Use a trusted copy of the source tree or the private archive for this dev kit. The archive includes the checked CPU, NPU and web assets. Keep it on this authorized prototype. Verify the archive against your saved checksum before extracting into a new directory.

```sh
mkdir -m 700 ~/apex-restore
tar -xzf ~/apex-vision-devkit.tar.gz -C ~/apex-restore
cd ~/apex-restore/apex-vision
./install.sh --offline
```

A separate Git bundle contains the source history and signed release manifests. To work on the code, use `git clone ~/apex-vision.bundle ~/apex-source` and run `./install.sh` in that checkout. The Git bundle contains no runtime binaries. On a fresh Pi that means a first-time CPU download unless you provide a verified local kit. Both paths expect the same supported board image and hardware access described below. Neither replaces an OS image or backs up device identity.

## Install on this Pi

Open a shell as the device owner. The installer works from any checkout path.

```sh
cd ~/vision-pi
./install.sh --dry-run --offline
./install.sh --offline
./install.sh --check
./apex status
```

For normal reinstalls just run `./install.sh` as the Pi owner. It selects the locally cached RK3588 INT8 build when the private runtime is present. Without that cache, a fresh checkout can build the CPU variant using verified HTTPS downloads. The web-only variant needs no detector. There are no downloads at service startup.

| Command | Behavior |
| --- | --- |
| `./install.sh --dry-run` | Check trusted release metadata, required hardware and cache availability |
| `./install.sh --offline` | Require the existing offline assets, refuse missing or altered files |
| `./install.sh --backend cpu` | Choose ARM FP16 explicitly |
| `./install.sh --backend web` | Install management services only |
| `./install.sh --stage-only` | Install and select files without changing any service links |
| `./install.sh --prefix /private/test/path` | Install into a separate private directory without changing services |
| `./install.sh --check` | Verify the installed signature and tree, then check both video formats for vision builds |
| `./install.sh --rollback` | Verify and retest the previous working release before switching back |
| `./apex claim` | Display a short-lived, single-use setup code in the local terminal |
| `./apex demo` | Offer a single 20-second synthetic preview over a temporary SSH forward |
| `./apex replay FILE --viewer ADDRESS` | Play a private recording over Ethernet for one trusted laptop |
| `./apex watch-code` | Show a one-time code for a recording started with `--lan` |
| `./apex benchmark` | Measure a minute of generated 20 fps H.264 preview on loopback |
| `./apex benchmark --full` | Measure a minute of generated full-size HEVC |
| `./apex benchmark recordings/000000000271.hevc` | Measure one local 1928 × 1208 recording. Use `--frames 200` for ten seconds or `--json` for detailed results |
| `./apex monitor --snapshot` | Show uptime, temperature, memory, sleep and available hardware event counters |
| `./apex monitor` | Record the same fields to a private diagnostic file every 15 seconds for 35 minutes, then exit |
| `./apex self-test` | Run a local preview, MPP, detector, tracker, and authenticated receipt and return test |

The user install needs the existing ARM64 Python 3.11 environment, cryptography with Ed25519, systemd user services, NetworkManager, PyGObject and libnm. The vision build also needs the board GStreamer stack with MPP, libyuv, OpenSSL, ffmpeg, ffprobe, iproute2, bubblewrap with user namespaces and access to the video devices. The installer checks actual capabilities. It does not run a distribution upgrade or modify boot partitions. For startup without login, user linger must be enabled. This prototype has linger enabled.

The installer verifies a signed manifest from the trusted checkout. It assembles a versioned release, validates every installed file and runs a loopback health check before atomically changing the selected directory. A failed activation restores the prior selection. Keep the trusted checkout and public verification key together. A system where an attacker can rewrite both the installer and its trusted key is outside this check.

* Releases live under `~/.local/share/ragepilot-apex/versions`. The `current` and `previous` symlinks select versions. No developer virtual environment is used by the installed server.
* Cache files live under `~/.cache/ragepilot-apex/assets`. Use `--assets /path/to/files` or an ignored `offline/` beside install.sh for a different location. Keep this board's NPU runtime and model private. Restoring the source repository alone does not restore the NPU cache or pairing.
* The installer enables the two user management units on a new install. It skips existing externally linked units. `--adopt-web` migrates only the two known legacy links under `~/vision-pi`. It restarts these two services. An update to the same managed version avoids a restart when both units are active.
* The signed vision build includes a **staged** USB ingress unit. Installation never enables this unit, stops the paired receiver, creates USB credentials, or exposes the experimental result channel. See [the integration plan](partner/README.md) before a paired cutover. The verified loopback test is usable without a comma, Internet, camera or display.
* This development install leaves SSH, Wi-Fi, current NetworkManager connections and the OS target unchanged. The network write helper is separate and disabled on this prototype. See [network tests](NETWORK_TESTS.md).

## Watch a local comma recording

Copy a raw, owner-readable HEVC or H.264 elementary stream to a private directory on the Pi. Keep recordings out of source control. From an SSH shell on the Pi run the following command, substituting your filename. The first address in `SSH_CONNECTION` is the laptop that opened this SSH session.

```sh
cd ~/vision-pi
./apex replay recordings/000000000271.hevc --viewer "${SSH_CONNECTION%% *}"
```

Open the printed address on that laptop. Replace `pi-address.local` in examples with your Pi host name. The temporary site uses the same certificate as the setup page. Check its fingerprint locally before trusting it. The requested laptop address and the Pi itself can view the recording without a code. This mode relies on the Ethernet subnet being trusted. A client address can be reassigned. Stop the server with Ctrl-C when finished.

* Select **Traffic only** to skip gaps between detections of people, bikes, motorcycles, cars, buses and trucks. Jump buttons go directly to each group. The selection includes brief lead-in and trailing footage. It cannot tell whether the recording car is moving. Append `#traffic` or `#t=20` to the printed link to start with highlights or open the clip at 20 seconds.
* In the browser, play, pause, scrub, single-step, slow playback or hide the boxes. The player starts while the Pi prepares later frames. A short wait at the end of the available section is normal. After preparation the full section is available at the nominal 20 fps. Offline playback uses every frame in order. Traffic light boxes carry no signal state. Track numbers identify short associations in this replay.
* `--start 10 --seconds 15` selects a section at the nominal 20 fps. The default is the first 60 seconds, also the maximum window. `--minutes 30` limits the viewing session and can be adjusted up to 120 minutes. The viewer holds up to 192 MiB of compressed frame and metadata payloads in RAM. The original clip remains in your chosen folder. It is never bundled by the restore tool.
* Use `--lan` instead of `--viewer ADDRESS` to require a single-use code from `./apex watch-code` in another terminal. For a loopback-only viewer omit both options and use `ssh -N -L 127.0.0.1:8788:127.0.0.1:8788 magus@pi-address.local` on the laptop. Then open [localhost](http://127.0.0.1:8788/).
* For optional local display after enabling headless mode, run `./apex replay recordings/000000000271.hevc --hdmi`. Requires mpv with DRM support, display access and the connected HDMI-A-1 port. Playback starts after analysis. The launcher refuses to take over an active display manager. Verified HDMI-A-1 device access and player exit on this board.

## Try the preview without a comma

From the development laptop, use one SSH command to open a local tunnel and start the installed demo. Substitute the current Ethernet address if needed.

```sh
ssh -t -L 127.0.0.1:8787:127.0.0.1:8787 magus@pi-address.local '~/.local/share/ragepilot-apex/current/apex demo'
```

Open [the local replay](http://127.0.0.1:8787/) in Chromium with WebCodecs H.264 support. Press **Run local replay** within two minutes and keep the tab visible. Watch the preview continue when the observations clear during a one-second simulated disconnect. The overlay always uses the exact earlier frame. The test reports frame, overlay and recovery counts. The server exits after one run. All test traffic uses loopback, generated footage and disposable identities. A phone-sized browser layout can be tested with device emulation. This does not require a local desktop on the Pi.

## Ethernet setup

On the same subnet, open [vision-pi.local](https://vision-pi.local:8443/) or use the numeric URL shown by `./apex claim`. Check the server certificate SHA-256 fingerprint against that terminal before entering the code. The code expires after three minutes or five attempts. The ten-minute browser session is held in memory. A new login replaces the previous session. Lock the page when finished.

The web server uses a separate device certificate stored under `~/.local/state/ragepilot-setup`. The browser sees verified management network state. The protected USB uplink stays read-only. No Wi-Fi device has been detected on this board. NetworkManager Wi-Fi remains enabled.

For read-only status over SSH, run this on the development laptop and open http://127.0.0.1:8443/ locally. Change the Ethernet address if its DHCP lease changes.

```sh
ssh -N -L 127.0.0.1:8443:127.0.0.1:8443 magus@pi-address.local
```

## Headless boot on vision-pi

Keep two working Ethernet SSH sessions open. Run `./appliance check` first. The owner can then use one of the following commands from this checkout.

| Command | Effect |
| --- | --- |
| `sudo ./appliance sleep` | Disable automatic suspend, hibernation, hybrid sleep and suspend-then-hibernate with a system drop-in |
| `sudo ./appliance enable` | Apply the sleep policy and select multi-user.target for the next boot |
| `sudo ./appliance now` | Also stop GDM after checking there is only an unused greeter |
| `sudo ./appliance rollback` | Restore graphical boot and remove only the managed sleep drop-in |

The script checks SSH, NetworkManager, linger and management access. Cable-free startup of the original v1 receiver is recognized by its live start-pre process and missing USB address. It refuses to stop an active desktop. It never isolates the running target, restarts logind, removes desktop packages, changes USB or reboots. GDM can be brought back with `sudo systemctl start gdm`.

Check `./apex status`, `systemctl get-default` and `systemd-analyze cat-config systemd/sleep.conf`. A headless qualification still requires an authorized clean boot and 35 minutes each of actual idle operation with and without the paired device. Run `python -B soak.py connected` or `python -B soak.py disconnected` under those respective conditions.

Power up the comma with the data cable disconnected, then connect the separately powered Pi once RagePilot is running. The reported boot-order problem remains unresolved. Do not unbind or recreate the running comma NCM gadget.

## Development and evidence

A short diagnostic capture such as `./apex monitor --seconds 600 --interval 5` creates one mode-0600 file in `~/.local/state/ragepilot-apex/diagnostics/`. A final completed record indicates an uninterrupted test. Compare the boot label and counters across samples. A low-voltage interrupt count is neither a voltage reading nor proof of the cause of a reset. The tool creates no background service.

Read [the validation notes](VALIDATION.md) for scope, results, fixture licenses and limitations. [The development guide](DEVELOPMENT.md) records how to rerun tests and prepare a release. Keep the baseline handoff, private build keys, development credentials, raw footage and the live identity directory out of this repository.
