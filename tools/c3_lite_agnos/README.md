# C3 Lite bench upgrade to AGNOS 20.8

For [installing RagePilot on the current OS](../agnos_runtime/README.md), skip this procedure. Installing or updating RagePilot never invokes these tools.

This experiment targets one Mr.One C3 Lite revision reporting `comma tici`. It requires AGNOS 10.1 running successfully on A, a pre-existing Lite configuration, the exact board and SoC IDs, partition geometry and A firmware in `lite_profile.py`, and an unused B already marked unbootable. Do not change flags or create a Lite marker to force a match. Other clones can differ. No support is claimed for comma 3, 3X, other hardware or other releases.

**Bench only.** A power failure or incompatible boot chain can leave the device in Qualcomm recovery. Disconnect from the vehicle. Use a stable dedicated supply, working SSH, a serial console and a known recovery path. Back up your project and data independently. An SSH timeout can only help after Linux starts. A broken screen, missing audio, or failed power monitoring remains a hardware or integration issue. Boot success says nothing about readiness to drive.

## What worked

On one unit the stock 20.8 and 15.1 loaders both stopped before Linux. The working B slot uses the five verified 10.1 firmware payloads from A, the 20.8 root filesystem and a rebuilt 20.8 boot image. The [kernel change removing TICI](https://github.com/commaai/agnos-kernel-sdm845/commit/b90695f101ba4b698697fc99250909f7437573e3) explains why a board description had to be restored. The script compiles the earlier TICI source against the 20.8 includes, reproduces the stock image, checks a control DTB, then packs the unchanged kernel as gzip with all four DTBs. It uses the [upstream builder](https://github.com/commaai/agnos-builder/tree/65b6cbf5e23514a2fed1c1ee79687364fda1e150) tools and checks the final SHA-256 against the image that booted.

The combined installer below has been tested with file fixtures and read-only checks on the working unit. The original device was repaired in separate steps. A second device has not been flashed with this installer.

## Build on Linux

Use Python 3.10+, GNU gzip, cpp, dtc, OpenSSL and curl. Allow about 5 GiB free for sources, cache and output. Run from the repo root. The first command uses temporary files only. Omitting `--with-system` produces a boot-only build for inspection.

```bash
python3 tools/c3_lite_agnos/test_bench.py
python3 tools/c3_lite_agnos/build.py "$HOME/lite-208" --with-system
```

Downloads are pinned and cached in `~/.cache/ragepilot-agnos`. If a digest differs, stop. Never replace expected digests to make a build pass. No device data, key material or firmware binaries are checked into this directory.

## Supervised trial

Replace `comma` with your trusted SSH host. Use fresh directories and allow at least 5 GiB under /data. The device must be offroad with the app updater stopped. Verify your own backups and the recovery console before writing.

```bash
ssh comma 'test ! -e /data/lite-208 && mkdir -m 700 /data/lite-208'
scp "$HOME"/lite-208/* comma:/data/lite-208/
ssh comma 'cd /data/lite-208 && python3 device.py check'
```

The default check is read-only. The next command backs up the ranges it will replace, the launcher and GPT regions, then writes and reads back only the seven inactive B payloads. A stays selected. An interruption leaves the backup in place. Stop on any failure. Never replay another device's partition tables.

```bash
ssh comma 'cd /data/lite-208 && sudo -n python3 device.py stage-b --bench-only'
mkdir -m 700 "$HOME/lite-before"
ssh comma 'sudo -n tar -C /data/ragepilot-agnos-trial -cf - backup continue-A SHA256SUMS' | tar -xf - -C "$HOME/lite-before"
(cd "$HOME/lite-before" && sha256sum -c SHA256SUMS)
```

Only after backup verification, during the same A boot, select B. This installs a maintenance launcher and changes the boot metadata. If selection or verification fails, keep power connected and investigate from A. Reboot separately only after the tool confirms B selection.

```bash
ssh comma 'cd /data/lite-208 && sudo -n python3 device.py select-b --bench-only'
ssh comma 'sudo -n systemctl reboot'
```

On B, inspect the console, Wi-Fi, SSH, /data, hardware and service failures. The maintenance launcher keeps RagePilot stopped. **Signing in alone does not accept this trial.** Within 15 minutes of the launcher starting, explicitly accept only if ready. Otherwise it attempts to select A and restart. A pre-Linux error requires separate recovery. Avoid rebooting during acceptance.

```bash
ssh comma 'cat /VERSION; abctl --boot_slot; findmnt /data; systemctl --failed; cd /data/lite-208 && python3 device.py verify-b'
ssh comma 'cd /data/lite-208 && sudo -n python3 device.py accept-b --bench-only'
```

The live check recognizes the exact observed post-mount ext4 journal change. Selection always requires the pristine image. An accepted B retains the maintenance launcher. For offroad web access without the panel, follow [screenless startup](../agnos_runtime/README.md#screenless-startup). Validate the [app runtime](../agnos_runtime/README.md) and its AGNOS version handling before restoring any normal launcher. The saved A launcher runs automatically on A. Keep the backup directory while this launcher is installed.
