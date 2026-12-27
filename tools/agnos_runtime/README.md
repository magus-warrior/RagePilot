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

On the device, with the vehicle disconnected, run from the checkout under /data. The installer refuses to replace an existing runtime. It verifies the copy and runs dependency checks before enabling it for this OS version.

```bash
sudo -n bash tools/agnos_runtime/runtime.sh install /data/ragepilot-10.1.img
sudo -n bash tools/agnos_runtime/runtime.sh check-compat
```

Once installation succeeds, the upload can be removed. At the next normal launch the manager and its children use the read-only image in a private mount namespace. They share the host kernel, devices, data and OS version. This isolates dependencies. It provides no security boundary. No OS partition, bootloader, slot choice or maintenance launcher changes. To disable it before the next launch, rename the flag with `sudo mv /data/ragepilot-runtime/enabled /data/ragepilot-runtime/disabled`.

The 10.1 image matched the repository manifest and passed the dependency probe on an ARM64 Linux host with the checkout mounted read-only. A 20.8 C3 Lite passed the dependency probe using its existing read-only 10.1 slot in a private namespace. The packaged installation and full manager startup still need bench testing on each hardware revision. Check cameras, model execution, permissions, audio and driver monitoring separately. Keep the device off the road during validation.

For a separate firmware experiment on the tested Lite revision only, see the [20.8 bench procedure](../c3_lite_agnos/README.md).
