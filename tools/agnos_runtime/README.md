# Installing RagePilot on AGNOS

RagePilot reads the running OS version on launch and during app updates. It follows a fallback boot too. A missing or malformed version on an AGNOS device stops the launcher. Remove stale AGNOS_VERSION overrides. App updates leave both OS slots alone.

The intended targets are ARM64 comma 3, 3X and compatible Lite hardware. Version matching cannot prove hardware or binary compatibility. Standard hardware keeps driver monitoring and audio requirements. The Lite marker is only for a bench unit built without those peripherals. See [hardware requirements](../../README.md#hardware-and-vehicle-support).

## Check the native runtime first

Use a trusted checkout of the RagePilot branch on the device. From its root, in a shell with the device profile loaded, run the following.

```bash
source /etc/profile
bash tools/agnos_runtime/runtime.sh check
```

This imports the manager and checks the UI, camera daemon and encoder libraries without starting the manager. If it passes, use the normal launcher. If it fails, save the error. The prebuilt files depend on the Python 3.11 and Qt 5 environment shipped on 10.1. Newer OS images may lack those libraries.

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

## Compact 20.8 runtime for offline testing

The host remains on 20.8. The existing prebuilt modules use the Python 3.11 ABI.
The compact build bundles a private interpreter, runtime packages and missing
shared libraries. It uses the host kernel, loader and libc. The full 10.1
image remains the build source and the active runtime until a separate cutover.
Existing 10.1 installs need no change.

On an offroad 20.8 TICI with a verified 10.1 image installed by the runtime
installer, run the following as comma. Build once into a new directory.

```bash
mkdir -m 700 /data/ragepilot-port
bash tools/agnos_runtime/build_compact.sh
bash tools/agnos_runtime/check_compact.sh local
```

If the separate screenless checkout exists, also run
`bash tools/agnos_runtime/check_compact.sh bench`. Both checks hide the full
image and isolate messaging and parameters in a private mount namespace.
They import manager modules, check shared libraries and write a temporary
synthetic dashcam segment. They never select this runtime for boot.

Before switching startup, validate model inference under sustained load on
stable power, camera and encoder output, and the screenless manager lifecycle.
The library check alone does not exercise display plugins or vehicle hardware.
Retain the existing image and launcher for rollback.

## Rebuild the road camera daemon

The checkout ships a prebuilt camera daemon. Its camera headers and OpenCL
kernel match the camera tree at e05eeaaaa0783401eab433cb0d678dd9f598ebe7.
The following prepares a separate build directory using that local Git object.
Run from the checkout after building the native UI objects described in
`tools/native_ui/build.py`. Use the 10.1 compiler environment for the last
command so the binary works with both sets of libraries.

```bash
build=$(mktemp -d /data/camera-build.XXXXXXXX)
git archive e05eeaaaa0783401eab433cb0d678dd9f598ebe7 system/camerad | tar -x -C "$build"
patch -d "$build" -p1 < tools/agnos_runtime/camera.patch
bash tools/agnos_runtime/build_camera.sh "$build"
```

The candidate is `$build/camerad`. The compiler uses the current checkout's
headers, including the sensor acquisition flag. Only Lite road cameras prefer
OX03C10. All three sensor types remain available. Keep the previous executable
until the preview, recording, and normal dual-camera operation have been checked.
