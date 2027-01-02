# Headless Vision Pi

Use a trusted checkout on a fresh supported Orange Pi 5. Before provisioning, place the authorized INT8 assets in the checkout’s `offline/` directory. Include the RK runtime, license and model listed in `installer/assets.json` along with the common and web assets for a fully offline install. The developer cache is private to its owner. It is unavailable to a new device account.

Check the kit as an unprivileged user, then install

```bash
./bootstrap.sh --dry-run --offline --assets "$PWD/offline"
sudo ./bootstrap.sh
```

Choose the initial **ragevision** console password when prompted. No desktop or browser is required. An unattended install leaves a new account locked until an administrator runs `sudo passwd ragevision`. Repeat that command for forgotten passwords. Preserve a separate administrator login.

## Optional management

Connect HDMI and a keyboard. At the Linux console log in as **ragevision** to show a text menu with web access, password change, status and logout. The account has no normal interactive shell. The menu times out at its prompt after two minutes.

For web management connect Ethernet. Select option 1 or run `sudo ./bootstrap.sh --claim` from an administrator terminal. Open the displayed `https://<Pi-address>:8443/` on the same subnet. Match the certificate fingerprint before entering the single-use code. It expires after three minutes. This page manages the device with the existing setup service. Linux password resets stay local to the administrator. Network writes require the separate privileged helper.

## Pair once per comma

For units sold as a pair, finish this on the bench. If you already have the trusted public certificate from the comma, include it on the first run. Otherwise rerun after obtaining it.

```bash
sudo ./bootstrap.sh --peer /absolute/path/to/comma.pem
```

Use the comma's canonical public local.pem from a verified channel. Transfer only the Pi's public /home/ragevision/.local/share/ragepilot-vision/keys/local.pem back to the corresponding comma peer store through its trusted provisioning workflow. Verify both fingerprints. Never transfer local.key. The script preserves existing identities and refuses a different peer. Without a peer it stages the receiver and leaves it waiting. A running receiver alone does not prove a connection.

The comma needs the compatible RagePilot sender and USB networking. Start it first with the cable detached, then connect the separately powered Pi. Verify 10.77.5.2/30 on the Pi and an authenticated USB stream on port 48752 with LAN disconnected. Already-connected cold boot remains unqualified.

## Board requirements and scope

Use the headless Arch Linux ARM image with multi-user.target, NetworkManager, working USB DHCP, sleep disabled, correct time and the [installer dependencies](README.md#install-on-this-pi). This script leaves OS and network policy unchanged. It creates the video/render account, enables linger, installs the signed runtime and management services and enables the dual adapter. The bootstrap scripts and adapter are trusted checkout files outside the signed runtime. Paired setup selects INT8 explicitly and verifies the installed backend before enrollment and service enablement. The adapter also refuses to start if a later change selects another backend. The comma accepts only the matching RK model revision. Standalone developer installs via `install.sh` still support CPU and web use. Allow disk space for a temporary copy. Rerunning with a peer restarts the adapter.

Use a spare board. Do not install alongside the original developer services. The unprivileged dry run checks signed sources, local prerequisites and the specified asset directory. Passing it does not verify permissions for the future device account. Run `python3 -B tests/bootstrap_check.py` for temporary enrollment tests. Add `--offline` for isolated install and loopback checks using the developer cache. Validate the privileged install, console login, USB pairing, reboot and idle behavior on a fresh board before shipping.
