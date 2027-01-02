# Prototype network recovery

The live Pi serves the locked HTTPS page and a read-only SSH tunnel view. Its passwordless operation is restricted to status and manual address planning. The network helper and replacement wired profiles are **staged only**. No changes to the current DHCP lease, SSH route or USB profile are needed to run these tests.

## Run as magus on the prototype

    .web/bin/python -B -m unittest -v tests.test_setup tests.test_settings
    .web/bin/python -B -m tests.browser
    .web/bin/python -B -m tests.network_browser
    tools/network_lab python -B -m tests.network_lab
    tools/network_lab python -B -m tests.trial_lab
    tools/network_lab python -B -m tests.fallback_lab
    tools/network_lab python -B -m tests.wifi_lab
    python -B tools/stage_network.py

The lab requires bubblewrap user namespaces. It mounts the host /usr read-only, provides a new /run, a private system bus, temporary NetworkManager state and a veth pair, and runs a second NetworkManager 1.46 with dhclient. It has no external links. Only the disposable peer runs dnsmasq. Never run the lab payload independently or start a DHCP service on the real network. The generated keyfiles apply only to end1 with its verified driver and platform path. The lab substitutes the virtual interface identity and retains the timers. The staging utility checks actual libnm profile compatibility against both Pi interfaces without activating them.

## Staging boundaries

The staging tree under baseline/network-* contains only a narrow socket helper, two unit files, two generated connection profiles and an integrity inventory. Treat the SHA256SUMS as a local build record, not a release signature. Inspect the code and verify it on a disposable image with a recovery console before enabling profile changes. The prototype socket is for magus only. For a customer image provision a separate restricted service account, access proof, unique discovery name and identity for every unit. Never install a user-writable helper under a root unit.

For a spare-image evaluation, copy the staged usr/local/lib/ragepilot-network and etc/systemd/system files as root-owned regular files with non-writable group and other permissions. Enable only ragepilot-network.socket. The service starts on demand and exits after 90 idle seconds. The HTTPS service has no general administrative access. Request a fresh claim and use the verified .local address to keep the same secure cookie through a lease change. Only a request arriving on the newly assigned management address can commit. A numeric address is useful for discovery and read-only diagnostics.

On the spare image, provision generated NetworkManager keyfiles separately with root ownership and mode 0600. Preserve known-good profiles and check their priorities first. The DHCP profile attempts once for 18 seconds. A lower-priority profile enables IPv4 link-local addressing with duplicate detection and continues DHCP acquisition. No default route or DNS comes from link-local. The profiles do not change USB. Explicit managed settings take precedence over the fallback. Confirm physical cable changes and mDNS on the laptop before relying on this recovery method.

NetworkManager owns the finite checkpoint, independently of browser and helper lifetime. New test profiles are volatile, with autoconnect disabled. The prior working profile stays intact. Confirming an authenticated test releases the checkpoint and saves the new profile if requested. A failure to save triggers explicit restoration of the preceding connection. Unconfirmed trials disappear after a timeout, disconnect or power loss. Only app-created Wi-Fi profiles are listed, reprioritized or forgotten. Active profiles cannot be forgotten. No SSID, password or address is passed to a shell or logged by the helper. A separate usable management link is required for changes. Shared or overlapping subnets are currently rejected. WPA2 and WPA3 Personal are the only join modes in this build.

Rollback on the spare image by reverting any trial, disabling the socket, stopping the helper, restoring the prior verified profiles and removing only the staged files. Do not bounce NetworkManager or reconfigure USB. Without the helper the HTTPS page returns to read-only mode.

## Remaining physical checks

The emulated radio tests cover browser interactions and keyfile persistence, including Unicode SSIDs. The Pi currently has no wireless station adapter. Association, bad credentials, hotspot behavior, on-device rebinding to a new management address, IPv6 reachability changes, unexpected power loss and user authentication across networks still require hardware testing. A browser timeout alone is never evidence of rollback.
