# Apex Vision

The [RagePilot branch](https://github.com/magus-warrior/RagePilot/tree/RagePilot) contains the comma client, accessory, protocol and replay tools. Both developers work on this branch. Use Git to transfer changes. Preserve any outstanding edits before pulling and use a fast-forward when updating a clean checkout. An installed release and a replay export are build outputs.

## Verify the source

Run `python3 tools/orange_pi/verify_source.py` from the Git root on either board. This checks the branch and revision against GitHub and reports local accessory or cockpit changes. Use `--offline` to check the last fetch. On the comma add `--installed /data/ragepilot-bench` to compare the installed files. The verifier does not pull, install or restart anything. Check the active processes separately.

The [recorded 3D drive](lab/drive/) and [Pi slowdown review](shadow/) share calibration and overlap calculations. The live subscriber uses one preference on the comma. The Pi has no corresponding control switch.

## Orange Pi development checkout

For a fresh development board with Git and an empty destination, use a sparse checkout to avoid downloading the whole openpilot tree.

```sh
git clone --branch RagePilot --single-branch --filter=blob:none --no-checkout \
    https://github.com/magus-warrior/RagePilot.git "$HOME/RagePilot"
cd "$HOME/RagePilot"
git sparse-checkout set --no-cone '/AGENTS.md' '/docs/APEX.md' '/tools/orange_pi/'
git checkout RagePilot
cd tools/orange_pi/device
```

Older tools may use `~/vision-pi` as a link to this directory. Check with `git rev-parse --show-toplevel`. Use authorized Git credentials for publishing changes. Never copy a developer's SSH identity to an accessory. Keep local history backups, board journals, footage and release assets outside Git.

- Follow [customer setup](device/CUSTOMER_SETUP.md) for provisioning and [development](device/DEVELOPMENT.md) for tests. The signed installer verifies its selected files and local model assets. A source pull does not switch the running service.
- The comma's [sender](apex_sender.py) and the Pi share [frame metadata](device/vision/spec.py), [transport](device/vision/transport.py) and [result validation](device/vision/results.py). Include the device package with the sender. [pi_apex.py](pi_apex.py) is the dual-link entry point on the developer Pi.
- Run `python3 -B -m unittest test_apex test_bridge test_usb_link` in this directory with the comma runtime. Test the board's release independently using `./install.sh --check` in the accessory directory. Run inference tests consecutively to avoid competing for the same accelerator.
- See the [project notes](../../docs/APEX.md) for experiment status. The alternate receipt-only bridge and the partner simulator are development tools. The operational transport is paired qRoad over USB with a LAN fallback.
