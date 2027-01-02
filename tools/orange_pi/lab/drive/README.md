# Recorded 3D drive

This directory is the source of the WebGL player. The code works against an external, private replay workspace. The `drive.js` bundle, recordings, poses, signal histories, masks, standalone exports, TLS material and browser screenshots are local products. Do not check them in. The signed accessory returns observations, and this reconstruction can use **future frames**. Never feed it into a live planner.

Use Driver to compare the calibrated camera perspective with the image. The turn includes surveyed parking rows and curbs. Bay boundaries are estimates. Parked vehicles use matched image points and corroborating cropped detections. The fitted scene uses later observations to smooth heading and motion. These details are specific to the recording and are excluded from the [live shadow study](../../shadow/).

## Run tests

Use Python 3.11 or later with NumPy. Run the following from this directory. Recorded comparisons skip when their inputs are missing. Synthetic tests work without any recording.

```sh
export OPENBLAS_NUM_THREADS=1
python -B -m unittest test_place test_replay test_across test_crossing test_geometry
```

With the complete private workspace, set `APEX_DRIVE` to the absolute path of a private export. It contains `turn-input` for observations of the crossing, parking survey and held-out views, `appearance-input` for appearance samples, `surface-input` for road tiles, `crossing-input` for raw masks and model clocks, four generated scene files and the player. Set `APEX_INPUTS` to the pinned placement inputs. The original layout uses `../edition-7/inputs` relative to that export, with baseline comparison fixtures alongside `inputs`. Never mix clip names or timestamps across journeys. Use `pin_crossing.py` on the original mask outputs to create a **new** input set.

```sh
python -B pack_drive.py --stage "$APEX_DRIVE.next"
# Compare against the previous build. Check image projection, track continuity,
# occupied footprints and changes to causal evidence before publishing.
python -B pack_drive.py
python -B -m unittest test_place test_replay test_across test_crossing test_geometry
python -B test_server.py
```

The second pack command is a read-only byte comparison against the current export. `build_js.py` bundles the scene and controls beside the source files. It checks for a changed bundle before replacing one. Run it in a private staging copy and use `--check` there. Copy only fresh verified files into a private export, retaining the previous version for rollback. The server reads the approved files on demand. Its default bind and viewer are loopback. Specify `APEX_PREVIEW_HOST` and `APEX_PREVIEW_VIEWER` explicitly for a private development LAN. The full local preview also needs the eight v5 library clips, comparison and review pages, Flask, and a local TLS certificate. The browser harness in `check.py` uses loopback fixtures with Chromium and Playwright.

## Data flow

- `place.py` estimates actor pose from calibration, range and multiple observations. `pack3d.py` exports scene updates and per-camera-frame ego poses. `scene_fit.py` refines the night turn.
- `across.py` and `crossing.py` check camera evidence, range agreement, road support and overlap using only observations available for that update. They do not read the fitted scene. A short prediction is unknown. A newer frame, track or model cannot supply missing history.
- The [Pi streaming lab](../stream/) reuses the same crossing calculations and checks result ages. Run its scripts with a private working directory containing `meta.json` and local recording logs. Use the stock SDK, verified offline assets and the signed inference release. `run_incremental.py four 720 check` verifies the dependencies without processing the recording. Keep accelerator runs sequential and confirm that the receiver is idle first.
