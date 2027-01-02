# Developing Apex Vision on this Orange Pi

## Choose the working tree

The signed installer is the fastest way to run the software. It uses the board's Python and private, checked runtime files. It does not require pip, the converter, an SDK account or a development environment. The restore archive contains runtime code and developer notes. The Git bundle is the full source with tests and build tools.

Use an ordinary owner account and a private checkout for development. Keep the original handoff folder beside the checkout if reproducing the ONNX comparison. Use `umask 077`. The local dev kit uses Python 3.11 on AArch64 and three isolated environments. The following commands describe their setup in a new working tree.

```sh
python -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m pip install --no-deps --require-hashes -r cpu-wheels.lock
python -m venv --system-site-packages .web
.web/bin/python -m pip install --no-deps --require-hashes -r web-requirements.lock
python -m venv .tools
.tools/bin/python -m pip install playwright==1.66.1 ruff==0.17.8
```

The browser tests use the installed /usr/bin/chromium with its sandbox enabled. The system supplies GStreamer with Rockchip MPP, GLib, libnm and libyuv. Python packages from the developer environments stay out of the installed services.

For a fixture-independent smoke test in a new checkout, select an alternate prefix and run the installed service sandbox. The installer supplies a checksum-verified sample and the appropriate model to the target. The reference and developer tests below additionally use local test assets.

```sh
work=$(mktemp -d "$HOME/apex-test.XXXXXX")
./install.sh --prefix "$work/target" --backend cpu
./install.sh --prefix "$work/target" --check
python -B -m tests.sandbox_lab --prefix "$work/target"
python -B -m tests.stream_lab --root "$work/target/current" --backend cpu --frames 200
```

## Reproduce the measurements

Commands below assume the prepared developer checkout. For detector work set `OPENBLAS_NUM_THREADS=1` to avoid unrelated BLAS threads. Run one performance experiment at a time. Desktop, browser and other workloads share memory bandwidth and the board's dynamic clock policies.

```sh
export OPENBLAS_NUM_THREADS=1
.tools/bin/ruff check .
.tools/bin/ruff format --check .
.venv/bin/python -B -m unittest -v test_local tests.test_pipeline tests.test_overlap tests.test_partner
.web/bin/python -B -m unittest -v tests.test_setup tests.test_settings tests.test_player
python -B -m unittest -v tests.test_health tests.test_installer tests.test_worker tests.test_daemon
.venv/bin/python -B -m tests.phone_browser
.web/bin/python -B -m tests.demo_browser --installed
.web/bin/python -B -m tests.progressive_lab --file recordings/000000000271.hevc
python -B -m tests.stream_lab --frames 2400
python -B -m tests.stream_lab --file recordings/000000000271.hevc --frames 1200
.venv/bin/python -B -m tests.dashboard_lab --backend int8 --frames 2400
```

The streaming lab uses a synthetic source clock, fresh disposable credentials, local TCP ports and the actual isolated server. The default generated input is a horizontally moving bus fixture in AVC and HEVC. Use `--root "$HOME/.local/share/ragepilot-apex/current"` to exercise installed files with the corresponding `--backend`. The recorded mode requires a local owner's raw HEVC with complete in-band headers, 1928 × 1208 visible area, no B frames and at least the requested number of frames. The Pi does not fetch the recording. The browser player also works with other supported raw clips. Test the active temporary player with `.tools/bin/python -B -m tests.player_browser https://pi-address.local:8788/` on this Pi. Use `.tools/bin/python -B -m tests.traffic_browser https://pi-address.local:8788/` for the traffic index and time links. This specific regression uses a 1,200-frame recording and the unit's public certificate. It never saves recording screenshots.

Read [network tests](NETWORK_TESTS.md) before any work on NetworkManager. Never change existing connection profiles or credentials for a test. The paired USB receiver, its credentials and all comma services remain separate. For the negotiated dashboard experiment see [partner integration](partner/README.md).

## Detector and evaluation inputs

The original [YOLOX-S model and fixtures](https://github.com/airockchip/rknn_model_zoo/tree/837db8e992815ff8647eadb709f07067f4bc3a71/examples/yolox) are pinned in `installer/assets.json`. The ONNX SHA-256 is `a39c8476d10c242298d6a8654cb29937a9cc3c062358f4d96367689df23d1796`. The original development path is `../vision-handoff/models/yolox_s.onnx`. Check `fixtures.sha256` before testing. For ARM CPU evaluation, `tools/convert_cpu.py` runs the pinned pnnx binary in a restricted, resource-limited process. The normal installer can build and verify this CPU output with a new asset cache. The developer path uses `baseline/ncnn/wheels/` and `models/yolox-s-cpu/`. Run `.venv/bin/python -B tools/parity.py` for the ONNX comparison and golden fixtures.

The [Rockchip SDK agreement](https://github.com/airockchip/rknn-toolkit2/blob/2c723177a94fac65cbc036d722907ddbc91980cf/LICENSE) was accepted for local prototyping on this dev kit. The Git repository does not include the SDK, NPU runtime or converted graph. Keep the local INT8 kit private. Review any further distribution separately. No bootloader, firmware, system packages or drivers are installed by these scripts.

On the approved builder only, the independently provisioned SDK 2.5.0 is under `baseline/sdk/` with `build/`, `librknnrt.so`, `coco/` and `exports/`. The build dependencies are recorded in `rk-build.lock`. The converter checks the board accelerator devices, input hash and the 20 calibration file hashes in `calibration.sha256`. The images are a conversion smoke test. The runtime uses its own checked C API adapter. It verifies the tensor layout, exact version, model digest, output buffers and frame identity. The board driver is 0.9.2. The vendor quick start recommends 0.9.8. The measured combination is specific to this board.

```sh
python -B tools/convert_rk.py fp
python -B tools/convert_rk.py int8
sha=$(python -B -c 'from vision.spec import RK_SHA; print(RK_SHA)')
.venv/bin/python -B tools/rk_check.py --sha "$sha" --profile
.venv/bin/python -B tools/rk_check.py --sha "$sha" --cores 1
python -B tools/road_fixtures.py --download
for backend in int8 fp onnx
do
  .venv/bin/python -B -m tools.evaluate "$backend"
done
.venv/bin/python -B -m tools.sparse_check
```

The evaluation download is optional and explicit. The manifest, per-image attributions and results stay under `baseline/validation/`. See [validation](VALIDATION.md) for the protocol and limits.

## Build and verify a release

Edit the allowlist in `installer/layout.py` for new files. Increment the release version when changing its behavior. Only the maintainer with the existing private signing key can sign a changed release. Keep that key outside the checkout. The build probes every assembled backend before emitting signed manifests. The installer checks them against the public verification key in the trusted source tree.

```sh
python -B -m installer.build
./install.sh --dry-run --offline
python -B -m tools.offline_kit "$work/cpu-web.tar.gz"
python -B -m tools.offline_kit "$work/this-board-only.tar.gz" --with-local-int8
```

The restore tool reads an explicit source allowlist and pinned assets. Existing destinations are refused. The default kit omits private NPU material. Extract a new kit into an empty private directory, test `./install.sh --offline --prefix "$work/check"`, then run `./install.sh --check --prefix "$work/check"`. Verify rollback using a second backend. Test a changed or missing cached file and confirm failure leaves the existing selection available. Verify a clean local clone with no developer fixtures. Record the commit and checksum before installing on the prototype. Keep boot qualification and paired activation as separate tests with a recovery console and a spare image.
