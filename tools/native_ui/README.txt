Abrasax native UI upgrade

The installed branch was a stripped release. Native source was recovered from
MrXelious/FrogPilot at 834a37e6b5b881e7af2866ca30f8202a8f376774. Its original
cereal/car.capnp and cereal/log.capnp match the initial RagePilot snapshot byte
for byte. Native sources retain their original licenses; the manifest records
Git blob hashes. Existing Python code, current schemas, vehicle settings and
model artifacts are retained. The C++ generator uses the CURRENT schemas.

Build from the repository root:
  python3 tools/native_ui/restore_sources.py
  python3 tools/native_ui/build.py

Output is .native-build/ui-abrasax. The installed executable is selfdrive/ui/ui-abrasax; the original selfdrive/ui/ui remains available for rollback. The build never replaces either executable automatically.
It uses AGNOS 10.1 Qt 5.12, capnp 1.0.2, QCOM OpenCL, the existing MapLibre
library and the pinned libyuv archive. Missing source downloads are verified
against the manifest before writing. Local source modifications are preserved.

API tests (mock HTTP server; never write vehicle settings):
  mkdir -p .native-preview
  cd .native-preview
  qmake ../tools/native_ui/test_panel.pro -o Makefile.test
  make -f Makefile.test -j2
  QT_QPA_PLATFORM=offscreen ./test-panel

Full UI previews (isolated queues and parameter copies; no model/config saves):
  python3 tools/native_ui/smoke.py
  ABRASAX_PREVIEW_PANEL=models python3 tools/native_ui/smoke.py
  ABRASAX_PREVIEW_PANEL=gas python3 tools/native_ui/smoke.py
Onroad speed-limit button and curve-display checks (isolated settings):
  python3 tools/native_ui/test_onroad_controls.py
TOADPILOT_API may point at an isolated Fleet Manager while developing.

The extra RagePilot page was removed. FrogPilot's Driving Controls / Driving
Model page uses its original full-screen touch dialog, with the validated Fleet
Manager installed-model API. Both the model selector and Device > Reboot ask for confirmation.
The prompt asks to turn off cruise only when fresh data shows main or active
cruise. Fleet Manager queues the confirmed request and checks fresh device,
vehicle and control data for a full second before setting DoReboot. Main cruise
and active cruise must both be off. Steering and longitudinal control must be
inactive. Park and offroad flags alone cannot establish this. Without fresh
telemetry the request expires after 120 seconds. No cruise command is sent.
Device reboot leaves model preferences intact. A model selection saves only
after the checks pass. Restarting Fleet Manager cancels pending requests.
Rebuild ui-abrasax and deploy it together with the updated Fleet Manager.
Test on a powered, stationary device with fresh telemetry before use.
Gas / Brake > Driving response offers Planner or Saved boost for takeoff from a
stop. It displays the saved launch acceleration from Fleet Manager.
Pickup above 10 mph offers Off, Gentle (+0.10 m/s²) and Brisk
(+0.20 m/s²) pickup for eligible accelerator presses above 10 mph in
Experimental Mode. Enabling learning also enables longitudinal coordination.
Lead forecast selects either the exact camera forecast matched by radar or
extrapolation from the current lead measurement. Both are saved through Fleet
Manager while parked. The preview for the settings menu uses
ABRASAX_PREVIEW_PANEL=controls.
Legacy steering assistance remains disabled in the saved device configuration.

The onroad status strip shows the model, mode, assistance status and recording
state. It hides during alerts and never accepts input. Vehicle controllers,
model inference and safety limits are not changed by the UI upgrade.

Trip diagnostics run at 5 Hz onroad and 1 Hz offroad, retain only compact scalar
samples and rotate local files within a 32 MiB budget. Controller diagnostics
must be enabled to record. Recordings contain no camera video or GPS locations.
Fleet Manager /diagnostics offers bounded trace previews and full downloads.
Steering-input counts are observations, not automatic classifications of a
necessary intervention. These traces supplement, rather than replace, normal
full-rate route logs. They cannot establish road behavior from offroad tests.

Native queue tests:
  clang++ -std=c++17 -O2 -I msgq_repo tools/native_ui/test_msgq.cc \
    msgq_repo/msgq/msgq.cc -o /tmp/test-msgq
  /tmp/test-msgq
The tests exercise 10,000 ring-buffer messages across many wraps and mapping
failure cleanup. The service-size backport is restricted to isolated namespaces
with TOADPILOT_BOUNDED_IPC=1. Production queues retain their legacy size.

The old loggerd remains disabled. Its memory problem has not been established
as solely a queue-sizing problem. All legacy native producers and consumers
still require matching rebuilds before smaller shared-memory queues can be
activated. Never truncate a live queue or mix queue sizes across processes.

Logo: original unmodified PNG from
https://abrasax.technology/static/img/abrasax_logo.png?v=transparent-20261012
The original is available for light web backgrounds. The parked dashboard
uses the silver Camry illustration in assets/toad_neon/camry-night.png.

Startup artwork
---------------
The dark splash uses the cockpit's abrasax.svg, the bundled Inter fonts and
abrasax-logo-dark.png. The parked sidebar uses the same dark logo.
To rebuild both images from the repository root with Qt 5 Gui and SVG, run

  c++ -std=c++17 -fPIC tools/native_ui/render_boot_logo.cc -o /tmp/render_boot_logo \
    $(pkg-config --cflags --libs Qt5Gui Qt5Svg)
  static=selfdrive/frogpilot/fleetmanager/static
  QT_QPA_PLATFORM=offscreen /tmp/render_boot_logo "$static/abrasax-logo-dark.png" \
    selfdrive/frogpilot/assets/other_images/abrasax_boot_logo.png "$static/ragepilot-boot.png"

On a normal manager start, setup_frogpilot updates the existing OS background
for the next compositor start. AGNOS 20.8 uses the 2160 x 1080 landscape image
at /usr/comma/bg.png. The older compositor uses the 1080 x 2160 clockwise
rotation at /usr/comma/bg.jpg. Uninstall restores the matching stock image.
The screenless manager skips display setup. Open /static/ragepilot-boot.png
on the cockpit server to preview the landscape artwork without a restart.

RagePilot overview and road display
----------------------------------
On the standard comma LCD choose Drive view at the bottom of the parked
dashboard or tap the same row below the speed display while onroad.

  Camera    The full camera with the existing calibrated graphics
  3D        A perspective rendering of the model path, lanes and traffic
  PiP       The camera with a compact 3D view on the right (default)
  Split     Equal panes with the camera on the left and 3D on the right

The LCD saves roadView in the user's Abrasax/Display.ini in the Qt config
directory. It leaves driving settings, camera selection and phone settings
alone. Alerts, the map and driver camera take priority. When the camera has
no matching model frame, vehicle data expires or geometry is unusable, the
whole camera returns. The selected view resumes when data is available.
Radar contacts disappear independently if their data expires. The Camry
illustration appears only while parked. Driving views use live data.

Run tools/native_ui/test_onroad_controls.py to generate the four sample
screens in .native-preview with simulated measurements. Optionally set
TOADPILOT_PREVIEW_FRAME to a landscape photo for the sample camera.
The preview tests use isolated settings and exercise the native painter.
They do not require a connected LCD or a live camera.

Open Settings from the sidebar for historical drive totals, the selected model
and up to two minutes of device samples while the overview is visible. Gaps
indicate missing readings. The shortcuts use the same controls as the menus.
The HUD uses green inward marks for centering corrections, blue dots for
checking, amber bars for pauses, broken bars for weak boundaries, and a steering
symbol for a limit. A slash means off and a question mark means unavailable.
Blue speed symbols show cruise or a lead. The model code is underlined once
for cruise, twice for experimental and three times for traffic mode. A filled
red dot means diagnostics recording. Navigation instructions take priority.
The marker's side highlights stop at high warning opacity and for adjacent cars.

Desktop checks from the repository root:
  tools/native_ui/preview_components.sh  # Qt5Widgets headers, pkg-config, g++
  python3 tools/native_ui/run_assistant_host.py  # pytest, pycapnp, requests, Flask
  node tools/native_ui/test_hal.cjs  # jsdom 24 installed in the Node search path
The desktop harness uses synthetic inputs. Rebuild and test the full native UI
on a stationary AGNOS system. Check signs, blind spots, map splits, alert
priority, night contrast, frame timing and all navigation and cancel paths.

Hal and the phone
-----------------
Open Fleet Manager /tools and choose Hey Hal. Use a trusted private network.
The stock HTTP listener on port 8082 supports text. For microphone access,
serve the page on a trusted private HTTPS origin and use a browser with local
English recognition. Do not expose Fleet Manager to the public internet.
Install an English speech pack and local voice before losing connectivity.
Start a foreground session with the hands-free switch or tap for one utterance.
Use "Hey Hal, what model is selected?" or "Hey Hal, open diagnostics".
Say "confirm" or "cancel" during the eight-second window or use the phone
buttons. Offroad, the overview can also answer with the check or cross.
Only Tools, driving settings and diagnostics pages can be opened. No vehicle
commands are sent. The wake phrase is filtered after local transcription.
The phone may interrupt other audio or suspend speech when locked.

Four static MP3 prompts ship under static/hal. Dynamic responses use a local
English voice if available. Speech falls back to text. Local Wi-Fi to the comma
is still required to load the page, clips and data. Test without cellular data,
over Bluetooth, with music playing, and with denied microphone permission.
