"""RagePilot hardware selection is fixed by the launcher for the whole process tree."""
import os

from openpilot.system.hardware import HARDWARE, TICI

LITE = TICI and os.getenv("RAGEPILOT_HARDWARE") == "lite"
STANDARD = TICI and not LITE
CABIN_SERVICES = ["driverCameraState", "driverMonitoringState"]


def missing_hardware_processes(processes):
  running = {p.name for p in processes if p.running}
  return {"dmonitoringmodeld", "dmonitoringd", "soundd", "micd"} - running


def unavailable_processes(driver_stream, pcm):
  unavailable = []
  if not driver_stream:
    unavailable.extend(("dmonitoringmodeld", "dmonitoringd"))
  if "playback " not in pcm:
    unavailable.append("soundd")
  if "capture " not in pcm:
    unavailable.append("micd")
  return unavailable


def probe_hardware():
  from msgq.visionipc import VisionIpcClient, VisionStreamType

  streams = VisionIpcClient.available_streams("camerad", block=False)
  try:
    with open("/proc/asound/pcm") as devices:
      pcm = devices.read() if HARDWARE.get_sound_card_online() else ""
  except OSError:
    pcm = ""
  return unavailable_processes(VisionStreamType.VISION_STREAM_DRIVER in streams, pcm)
