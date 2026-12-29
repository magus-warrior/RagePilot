#!/usr/bin/env python3
import datetime
import os
import signal
import sys
import traceback

from cereal import log
import cereal.messaging as messaging
import openpilot.system.sentry as sentry
from openpilot.common.params import Params, ParamKeyType
from openpilot.common.text_window import TextWindow
from openpilot.system.hardware import HARDWARE, PC
from openpilot.system.hardware.ragepilot import STANDARD, probe_hardware
from openpilot.system.manager.helpers import unblock_stdout, write_onroad_params, save_bootlog
from openpilot.system.manager.process import ensure_running
from openpilot.system.manager.process_config import managed_processes
from openpilot.system.athena.registration import register, UNREGISTERED_DONGLE_ID
from openpilot.common.swaglog import cloudlog, add_file_handler
from openpilot.system.version import get_build_metadata, terms_version, training_version

from openpilot.selfdrive.frogpilot.frogpilot_functions import convert_params, frogpilot_boot_functions, setup_frogpilot, uninstall_frogpilot
from openpilot.selfdrive.frogpilot.frogpilot_variables import frogpilot_default_params, get_frogpilot_toggles, params_memory
from openpilot.selfdrive.frogpilot.ragepilot import (latch_ragepilot_steering_response_request,
                                                     persist_ragepilot_stop_go_last_route,
                                                     persist_ragepilot_torque_last_route)
from openpilot.selfdrive.toad_modeld.starpilot_response import latch_longitudinal_planner_preference


def initialize_defaults(params, params_cache, defaults, reset):
  for key, default in defaults:
    current = params.get(key)
    cached = params_cache.get(key)
    if reset or current is None:
      if reset or cached is None:
        params.put(key, default)
        params_cache.remove(key)
      else:
        params.put(key, cached)
    elif cached != current:
      params_cache.put(key, current)


def manager_init() -> None:
  save_bootlog()

  build_metadata = get_build_metadata()

  params = Params()
  params.clear_all(ParamKeyType.CLEAR_ON_MANAGER_START)
  params.clear_all(ParamKeyType.CLEAR_ON_ONROAD_TRANSITION)
  params.clear_all(ParamKeyType.CLEAR_ON_OFFROAD_TRANSITION)
  if build_metadata.release_channel:
    params.clear_all(ParamKeyType.DEVELOPMENT_ONLY)

  # FrogPilot variables
  setup_frogpilot(build_metadata)
  params_cache = Params("/cache/params")
  convert_params(params_cache)

  default_params: list[tuple[str, str | bytes]] = [
    ("CompletedTrainingVersion", "0.2.0"),
    ("DisengageOnAccelerator", "0"),
    ("GsmMetered", "1"),
    ("IsMetric", "1"),
    ("HasAcceptedTerms", "0"),
    ("LanguageSetting", "main_zh-CHS"),
    ("DeveloperUI", "1"),
    ("ScreenRecorder", "0"),
    ("CustomPersonalities", "0"),
    ("OpenpilotEnabledToggle", "1"),
    ("LongitudinalPersonality", str(log.LongitudinalPersonality.aggressive)),
  ]
  if not PC:
    default_params.append(("LastUpdateTime", datetime.datetime.utcnow().isoformat().encode('utf8')))

  if params.get_bool("RecordFrontLock"):
    params.put_bool("RecordFront", True)

  initialize_defaults(params, params_cache, default_params + [(k, v) for k, v, _ in frogpilot_default_params],
                      params.get_bool("DoToggleReset"))
  params.remove("DoToggleReset")

  frogpilot_boot_functions(build_metadata, params_cache)

  # Steering authority is selected once per manager lifetime. Fleet saves only
  # update the persistent request, so neither a live toggle refresh nor an
  # ignition transition can change the controller/Panda envelope.
  latch_ragepilot_steering_response_request(params)

  # Create folders needed for msgq
  try:
    os.mkdir("/dev/shm")
  except FileExistsError:
    pass
  except PermissionError:
    print("WARNING: failed to make /dev/shm")

  # set version params
  params.put("Version", build_metadata.openpilot.version)
  params.put("TermsVersion", terms_version)
  params.put("TrainingVersion", training_version)
  params.put("GitCommit", build_metadata.openpilot.git_commit)
  params.put("GitCommitDate", build_metadata.openpilot.git_commit_date)
  params.put("GitBranch", build_metadata.channel)
  params.put("GitRemote", build_metadata.openpilot.git_origin)
  params.put_bool("IsTestedBranch", build_metadata.tested_channel)
  params.put_bool("IsReleaseBranch", build_metadata.release_channel)

  # set dongle id
  reg_res = register(show_spinner=True)
  if reg_res:
    dongle_id = reg_res
  else:
    serial = params.get("HardwareSerial")
    raise Exception(f"Registration failed for device {serial}")
  os.environ['DONGLE_ID'] = dongle_id  # Needed for swaglog
  os.environ['GIT_ORIGIN'] = build_metadata.openpilot.git_normalized_origin # Needed for swaglog
  os.environ['GIT_BRANCH'] = build_metadata.channel # Needed for swaglog
  os.environ['GIT_COMMIT'] = build_metadata.openpilot.git_commit # Needed for swaglog

  if not build_metadata.openpilot.is_dirty:
    os.environ['CLEAN'] = '1'

  # init logging
  sentry.init(sentry.SentryProject.SELFDRIVE)
  cloudlog.bind_global(dongle_id=dongle_id,
                       version=build_metadata.openpilot.version,
                       origin=build_metadata.openpilot.git_normalized_origin,
                       branch=build_metadata.channel,
                       commit=build_metadata.openpilot.git_commit,
                       dirty=build_metadata.openpilot.is_dirty,
                       device=HARDWARE.get_device_type())

  # preimport all processes
  for p in managed_processes.values():
    p.prepare()


def manager_cleanup() -> None:
  # send signals to kill all procs
  for p in managed_processes.values():
    p.stop(block=False)

  # ensure all are killed
  for p in managed_processes.values():
    p.stop(block=True)

  cloudlog.info("everything is dead")


def manager_thread(screenless_mode=False) -> None:
  # Both launchers enter here once, before any child starts. Screenless
  # skips manager_init and repeats its model preparation at ignition.
  latch_longitudinal_planner_preference()
  cloudlog.bind(daemon="manager")
  cloudlog.info("manager start")
  if not screenless_mode:
    cloudlog.info({"environ": os.environ})

  params = Params()

  ignore: list[str] = []
  if params.get("DongleId", encoding='utf8') in (None, UNREGISTERED_DONGLE_ID):
    ignore += ["manage_athenad", "uploader"]
  if os.getenv("NOBOARD") is not None:
    ignore.append("pandad")
  ignore += [x for x in os.getenv("BLOCK", "").split(",") if len(x) > 0]

  services = ['deviceState', 'carParams', 'frogpilotPlan']
  if screenless_mode:
    from openpilot.system.manager import screenless
    ignore.extend(set(managed_processes) - screenless.PROCESSES)
    services.append('pandaStates')
  sm = messaging.SubMaster(services, poll='deviceState')
  pm = messaging.PubMaster(['managerState'])

  write_onroad_params(False, params)
  ensure_running(managed_processes.values(), False, params=params, CP=sm['carParams'], not_run=ignore, classic_model=False, tinygrad_model=False, frogpilot_toggles=get_frogpilot_toggles())

  started_prev = False

  # FrogPilot variables
  frogpilot_toggles = get_frogpilot_toggles()

  classic_model = frogpilot_toggles.classic_model
  tinygrad_model = frogpilot_toggles.tinygrad_model

  while True:
    sm.update(1000)

    started = screenless.ready(sm) if screenless_mode else sm['deviceState'].started
    if screenless_mode:
      for name in ('pandad', 'hardwared', 'cockpit', 'toad_diagnostics'):
        proc = managed_processes[name].proc
        if proc is not None and not proc.is_alive():
          raise RuntimeError(f'{name} exited in screenless mode')

    if started and not started_prev:
      params.clear_all(ParamKeyType.CLEAR_ON_ONROAD_TRANSITION)

      # Load the parked selection before deciding which model daemon to start.
      frogpilot_toggles = screenless.prepare() if screenless_mode else get_frogpilot_toggles()

      classic_model = frogpilot_toggles.classic_model
      tinygrad_model = frogpilot_toggles.tinygrad_model

    elif not started and started_prev:
      # Preserve the final validated experimental-torque snapshot before the
      # shared-memory status is cleared. This is a synchronous one-per-route write.
      try:
        persist_ragepilot_torque_last_route(params, params_memory)
      except Exception:
        cloudlog.exception("failed to preserve final RagePilot torque diagnostic")
      try:
        persist_ragepilot_stop_go_last_route(params, params_memory)
      except Exception:
        cloudlog.exception("failed to preserve final RagePilot stop/go diagnostic")
      params.clear_all(ParamKeyType.CLEAR_ON_OFFROAD_TRANSITION)
      params_memory.clear_all(ParamKeyType.CLEAR_ON_OFFROAD_TRANSITION)

    # update onroad params, which drives pandad's safety setter thread
    if started != started_prev:
      write_onroad_params(started, params)

    if screenless_mode and started and not started_prev:
      screenless.wait_for_preview()
    started_prev = started

    # Probe again as camerad and ALSA come online. Never change the controls
    # safety requirements based on a missing stream or an empty device list.
    unavailable = probe_hardware() if STANDARD and (started or params.get_bool("IsDriverViewEnabled")) else []
    ensure_running(managed_processes.values(), started, params=params, CP=sm['carParams'], not_run=ignore + unavailable, classic_model=classic_model, tinygrad_model=tinygrad_model, frogpilot_toggles=frogpilot_toggles)

    running = ' '.join("{}{}\u001b[0m".format("\u001b[32m" if p.proc.is_alive() else "\u001b[31m", p.name)
                       for p in managed_processes.values() if p.proc)
    if not screenless_mode:
      print(running)
    cloudlog.debug(running)

    # send managerState
    msg = messaging.new_message('managerState', valid=True)
    msg.managerState.processes = [p.get_process_state_msg() for p in managed_processes.values()]
    pm.send('managerState', msg)

    # Exit main loop when uninstall/shutdown/reboot is needed
    shutdown = False
    for param in ("DoUninstall", "DoShutdown", "DoReboot"):
      if params.get_bool(param):
        shutdown = True
        params.put("LastManagerExitReason", f"{param} {datetime.datetime.now()}")
        cloudlog.warning(f"Shutting down manager - {param} set")

    if shutdown:
      break

    # Update FrogPilot parameters
    if sm['frogpilotPlan'].togglesUpdated:
      frogpilot_toggles = get_frogpilot_toggles()

def main() -> None:
  manager_init()
  if os.getenv("PREPAREONLY") is not None:
    return

  # SystemExit on sigterm
  signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(1))

  try:
    manager_thread()
  except Exception:
    traceback.print_exc()
    sentry.capture_exception()
  finally:
    manager_cleanup()

  params = Params()
  if params.get_bool("DoUninstall"):
    cloudlog.warning("uninstalling")
    uninstall_frogpilot()
  elif params.get_bool("DoReboot"):
    cloudlog.warning("reboot")
    HARDWARE.reboot()
  elif params.get_bool("DoShutdown"):
    cloudlog.warning("shutdown")
    HARDWARE.shutdown()


if __name__ == "__main__":
  unblock_stdout()

  try:
    main()
  except KeyboardInterrupt:
    print("got CTRL-C, exiting")
  except Exception:
    add_file_handler(cloudlog)
    cloudlog.exception("Manager failed to start")

    try:
      managed_processes['ui'].stop()
    except Exception:
      pass

    # Show last 3 lines of traceback
    error = traceback.format_exc(-3)
    error = "Manager failed to start\n\n" + error
    with TextWindow(error) as t:
      t.wait_for_exit()

    raise

  # manual exit because we are forked
  sys.exit(0)
