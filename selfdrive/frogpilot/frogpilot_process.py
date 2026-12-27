#!/usr/bin/env python3
import datetime
import errno
import json
import os
import time

import openpilot.system.sentry as sentry

from cereal import messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Priority, config_realtime_process, set_core_affinity
from openpilot.common.time import system_time_valid

from openpilot.selfdrive.frogpilot.assets.model_manager import ModelManager, MODEL_DOWNLOAD_ALL_PARAM, MODEL_DOWNLOAD_PARAM
from openpilot.selfdrive.frogpilot.assets.theme_manager import ThemeManager
from openpilot.selfdrive.frogpilot.controls.frogpilot_planner import FrogPilotPlanner
from openpilot.selfdrive.frogpilot.controls.lib.frogpilot_tracking import FrogPilotTracking
from openpilot.selfdrive.frogpilot.frogpilot_functions import backup_toggles
from openpilot.selfdrive.frogpilot.frogpilot_utilities import flash_panda, is_url_pingable, lock_doors, restart_processes, run_thread_with_lock, update_maps, update_openpilot
from openpilot.selfdrive.frogpilot.frogpilot_variables import ERROR_LOGS_PATH, FrogPilotVariables, get_frogpilot_toggles, params, params_memory

def assets_checks(model_manager, theme_manager):
  if params_memory.get_bool(MODEL_DOWNLOAD_ALL_PARAM):
    run_thread_with_lock("download_all_models", model_manager.download_all_models)

  if params_memory.get_bool("FlashPanda"):
    run_thread_with_lock("flash_panda", flash_panda)

  model_to_download = params_memory.get(MODEL_DOWNLOAD_PARAM, encoding="utf-8")
  if model_to_download:
    run_thread_with_lock("download_model", model_manager.download_model, (model_to_download,))

  report_data = json.loads(params_memory.get("IssueReported", encoding="utf-8") or "{}")
  if report_data:
    sentry.capture_report(report_data["DiscordUser"], report_data["Issue"], vars(get_frogpilot_toggles()))
    params_memory.remove("IssueReported")

  assets = [
    ("ColorToDownload", "colors"),
    ("DistanceIconToDownload", "distance_icons"),
    ("IconToDownload", "icons"),
    ("SignalToDownload", "signals"),
    ("SoundToDownload", "sounds"),
    ("WheelToDownload", "steering_wheels")
  ]

  for param, asset_type in assets:
    asset_to_download = params_memory.get(param, encoding="utf-8")
    if asset_to_download:
      run_thread_with_lock("download_theme", theme_manager.download_theme, (asset_type, asset_to_download, param))

def update_checks(manually_updated, model_manager, now, sm, theme_manager, frogpilot_toggles, boot_run=False):
  while not (is_url_pingable("https://github.com") or is_url_pingable("https://gitlab.com")):
    time.sleep(60)

  model_manager.update_models(boot_run)
  theme_manager.update_themes(frogpilot_toggles, boot_run)

  run_thread_with_lock("update_maps", update_maps, (now,))

  if frogpilot_toggles.automatic_updates and not manually_updated:
    run_thread_with_lock("update_openpilot", update_openpilot)

  time.sleep(1)

PARKED_CORES = [0, 1, 2, 3]


def update_process_affinity(started, onroad_core_selected):
  if started == onroad_core_selected:
    return onroad_core_selected
  try:
    set_core_affinity([5] if started else PARKED_CORES)
  except OSError as error:
    # Retry once hardwared has finished bringing the driving cores online.
    if started and error.errno == errno.EINVAL:
      return False
    raise
  return started


def frogpilot_thread():
  config_realtime_process(PARKED_CORES, Priority.CTRL_LOW)
  onroad_core_selected = False

  error_log = ERROR_LOGS_PATH / "error.txt"
  if error_log.is_file():
    error_log.unlink()

  params_cache = Params("/cache/params")

  frogpilot_planner = FrogPilotPlanner()
  frogpilot_tracking = FrogPilotTracking()
  frogpilot_variables = FrogPilotVariables()
  model_manager = ModelManager()
  theme_manager = ThemeManager()

  assets_checked = False
  run_update_checks = False
  started_previously = False
  theme_updated = False
  time_validated = False
  toggles_updated = False

  frogpilot_toggles = get_frogpilot_toggles()

  toggles_last_updated = datetime.datetime.now()

  pm = messaging.PubMaster(["frogpilotPlan"])
  sm = messaging.SubMaster(["carControl", "carState", "controlsState", "deviceState", "driverMonitoringState",
                            "liveLocationKalman", "managerState", "modelV2", "pandaStates", "radarState",
                            "frogpilotCarState", "frogpilotNavigation"],
                            poll="modelV2", ignore_avg_freq=["radarState"])

  while True:
    sm.update()

    now = datetime.datetime.now()

    started = sm["deviceState"].started
    onroad_core_selected = update_process_affinity(started, onroad_core_selected)

    if params_memory.get_bool("FrogPilotTogglesUpdated") or theme_updated:
      frogpilot_variables.update(theme_manager.theme_assets["holiday_theme"], started)
      frogpilot_toggles = get_frogpilot_toggles()

      theme_updated = theme_manager.update_active_theme(time_validated, frogpilot_toggles)

      if time_validated:
        run_thread_with_lock("backup_toggles", backup_toggles, (params_cache,), report=False)

      toggles_last_updated = now
    toggles_updated = (now - toggles_last_updated).total_seconds() <= 1

    if not started and started_previously:
      frogpilot_planner.close()
      frogpilot_planner = FrogPilotPlanner()
      frogpilot_tracking = FrogPilotTracking()

      run_update_checks = True

      frogpilot_variables.update(theme_manager.theme_assets["holiday_theme"], started)
      frogpilot_toggles = get_frogpilot_toggles()

      if os.getenv("RAGEPILOT_OBSERVER") == "1":
        params_memory.put_bool("IsOnroad", False)
        started_previously = False
        continue
      if frogpilot_toggles.lock_doors_timer:
        run_thread_with_lock("lock_doors", lock_doors, (frogpilot_toggles.lock_doors_timer, sm))

      if frogpilot_toggles.random_themes:
        theme_updated = theme_manager.update_active_theme(time_validated, frogpilot_toggles, randomize_theme=True)

      run_thread_with_lock("restart_processes", restart_processes, (sm,))

      params_memory.put_bool("IsOnroad", False)

    elif started and not started_previously:
      radarless_model = frogpilot_toggles.radarless_model

      if error_log.is_file():
        error_log.unlink()

      params_memory.put_bool("IsOnroad", True)

    if started and sm.updated["modelV2"]:
      navigation_log_time = sm.logMonoTime["frogpilotNavigation"]
      navigation_age_s = ((time.monotonic_ns() - navigation_log_time) / 1e9
                          if navigation_log_time > 0 else float("inf"))
      navigation_service_alive = bool(sm.alive["frogpilotNavigation"])
      navigation_service_valid = bool(sm.valid["frogpilotNavigation"])
      navigation_valid = navigation_service_valid and navigation_service_alive and navigation_age_s >= 0
      cruise_services = ["carState", "carControl", "controlsState", "frogpilotCarState", "modelV2", "radarState"]
      now_ns = time.monotonic_ns()
      cruise_inputs_valid = sm.all_checks(cruise_services) and all(
        0 <= now_ns - sm.logMonoTime[service] <= 100_000_000 for service in cruise_services)
      frogpilot_planner.update(sm["carState"], sm["controlsState"], sm["frogpilotCarState"], sm["frogpilotNavigation"],
                               sm["liveLocationKalman"], sm["modelV2"], radarless_model, sm["radarState"], frogpilot_toggles,
                               navigation_age_s=navigation_age_s, navigation_valid=navigation_valid,
                               navigation_service_alive=navigation_service_alive,
                               navigation_service_valid=navigation_service_valid,
                               navigation_updated=bool(sm.updated["frogpilotNavigation"]),
                               carControl=sm["carControl"],
                               cruise_inputs_valid=cruise_inputs_valid,
                               dashboard_limit_valid=sm.all_checks(["frogpilotCarState", "carState"]) and sm["carState"].canValid,
                               location_valid=sm.all_checks(["liveLocationKalman"]))
      frogpilot_planner.publish(sm, pm, toggles_updated)

      frogpilot_tracking.update(sm["carState"], sm["controlsState"], sm["frogpilotCarState"])
    elif not started and toggles_updated:
      frogpilot_plan_send = messaging.new_message("frogpilotPlan")
      frogpilot_plan_send.frogpilotPlan.togglesUpdated = toggles_updated
      pm.send("frogpilotPlan", frogpilot_plan_send)

    started_previously = started

    if os.getenv("RAGEPILOT_OBSERVER") == "1":
      # The maintenance installation never runs asset, firmware or app updates.
      continue
    if now.second % 2 == 0:
      if not assets_checked:
        assets_checks(model_manager, theme_manager)

        assets_checked = True
    else:
      assets_checked = False

    manually_updated = params_memory.get_bool("ManualUpdateInitiated")

    run_update_checks |= manually_updated
    run_update_checks |= now.second == 0 and (now.minute % 60 == 0 or (now.minute % 5 == 0 and frogpilot_toggles.frogs_go_moo))
    run_update_checks &= time_validated

    if run_update_checks:
      theme_updated = theme_manager.update_active_theme(time_validated, frogpilot_toggles)
      run_thread_with_lock("update_checks", update_checks, (manually_updated, model_manager, now, sm, theme_manager, frogpilot_toggles))

      run_update_checks = False
    elif not time_validated:
      time_validated = system_time_valid()
      if not time_validated:
        continue

      theme_updated = theme_manager.update_active_theme(time_validated, frogpilot_toggles)
      run_thread_with_lock("update_checks", update_checks, (manually_updated, model_manager, now, sm, theme_manager, frogpilot_toggles, True))

def main():
  frogpilot_thread()

if __name__ == "__main__":
  main()
