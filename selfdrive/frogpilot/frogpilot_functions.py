#!/usr/bin/env python3
from pathlib import Path

import datetime
import filecmp
import glob
import os
import shutil
import subprocess
import threading
import time

from openpilot.common.params import Params
from openpilot.common.time import system_time_valid
from openpilot.system.hardware import HARDWARE

from openpilot.selfdrive.frogpilot.assets.model_manager import ModelManager
from openpilot.selfdrive.frogpilot.assets.theme_manager import HOLIDAY_THEME_PATH, ThemeManager
from openpilot.selfdrive.frogpilot.frogpilot_utilities import delete_file, run_cmd
from openpilot.selfdrive.frogpilot.frogpilot_variables import ERROR_LOGS_PATH, EXCLUDED_KEYS, MODELS_PATH, THEME_SAVE_PATH, FrogPilotVariables, frogpilot_default_params, get_frogpilot_toggles, params

def backup_directory(backup, destination, success_message, fail_message):
  in_progress_destination = destination.parent / (destination.name + "_in_progress")
  in_progress_destination.mkdir(parents=True, exist_ok=True)
  if destination.exists():
    delete_file(in_progress_destination)
    print("Backup already exists. Aborting...")
    return

  run_cmd(["sudo", "rsync", "-avq", f"{backup}/.", in_progress_destination], success_message, fail_message, report=False)
  in_progress_destination.rename(destination)

def cleanup_backups(directory, limit):
  directory.mkdir(parents=True, exist_ok=True)

  for in_progress in directory.glob("*_in_progress*"):
    delete_file(in_progress)

  backups = sorted(directory.glob("*_auto*"), key=lambda x: x.stat().st_mtime, reverse=True)
  for oldest_backup in backups[limit:]:
    delete_file(oldest_backup)

def backup_toggles(params_cache):
  params_backup = Params("/data/params_backup")

  changes_found = False
  for key, _, _ in frogpilot_default_params:
    new_value = params.get(key)
    current_value = params_backup.get(key)

    if new_value != current_value:
      if new_value is not None:
        params_backup.put(key, new_value)
        params_cache.put(key, new_value)

      changes_found = key not in EXCLUDED_KEYS

  backup_path = Path("/data/toggle_backups")
  maximum_backups = 5

  cleanup_backups(backup_path, maximum_backups)

  existing_backups = list(backup_path.glob("*"))
  if not changes_found and existing_backups:
    print("Toggles are identical to the previous backup. Aborting...")
    return

  directory = Path("/data/params_backup/d")
  destination_directory = backup_path / f"{datetime.datetime.now().strftime('%Y-%m-%d_%I-%M%p').lower()}_auto"
  backup_directory(directory, destination_directory, f"Successfully backed up toggles to {destination_directory}", f"Failed to backup toggles to {destination_directory}")

def convert_params(params_cache):
  print("Starting to convert params")

  print("Param conversion completed")

def frogpilot_boot_functions(build_metadata, params_cache):
  if params.get_bool("HasAcceptedTerms"):
    params_cache.clear_all()

  FrogPilotVariables().update(holiday_theme="stock", started=False, boot_run=True)
  ModelManager().copy_default_model()
  ThemeManager().update_active_theme(time_validated=system_time_valid(), frogpilot_toggles=get_frogpilot_toggles(), boot_run=True)

  def backup_thread():
    while not system_time_valid():
      print("Waiting for system time to become valid...")
      time.sleep(1)

    subprocess.run(["pkill", "-SIGUSR1", "-f", "system.updated.updated"], check=False)

    # Full software snapshots are created on request in Data Management.
    backup_toggles(params_cache)

  threading.Thread(target=backup_thread, daemon=True).start()

def _set_boot_logo(boot_dir=Path("/usr/comma"), *, restore=False):
  # AGNOS 20.8 draws a landscape texture. The older compositor rotates a
  # portrait image and accepts PNG data at its legacy bg.jpg path.
  root = Path(__file__).parent
  images = root / "assets/other_images"
  if (boot_dir / "bg.png").is_file():
    target = boot_dir / "bg.png"
    source = images / "stock_bg.png" if restore else root / "fleetmanager/static/ragepilot-boot.png"
  elif (boot_dir / "bg.jpg").is_file():
    target = boot_dir / "bg.jpg"
    source = images / ("stock_bg.jpg" if restore else "abrasax_boot_logo.png")
  else:
    return

  if not source.is_file() or filecmp.cmp(source, target, shallow=False):
    return

  options = subprocess.run(["findmnt", "-no", "OPTIONS", "/"], capture_output=True, text=True).stdout.strip()
  if not options:
    return
  run_cmd(["sudo", "mount", "-o", "remount,rw", "/"], "Remounted / as read-write", "Failed to remount / as read-write")
  try:
    run_cmd(["sudo", "cp", source, target], "Updated boot logo", "Failed to update boot logo")
  finally:
    run_cmd(["sudo", "mount", "-o", f"remount,{options}", "/"], "Restored mount options", "Failed to restore mount options")

def setup_frogpilot(build_metadata):
  run_cmd(["sudo", "mount", "-o", "remount,rw", "/persist"], "Successfully remounted /persist as read-write", "Failed to remount /persist")
  run_cmd(["sudo", "chmod", "0777", "/cache"], "Successfully updated /cache permissions", "Failed to update /cache permissions")

  ERROR_LOGS_PATH.mkdir(parents=True, exist_ok=True)
  MODELS_PATH.mkdir(parents=True, exist_ok=True)
  THEME_SAVE_PATH.mkdir(parents=True, exist_ok=True)

  for source_suffix, destination_suffix in [
    ("world_frog_day/colors", "theme_packs/frog/colors"),
    ("world_frog_day/distance_icons", "theme_packs/frog-animated/distance_icons"),
    ("world_frog_day/icons", "theme_packs/frog-animated/icons"),
    ("world_frog_day/signals", "theme_packs/frog/signals"),
    ("world_frog_day/sounds", "theme_packs/frog/sounds"),
  ]:
    source = Path(HOLIDAY_THEME_PATH) / source_suffix
    destination = THEME_SAVE_PATH / destination_suffix
    destination.mkdir(parents=True, exist_ok=True)
    shutil.copytree(source, destination, dirs_exist_ok=True)

  for source_suffix, destination_suffix in [
    ("world_frog_day/steering_wheel/wheel.png", "steering_wheels/frog.png"),
  ]:
    source = Path(HOLIDAY_THEME_PATH) / source_suffix
    destination = THEME_SAVE_PATH / destination_suffix
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, destination)

  base = Path("/cache")
  d_path = base / "d"
  if d_path.exists():
    for item in base.iterdir():
      if item.name not in {"params", "tracking"}:
        delete_file(item)

  _set_boot_logo()

  persist_comma_path = Path("/persist/comma")
  backup_comma_path = Path("/data/backup_comma")
  if persist_comma_path.exists():
    shutil.copytree(persist_comma_path, backup_comma_path, dirs_exist_ok=True)
    print("Successfully backed up /persist/comma to /data/backup_comma")

  persist_params_path = Path("/persist/params")
  if persist_params_path.exists() and persist_params_path.is_dir():
    shutil.rmtree(persist_params_path)
    print("Successfully deleted /persist/params")

  persist_tracking_path = Path("/persist/tracking")
  if persist_tracking_path.exists() and persist_tracking_path.is_dir():
    tracking_cache = Params("/cache/tracking")
    tracking_persist = Params("/persist/tracking")

    tracking_cache.put_float("FrogPilotDrives", tracking_persist.get_float("FrogPilotDrives"))
    tracking_cache.put_float("FrogPilotKilometers", tracking_persist.get_float("FrogPilotKilometers"))
    tracking_cache.put_float("FrogPilotMinutes", tracking_persist.get_float("FrogPilotMinutes"))

    shutil.rmtree(persist_tracking_path)
    print("Successfully deleted /persist/tracking")

  if not persist_comma_path.exists():
    shutil.copytree(backup_comma_path, persist_comma_path, dirs_exist_ok=True)
    print("Restored /persist/comma from backup")

  if build_metadata.channel == "FrogPilot-Development" and Path("/persist/frogsgomoo.py").is_file():
    run_cmd(["sudo", "mount", "-o", "remount,rw", "/persist"], "Successfully remounted /persist as read-write", "Failed to remount /persist")
    subprocess.run(["sudo", "python3", "/persist/frogsgomoo.py"], check=True)

def uninstall_frogpilot():
  _set_boot_logo(restore=True)
  HARDWARE.uninstall()
