#!/usr/bin/env python3
import datetime
import gc
import importlib
import os
import signal
import sys
import time
import traceback

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
import openpilot.system.sentry as sentry
from openpilot.common.utils import atomic_write
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params, ParamKeyFlag
from openpilot.common.stopping_params import get_stopping_speed
from openpilot.common.repo_update import release_boot_lock
from openpilot.common import jetson_nap, restart_record
from openpilot.common.text_window import TextWindow
from openpilot.system.hardware import AGNOS, HARDWARE
from openpilot.system.hardware.automatic_shutdown import message_is_fresh, try_automatic_shutdown
from openpilot.system.loggerd.boot_cleanup import clear_recording_locks
from openpilot.system.wayon_shutdown_notice import notify_automatic_shutdown
from openpilot.system.manager.camera_config import configure_wide_camera
from openpilot.selfdrive.monitoring.config import configure_dongle_monitoring_session, configure_monitoring
from openpilot.system.manager.helpers import unblock_stdout, write_onroad_params, save_bootlog
from openpilot.system.manager.process import ensure_running, finish_stops, start_forkserver, wait_forkserver
from openpilot.system.manager.process_config import managed_processes, rc2_drive, controls_engaged
from openpilot.system.manager.update_status import UpdateStatus
from openpilot.system.manager.xiaoge_startup import XiaogeStartupGate
from openpilot.system.manager.parked import BLOCK_PARAM, COMPILE_NOW_STOPS, CompileNow, ParkedGate, egpu_in_use, ignition_heard, \
  publish as publish_parked, track_drive
from openpilot.system.athena.registration import register, UNREGISTERED_DONGLE_ID
from openpilot.common.swaglog import cloudlog, add_file_handler
from openpilot.system.version import get_build_metadata
from openpilot.system.hardware.hw import Paths

def set_default_params():
  params = Params()
  for k in params.all_keys():
    default_value = params.get_default_value(k)
    if default_value is not None:
      params.put(k, default_value)
      print(f"SetToDefault[{k}]={default_value}")

def get_default_params_key():
  return Params().all_keys()
  #default_params = get_default_params()
  #all_keys = [key for key, _ in default_params]
  #return all_keys


def write_supported_cars_files() -> None:
  params_path = Params().get_param_path()
  for brand, filename in (
    ("hyundai", "SupportedCars"),
    ("gm", "SupportedCars_gm"),
    ("toyota", "SupportedCars_toyota"),
    ("mazda", "SupportedCars_mazda"),
    ("ford", "SupportedCars_ford"),
    ("volkswagen", "SupportedCars_vw"),
    ("tesla", "SupportedCars_tesla"),
  ):
    try:
      values = importlib.import_module(f"opendbc.car.{brand}.values")
      cars = sorted(doc.name for platform in values.CAR for doc in platform.config.car_docs)
      with open(os.path.join(params_path, filename), "w") as f:
        f.write("\n".join(cars))
        if cars:
          f.write("\n")
    except Exception:
      cloudlog.exception(f"failed to write {filename} from opendbc.car.{brand}.values")

def manager_init() -> UpdateStatus:
  save_bootlog()

  build_metadata = get_build_metadata()
  update_status = UpdateStatus(BASEDIR)

  params = Params()
  # Why the comma went off last time, for the logs of this boot. Never stops the boot.
  try:
    restart_record.begin_session(params, build_metadata.openpilot.git_commit)
  except Exception:
    cloudlog.exception("restart record failed")
  params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
  params.clear_all(ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION)
  params.clear_all(ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION)
  params.clear_all(ParamKeyFlag.CLEAR_ON_IGNITION_ON)
  if build_metadata.release_channel:
    params.clear_all(ParamKeyFlag.DEVELOPMENT_ONLY)

  if params.get_bool("RecordFrontLock"):
    params.put_bool("RecordFront", True)

  configure_monitoring(params)

  # Fresh install: stay offroad until the essential setup is done on Carrot Web. Decided once, and before the
  # defaults below are written, since those would hide a first boot. Never stops the boot.
  try:
    from openpilot.system.hardware import PC
    from openpilot.system.manager.hlpilot_setup import decide_setup_gate
    if not PC:
      decide_setup_gate(params)
  except Exception:
    cloudlog.exception("hlpilot setup gate failed")

  # set unset params to their default value
  for k in params.all_keys():
    default_value = params.get_default_value(k)
    if default_value is not None and params.get(k) is None:
      params.put(k, default_value)

  get_stopping_speed(params, blocking=True)
  configure_wide_camera(params)
  # GM 33 Hz cars step +20/-25 by default since 2026-12-21: a stored old 10/15 is cleared to 0 once. Never stops the boot.
  try:
    from openpilot.system.manager.gm_steer_delta import clear_old_gm_steer_delta
    clear_old_gm_steer_delta(params)
  except Exception:
    pass
  try:
    from openpilot.system.manager.cluster_display_mode import join_custom_cluster
    join_custom_cluster(params)
  except Exception:
    cloudlog.exception("cluster display mode")

  # Create folders needed for msgq
  try:
    os.mkdir(Paths.shm_path())
  except FileExistsError:
    pass
  except PermissionError:
    print(f"WARNING: failed to make {Paths.shm_path()}")

  # set params
  serial = HARDWARE.get_serial()
  params.put("Version", build_metadata.openpilot.version)
  params.put("GitCommit", build_metadata.openpilot.git_commit)
  params.put("GitCommitDate", build_metadata.openpilot.git_commit_date)
  params.put("GitBranch", build_metadata.channel)
  params.put("GitRemote", build_metadata.openpilot.git_origin)
  params.put_bool("IsTestedBranch", build_metadata.tested_channel)
  params.put_bool("IsReleaseBranch", build_metadata.release_channel)
  params.put("HardwareSerial", serial)

  # set dongle id
  reg_res = register(show_spinner=True)
  if reg_res:
    dongle_id = reg_res
  else:
    raise Exception(f"Registration failed for device {serial}")
  configure_dongle_monitoring_session(params)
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

  # spawn=True daemons are forked from the forkserver (process.py). It preloads them while the manager preimports below,
  # and starts after the environment above: its children get the environment it was started with.
  start_forkserver(['openpilot.system.manager.forkserver_preload'])

  # preimport all processes
  for p in managed_processes.values():
    p.prepare()

  # Forked children share the preimported modules copy-on-write, but the first full collection in a child writes to
  # every object it scans and so copies them all: hardwared, carrot_navi and modem grew from ~6 to 45-60 MB private
  # each over a day (comma 4, 2026-12-13). Frozen objects are never scanned; one fork test copied 1 MB instead of 47.
  gc.collect()
  gc.freeze()

  # Bounded: without an answer the daemons spawn as before, rather than a start blocking the manager on it
  wait_forkserver()

  return update_status


# systemd stops comma.service (a reboot or poweroff) with SIGTERM to every process at once and SIGKILL 1 s later. The
# forkserver may be gone first, and its children then read as exited, which manager_cleanup answers with an immediate
# SIGKILL (PythonProcess.kill_orphan). Wait this long first: they are already handling their own SIGTERM (navdy_bridge
# turns the ambient light off and lets the module go within 0.7 s).
SYSTEM_STOP_GRACE_S = 0.8
system_stop = False


def on_sigterm(signum, frame) -> None:
  global system_stop
  system_stop = True
  signal.signal(signal.SIGTERM, signal.SIG_IGN)
  sys.exit(1)


def manager_cleanup() -> None:
  # send signals to kill all procs
  for p in managed_processes.values():
    p.stop(block=False)

  # ensure all are killed
  for p in managed_processes.values():
    p.stop(block=True)

  cloudlog.info("everything is dead")


def clear_ignition_on_params(params: Params) -> None:
  # dm2d can have a session-disable write queued in Params' async writer. Stop
  # it first so an old-session write cannot land after the ignition reset.
  managed_processes["dmonitoringd"].stop(block=True)
  params.clear_all(ParamKeyFlag.CLEAR_ON_IGNITION_ON)
  configure_dongle_monitoring_session(params)


def car_voltage(sm) -> tuple[int, float] | None:
  """In mV, and when it was received."""
  if not message_is_fresh(sm, 'peripheralState', time.monotonic()) or sm['peripheralState'].pandaType == log.PandaState.PandaType.unknown:
    return None
  return sm['peripheralState'].voltage, sm.recv_time['peripheralState']


def read_rss_kb(pid: int) -> int:
  try:
    with open(f"/proc/{pid}/status") as f:
      for line in f:
        if line.startswith("VmRSS:"):
          return int(line.split()[1])  # kB
  except Exception:
    pass
  return 0

def manager_thread(update_status: UpdateStatus) -> None:
  cloudlog.bind(daemon="manager")
  cloudlog.info("manager start")
  cloudlog.info({"environ": os.environ})

  params = Params()

  ignore: list[str] = []
  if params.get("DongleId") in (None, UNREGISTERED_DONGLE_ID):
    ignore += ["manage_athenad", "uploader"]
  if os.getenv("NOBOARD") is not None:
    ignore.append("pandad")
  ignore += [x for x in os.getenv("BLOCK", "").split(",") if len(x) > 0]

  if params.get_bool("HardwareC3xLite"):
    ignore += ["micd", "soundd", "loggerd"]
    params.put_bool("RecordAudio", False)

  sm = messaging.SubMaster(['deviceState', 'carParams', 'pandaStates', 'peripheralState', 'selfdriveState', 'modelV2', 'carState',
                            'carControl', 'controlsState'], poll='deviceState')
  pm = messaging.PubMaster(['managerState'])
  xiaoge_startup = XiaogeStartupGate()
  parked_gate = ParkedGate()
  parked_prev = False
  compile_now = CompileNow()
  compile_now_prev = False
  before_restart = jetson_nap.BeforeRestart()

  write_onroad_params(False, params)
  ensure_running(managed_processes.values(), False, params=params, CP=sm['carParams'], not_run=ignore)

  print_timer = 0

  started_prev = False
  ignition_prev = False

  while True:
    restart_record.add_power_chip(params, cloudlog.warning)
    sm.update(1000)
    now = time.monotonic()

    started = sm['deviceState'].started
    # lets the RC 2 switch swap controlsd/joystickd only while nothing is engaged or actuated (AlwaysLateral steers
    # disengaged); unknown (selfdrived not up) counts as engaged
    rc2_drive.note_engaged(started and controls_engaged(sm))
    rc2_drive.note_controls(sm.alive['controlsState'] and sm.alive['carControl'],
                            sm['controlsState'].lateralControlState.which() == 'debugState')
    rc2_drive.update(started, params, sm['carParams'])

    if started and not started_prev:
      params.clear_all(ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION)
    elif not started and started_prev:
      params.clear_all(ParamKeyFlag.CLEAR_ON_OFFROAD_TRANSITION)

    ignition = any(ps.ignitionLine or ps.ignitionCan for ps in sm['pandaStates'] if ps.pandaType != log.PandaState.PandaType.unknown)
    if ignition and not ignition_prev:
      clear_ignition_on_params(params)

    # update onroad params, which drives pandad's safety setter thread
    if started != started_prev:
      write_onroad_params(started, params)

    started_prev = started
    ignition_prev = ignition

    # Parked with the ignition on: offroad-only jobs (offroad_or_parked) may run. Decided before ensure_running so a
    # job starts and stops in the same loop as the gear change; the state file is rewritten every loop so its readers
    # stop on their own if this loop stalls (system/manager/parked.py).
    parked = parked_gate.update(started, sm, now)
    # Compile now and making a Jetson SSD (Carrot Web): while parked, everything that frees real memory stops to make
    # room for it. Not with an eGPU (parked.py).
    boost = compile_now.update(parked, track_drive(started, ignition, now), now, egpu=egpu_in_use(params))
    if boost:
      # Before the models stop: nothing engages or actuates until the restarted modeld has a fresh history and clears
      # it (modeld.LiveSwitch). Written every loop while it lasts; the manager never clears it.
      params.put_bool(BLOCK_PARAM, True)
    # Whether all of them have exited. Asked to stop below, they can still take some seconds.
    room = boost and not any(p.proc is not None and p.proc.is_alive() for p in managed_processes.values() if p.name in COMPILE_NOW_STOPS)
    publish_parked(started, ignition, parked, known=sm.seen['deviceState'], now=now, compile_now=boost, job=compile_now.job, room=room,
                   heard=ignition_heard(sm))
    if parked != parked_prev:
      cloudlog.warning(f"parked with ignition on: {parked}")
      parked_prev = parked
    if boost != compile_now_prev:
      cloudlog.warning(f"compile now ({compile_now.job}), {len(COMPILE_NOW_STOPS)} processes {'stopped' if boost else 'back'}")
      if not boost:
        finish_stops([managed_processes[name] for name in COMPILE_NOW_STOPS])
      compile_now_prev = boost

    xiaoge_ready = xiaoge_startup.update(started, sm, sm['carParams'], params.get_bool('ControlsReady'), now)
    not_run = ignore if xiaoge_ready else [*ignore, 'xiaoge_data']
    # Never waiting for one of them to exit: a loop over 1.5 s would end parked, and with it the compile (ParkedGate).
    ensure_running(managed_processes.values(), started, params=params, CP=sm['carParams'], not_run=not_run,
                   stop_soon=COMPILE_NOW_STOPS if boost else ())

    running = ' '.join("{}{}\u001b[0m".format("\u001b[32m" if p.proc.is_alive() else "\u001b[31m", p.name)
                       for p in managed_processes.values() if p.proc)
    print_timer = (print_timer + 1)%10
    if print_timer == 0:
      print(running)
    cloudlog.debug(running)

    # send managerState
    msg = messaging.new_message('managerState', valid=True)
    msg.managerState.processes = [p.get_process_state_msg() for p in managed_processes.values()]
    # Check in the normal-priority manager, never in the 100 Hz control loop.
    msg.managerState.rebootRequired = update_status.update(now)
    pm.send('managerState', msg)

    # kick AGNOS power monitoring watchdog
    try:
      if sm.all_checks(['deviceState']):
        with atomic_write("/var/tmp/power_watchdog", "w", overwrite=True) as f:
          f.write(str(time.monotonic()))
    except Exception:
      pass

    # Exit main loop when uninstall/shutdown/reboot is needed
    shutdown = restart_waits = False
    for param in ("DoUninstall", "DoShutdown", "DoReboot"):
      if params.get_bool(param):
        if param == "DoReboot" and not shutdown and before_restart.waits(ignition_heard(sm) and not ignition and not started):
          restart_waits = True
          continue
        shutdown = True
        params.put("LastManagerExitReason", f"{param} {datetime.datetime.now()}")
        restart_record.note_exit(param, car_voltage(sm))
        cloudlog.warning(f"Shutting down manager - {param} set")

    if shutdown:
      break
    if restart_waits:
      continue  # The device must not turn itself off now: main() would restart it all the same.

    automatic_reason = try_automatic_shutdown(sm, params, HARDWARE.shutdown, notify=notify_automatic_shutdown,
                                              note=lambda reason: restart_record.note_exit(f"AutomaticShutdown {reason}", car_voltage(sm)))
    if automatic_reason is not None:
      params.put("LastManagerExitReason", f"AutomaticShutdown {automatic_reason} {datetime.datetime.now()}")
      cloudlog.warning({"event": "Automatic poweroff requested", "reason": automatic_reason})
      break

def main() -> None:
  try:
    update_status = manager_init()
    write_supported_cars_files()
    # Hold the startup lock until cleanup finishes, before deleter or loggerd can start.
    if AGNOS and os.getenv("PREPAREONLY") is None:
      try:
        cleared = clear_recording_locks(Paths.log_root(), Paths.shm_path())
        if cleared:
          cloudlog.info(f"Cleared {cleared} stale recording locks")
      except OSError:
        cloudlog.exception("Could not clear stale recording locks")
  finally:
    release_boot_lock()

  if os.getenv("PREPAREONLY") is not None:
    return

  # SystemExit on sigterm
  signal.signal(signal.SIGTERM, on_sigterm)

  try:
    manager_thread(update_status)
  except Exception:
    traceback.print_exc()
    sentry.capture_exception()
  finally:
    if system_stop:
      restart_record.note_exit("system_stop", keep=True)
      time.sleep(SYSTEM_STOP_GRACE_S)
    manager_cleanup()

  params = Params()
  if params.get_bool("DoUninstall"):
    cloudlog.warning("uninstalling")
    HARDWARE.uninstall()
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
    if os.getenv("CARROT_STARTUP_RECOVERY") != "1":
      with TextWindow(error) as t:
        t.wait_for_exit()

    raise

  # manual exit because we are forked
  sys.exit(0)
