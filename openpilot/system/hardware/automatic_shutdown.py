"""Fresh, cancellable hardware shutdown requests, separate from manual poweroff."""
import contextlib
import fcntl
import json
import math
import os
from pathlib import Path
import time

from openpilot.cereal import log

REQUEST_KEY = "AutomaticShutdownRequest"
MAX_SAMPLE_AGE_S = 1.5
LOW_VOLTAGE_KEY = "LowVoltageShutdown"   # volts, set in the web settings
LOW_VOLTAGE_MV = 11000                   # its default
LOW_VOLTAGE_MIN_MV, LOW_VOLTAGE_MAX_MV = 10500, 12500
JETSON_JOB_START_S = 90  # systemd may take 80 s to start it (tools/jetlink/comma_job.start)
JETSON_LINK_FRESH_S = 120  # as in tools/jetlink/jetson_release.preparing


def _job_running(program, status, proc, clock):
  try:
    value = json.loads(status.read_text())
    if value["state"] not in ("running", "paused") or type(value["pid"]) is not int:
      return False
    if 0 <= clock() - value["updated"] < JETSON_JOB_START_S:
      return True
    return program + b"\0run\0" in (proc / str(value["pid"]) / "cmdline").read_bytes()
  except (OSError, ValueError, KeyError, TypeError):
    return False


def jetson_disk_running(status=Path("/dev/shm/hl-jetson-disk.json"), proc=Path("/proc"), clock=time.monotonic):
  """tools/jetlink/jetson_disk.py is making a Jetson SSD on the USB port. Powering off or restarting by itself then leaves an
  SSD that starts nothing. The process is checked too: a report that a killed job left behind keeps nothing awake. Only a new
  report counts without one: its writer has just started the service, which is about to take over."""
  return _job_running(b"jetson_disk.py", status, proc, clock)


def jetson_update_running(status=Path("/dev/shm/hl-jetson-update.json"), proc=Path("/proc"), clock=time.monotonic):
  """tools/jetlink/jetson_release.py is replacing the programs on the Jetson. Without the comma it goes back to the old ones."""
  return _job_running(b"jetson_release.py", status, proc, clock)


def jetson_working(status=Path("/dev/shm/carrot-jetlink.json"), clock=time.monotonic):
  """A Jetson on permanent power is awake for an update or a model (openpilot/common/jetson_nap.py). It sleeps again soon after that,
  but only a comma that is on can tell it to: without one it stays awake until the car's battery is empty."""
  try:
    value = json.loads(status.read_text())
    return value["busy"] is True and 0 <= clock() - value["updated"] < JETSON_LINK_FRESH_S
  except (OSError, ValueError, KeyError, TypeError):
    return False


def agnos_trial_running(lock=Path("/data/hlpilot/agnos20-c3.lock"), proc=Path("/proc")):
  """scripts/c3_agnos20.py is downloading and installing AGNOS 20.8 on a C3 and restarts it itself. The file stays behind, so the
  process counts."""
  try:
    args = (proc / str(int(lock.read_text())) / "cmdline").read_bytes().split(b"\0")
    return any(os.path.basename(name) == b"c3_agnos20.py" and command == b"on" for name, command in zip(args, args[1:], strict=False))
  except (OSError, ValueError):
    return False


def jetson_busy():
  """What the offroad timer waits for."""
  return jetson_disk_running() or jetson_update_running() or jetson_working() or agnos_trial_running()


@contextlib.contextmanager
def restart_lock(folder=Path("/data/params/d")):
  """What restarts the comma by itself looks for an SSD job and asks for the restart in one piece, and the job looks for such a
  request before its erasing the same way: one of them always sees the other. The folder of the requests, because both users
  may open it. A process that ends lets go of it. Never for a shutdown at a low voltage."""
  try:
    fd = os.open(folder, os.O_RDONLY | os.O_DIRECTORY)
  except FileNotFoundError:  # Not a comma
    yield
    return
  try:
    fcntl.flock(fd, fcntl.LOCK_EX)
    yield
  finally:
    os.close(fd)


def restart_asked(folder=Path("/data/params/d")):
  """The comma is about to restart or turn off, and waits for nobody. Asked with the restart_lock held."""
  for name in ("DoReboot", "DoShutdown", "DoUninstall"):
    with contextlib.suppress(OSError):
      if (folder / name).read_bytes() == b"1":
        return True
  return False


def low_voltage_mv(params):
  """The car battery voltage below which the comma powers itself off while the ignition is off."""
  try:
    mv = round(params.get_float(LOW_VOLTAGE_KEY) * 1000)
  except Exception:
    return LOW_VOLTAGE_MV   # a Params build without the key, or a damaged value: battery protection must go on
  return min(max(mv, LOW_VOLTAGE_MIN_MV), LOW_VOLTAGE_MAX_MV) if mv > 0 else LOW_VOLTAGE_MV


def message_is_fresh(sm, service, now):
  return (sm.seen[service] and sm.valid[service] and sm.alive[service] and
          0 <= now - sm.recv_time[service] <= MAX_SAMPLE_AGE_S and
          0 <= now - sm.logMonoTime[service] / 1e9 <= MAX_SAMPLE_AGE_S)


def automatic_shutdown_reason(request, sm, now, low_mv=LOW_VOLTAGE_MV):
  if not isinstance(request, dict) or request.get("reason") not in ("low_voltage", "offroad_timeout"):
    return None
  requested_at = request.get("monotonicTime")
  if (type(requested_at) not in (int, float) or not math.isfinite(requested_at) or
      not 0 <= now - requested_at <= MAX_SAMPLE_AGE_S):
    return None
  if not all(message_is_fresh(sm, service, now) for service in ("deviceState", "pandaStates")):
    return None
  pandas = sm["pandaStates"]
  if (sm["deviceState"].started or not pandas or
      any(p.pandaType == log.PandaState.PandaType.unknown or p.ignitionLine or p.ignitionCan for p in pandas)):
    return None
  # Only in a car: on USB power (phone charger, laptop, bench) the device never powers itself off.
  if pandas[0].harnessStatus == log.PandaState.HarnessStatus.notConnected:
    return None
  # The SSD or the work was started after the timer decided. One that has waited long enough for an SSD, or with a low battery, says so.
  if request["reason"] == "offroad_timeout" and not request.get("evenJetsonDisk") and jetson_busy():
    return None
  if request["reason"] == "low_voltage":
    if not message_is_fresh(sm, "peripheralState", now):
      return None
    peripheral = sm["peripheralState"]
    if (peripheral.pandaType == log.PandaState.PandaType.unknown or
        not 0 < peripheral.voltage < low_mv):
      return None
  return request["reason"]


def try_automatic_shutdown(sm, params, shutdown, clock=time.monotonic, notify=None, note=None):
  def current_reason():
    return automatic_shutdown_reason(params.get(REQUEST_KEY), sm, clock(), low_voltage_mv(params))

  reason = current_reason()
  if reason is None:
    return None
  # Keep pandad/hardwared alive until this final drain and poweroff request.
  # Do not latch DoShutdown: a recovered voltage or new ignition must win.
  sm.update(0)
  if current_reason() != reason:
    return None
  if notify is not None:
    try:
      notify(reason, sm, params)
    except Exception:
      # A notification failure must never disable battery protection.
      pass
    # Network delivery can overlap ignition or voltage recovery. Drain again,
    # leaving all managed processes alive when automatic poweroff is cancelled.
    sm.update(0)
    if current_reason() != reason:
      return None
  if note is not None:
    # Before the poweroff, whose SIGTERM may come first. It must not wait for anything (common/restart_record.py).
    try:
      note(reason)
    except Exception:
      pass
  shutdown()
  return reason
