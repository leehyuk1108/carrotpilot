"""The one car command of the phone doors: lock or unlock. Through the Carrot-B1 board, which b1_alerts holds (it does the
work, b1_remote.Remote.client), and in a car without one through the phone (by_phone)."""
from contextlib import contextmanager
from dataclasses import dataclass
from enum import Enum
import fcntl
import json
import os
from pathlib import Path
import socket
import stat
import time

PRIVATE_DIR = Path("/data/wayon-door")
B1_SOCKET = "/dev/shm/b1-command.sock"
B1_TIMEOUT_S = 75   # a sleeping car is woken first; b1_alerts always answers well before this
CAR_PARAMS = Path("/data/params/d/CarParamsPersistent")
OFFROAD, ONROAD = Path("/data/params/d/IsOffroad"), Path("/data/params/d/IsOnroad")
PANDA_MAX_AGE_NS = 1_000_000_000
DIAGNOSTIC_LOCK = "rssi-diagnostic.lock"


class DoorCommand(Enum):
  LOCK = "DOOR_LOCK"
  UNLOCK = "DOOR_UNLOCK"


def private_directory(path):
  info = path.lstat()
  if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid() or stat.S_IMODE(info.st_mode) != 0o700:
    raise ValueError("the private directory must be owned by the operator with mode 0700")


def private_file(fd):
  info = os.fstat(fd)
  if not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid() or stat.S_IMODE(info.st_mode) != 0o600:
    raise ValueError("a private file must be owned by the operator with mode 0600")


def read_private_file(directory, name):
  fd = os.open(directory / name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
  with os.fdopen(fd, "rb") as f:
    private_file(f.fileno())
    data = f.read(4097)
  if len(data) > 4096:
    raise ValueError("a private file is too long")
  return data


@contextmanager
def one_request(directory):
  private_directory(directory)
  fd = os.open(directory / "request.lock", os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
  try:
    private_file(fd)
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    yield
  finally:
    os.close(fd)


def diagnostic_waiting():
  """Whether a signal measurement holds the radio (a tool outside this repository). There is none on most commas."""
  try:
    fd = os.open(PRIVATE_DIR / DIAGNOSTIC_LOCK, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
  except FileNotFoundError:
    return False
  try:
    fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
    return False
  except BlockingIOError:
    return True
  finally:
    os.close(fd)


@dataclass(frozen=True)
class Result:
  state: str


def send_command(command, *, path=None):
  """done, unknown, or why nothing was sent. Sent once: never retried here."""
  if not isinstance(command, DoorCommand):
    raise ValueError("only lock and unlock are supported")
  from . import by_phone
  if by_phone.wanted():
    return Result(by_phone.send(by_phone.LOCK if command is DoorCommand.LOCK else by_phone.UNLOCK))
  with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as link:
    link.settimeout(B1_TIMEOUT_S)
    try:
      link.connect(path or B1_SOCKET)
    except OSError:
      return Result("not_sent")
    try:
      link.sendall(json.dumps({"command": command.value}).encode() + b"\n")
      answer = json.loads(link.makefile().readline(4096))
      return Result({"done": "done", "failed": "not_sent"}.get(answer["status"], "unknown"))
    except (OSError, ValueError, KeyError, TypeError):
      return Result("unknown")


def boot_time_ns():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, "CLOCK_BOOTTIME") else time.monotonic_ns()


def is_offroad():
  try:
    return ONROAD.read_bytes() == b"0" and OFFROAD.read_bytes() == b"1"
  except OSError:
    return False


class IgnitionGuard:
  """Whether the ignition is known to be off. Anything stale or unknown is no; reason says why."""

  def __init__(self, receive, clock=boot_time_ns, offroad=is_offroad):
    self.receive, self.clock, self.offroad, self.last = receive, clock, offroad, None
    self.reason = "waiting"

  def __call__(self):
    try:
      self.last = self.receive() or self.last
      msg = self.last
      if not self.offroad():
        self.reason = "not_offroad"
      elif msg is None:
        self.reason = "missing_panda"
      elif not msg.valid or not 0 <= self.clock() - msg.logMonoTime <= PANDA_MAX_AGE_NS:
        self.reason = "stale_or_invalid_panda"
      elif not len(msg.pandaStates) or any(p.pandaType == "unknown" for p in msg.pandaStates):
        self.reason = "unknown_panda"
      elif any(p.ignitionLine or p.ignitionCan for p in msg.pandaStates):
        self.reason = "ignition_on"
      else:
        self.reason = "off"
    except Exception:
      self.reason = "unavailable"
    return self.reason == "off"


def wait_for_ignition(ignition, monotonic=time.monotonic, sleep=time.sleep):
  deadline = monotonic() + 2
  while monotonic() < deadline:
    if ignition():
      return None
    if ignition.reason in ("ignition_on", "not_offroad"):
      break
    sleep(.025)
  return "ignition_not_confirmed_off"


def vehicle_check(_command=None):
  """None on a GM car (the board speaks no other) whose ignition is off, else why not."""
  from openpilot.cereal import car, messaging
  from openpilot.selfdrive.carrot.obd_control import is_gm
  try:
    with car.CarParams.from_bytes(CAR_PARAMS.read_bytes()) as params:
      if not is_gm(params.carFingerprint):
        return "vehicle_not_confirmed"
  except Exception:
    return "vehicle_not_confirmed"
  panda = messaging.sub_sock("pandaStates", conflate=True)
  return wait_for_ignition(IgnitionGuard(lambda: messaging.recv_one_or_none(panda)))


def run_command(command, execute, *, check, send):
  reason = check(command)
  if reason is not None:
    return Result(reason)
  if not execute:
    return Result("dry_run")
  reason = check(command)   # once more, right before sending
  if reason is not None:
    return Result(reason)
  return send(command)
