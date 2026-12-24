"""Which phone opens this car, how near it has to come, and the latest signal of its link.

Whoever's phone is written here can open the car, so only the settings page writes it, with the ignition on (see
server/features/phone_doors.py). The folder and the formats are those of the tool this grew out of: a comma set up with
that tool keeps its phone."""
import json
import os
from pathlib import Path
import re
import tempfile
import time

from .doors import private_directory, read_private_file

DIRECTORY = Path("/data/wayon-door")
RUNTIME = Path(f"/dev/shm/wayon-link-rssi-{os.geteuid()}")
ADDRESS, PROFILE, LIVE = "system-phone.address", "system-unlock.json", "sample.json"
MAX_REVISION = 2**31 - 1
MAX_STATE_AGE_S = 12
MIN_GAP = 3
# The reading that opens, from "comes close" to "opens early", as five steps of the slider in the phone app. The one that
# locks stays: replayed with a lower one, a car parked next to a house stayed open, because indoors reads -20 to -26.
OPEN, USUAL, LOCK = (-12, -14, -15, -16, -17), 2, -20


def valid_address(text):
  return bool(re.fullmatch(r"[0-9A-F]{2}(?::[0-9A-F]{2}){5}", text)) and text not in (
    "00:00:00:00:00:00", "02:00:00:00:00:00", "FF:FF:FF:FF:FF:FF")


def registered(directory=None):
  """The address of the phone that opens this car, or None."""
  try:
    text = read_private_file(directory or DIRECTORY, ADDRESS).strip().decode("ascii")
  except (OSError, ValueError):
    return None
  return text if valid_address(text) else None


def valid_thresholds(near, far):
  return type(near) is int and type(far) is int and -128 <= far <= near - MIN_GAP and near <= 126


def profile(directory=None):
  data = json.loads(read_private_file(directory or DIRECTORY, PROFILE))
  if not isinstance(data, dict) or not valid_thresholds(data.get("near"), data.get("far")):
    raise ValueError("invalid thresholds")
  revision = data.get("thresholdRevision", 0)
  if type(revision) is not int or not 0 <= revision <= MAX_REVISION:
    raise ValueError("invalid threshold revision")
  return data, revision


def _replace(directory, name, text, durable=False):
  fd, temp = tempfile.mkstemp(dir=directory, prefix=".link-rssi-")
  try:
    with os.fdopen(fd, "w", encoding="ascii") as stream:
      stream.write(text)
      if durable:
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temp, directory / name)
    if durable:
      fd = os.open(directory, os.O_DIRECTORY)
      try:
        os.fsync(fd)
      finally:
        os.close(fd)
  finally:
    Path(temp).unlink(missing_ok=True)


def _save_profile(near, directory):
  try:
    data, revision = profile(directory)
  except (OSError, ValueError):
    data, revision = {}, -1
  data.update(near=near, far=LOCK, thresholdRevision=(revision + 1) % MAX_REVISION)
  _replace(directory, PROFILE, json.dumps(data, separators=(",", ":")), durable=True)


def register(address, directory=None):
  directory = directory or DIRECTORY
  if not valid_address(address):
    raise ValueError("invalid phone address")
  directory.mkdir(mode=0o700, exist_ok=True)
  private_directory(directory)
  _save_profile(OPEN[USUAL], directory)
  _replace(directory, ADDRESS, address + "\n", durable=True)


def forget(directory=None):
  directory = directory or DIRECTORY
  for name in (ADDRESS, PROFILE):   # without the second the older tool does nothing either
    (directory / name).unlink(missing_ok=True)


def sensitivity(directory=None):
  """The slider's step now: the nearest one, when the thresholds were set by hand."""
  near = profile(directory)[0]["near"]
  return min(range(len(OPEN)), key=lambda step: abs(OPEN[step] - near))


def set_sensitivity(step, directory=None):
  directory = directory or DIRECTORY
  if registered(directory) is None:
    raise ValueError("no phone")
  _save_profile(OPEN[step], directory)


def publish(revision, reading, status, runtime=None):
  runtime = runtime or RUNTIME
  runtime.mkdir(mode=0o700, exist_ok=True)
  private_directory(runtime)
  _replace(runtime, LIVE, json.dumps({"revision": revision, "rssi": reading, "status": status,
                                      "stamp": time.monotonic_ns() // 1_000_000}))


def live(runtime=None):
  """received, not_seen, link_error or park_required, as of a moment ago; None when nobody is looking for the phone."""
  try:
    sample = json.loads(read_private_file(runtime or RUNTIME, LIVE))
    age = time.monotonic_ns() / 1e6 - sample["stamp"]
    return sample["status"] if 0 <= age <= MAX_STATE_AGE_S * 1000 else None
  except (OSError, ValueError, TypeError, KeyError):
    return None
