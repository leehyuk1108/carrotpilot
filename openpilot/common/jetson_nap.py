"""When a Jetson with permanent power may sleep. jetlinkd acts on it (modeld/jetlink/nap.py). No Jetlink or network imports.

JetsonSleep: minutes from the ignition going off, 0 for never. Once the car is locked with its doors closed one minute is enough.
It wakes for an unlocked car, an open door or the ignition, for a press on the web page, and for a model that has to be prepared.
Nobody opens a door within two minutes of the unlocking: it sleeps again.
"""
import json
from pathlib import Path
import time

from openpilot.common import jetlink_status, jetson_models

PARAM = 'JetsonSleep'
WAKE = Path('/dev/shm/hl-jetson-wake')  # Its time says when somebody asked for the Jetson.
DOOR = Path('/dev/shm/params/d/OffroadDoorOpen')  # navdy_bridge
LOCK = Path('/data/wayon_cloud/door_lock_status.json')  # wayon_impactd
LOCKED, UNLOCKED, ASKED, WORK = 60., 120., 180., 3600.
CAR_STALE = 5.  # s without the manager's word on the ignition before the car no longer counts as off


def wake():
  """For whoever knows first that the Jetson will be needed. Harmless when it is awake."""
  try:
    WAKE.touch()
  except OSError:
    pass


def napping(link=None):
  link = jetlink_status._snapshot()[2] if link is None else link
  return (link.get('preparation') or {}).get('stage') == 'nap'


def setting():
  try:
    from openpilot.common.params import Params
    return Params().get_int(PARAM)
  except Exception:  # Unknown until the comma has restarted after the update that brought it
    return 0


def web_status():
  link = jetlink_status._snapshot()[2]
  return {'minutes': setting(), 'asleep': napping(link), 'why': link.get('nap')}


def rouse(limit=15., sleep=time.sleep, clock=time.monotonic):
  """wake(), and wait until a program can work on the Jetson."""
  if not napping():
    return
  wake()
  end = clock() + limit
  while clock() < end and jetlink_status._snapshot()[2].get('state') not in ('loading', 'ready'):
    sleep(.2)


def _time(path):
  try:
    return path.stat().st_mtime_ns
  except OSError:
    return None


def _locked():
  try:
    value = json.loads(LOCK.read_text())
    return value.get('locked') if isinstance(value.get('locked'), bool) else None
  except (OSError, ValueError, AttributeError):
    return None


def _door_open():
  try:
    return DOOR.read_bytes().strip() == b'1'
  except OSError:
    return False


def _off():
  """True with the ignition off, None if the manager does not say."""
  from openpilot.system.manager.parked import WEB_STALE_S, read_state
  state = read_state(max_age=WEB_STALE_S)
  return None if state is None else state.get('started') is False and state.get('ignition') is False


def _work():
  """Models to prepare, and the choice: a new one wakes the Jetson, too."""
  chosen = jetson_models.read('requested')
  return tuple(sha for sha, _ in jetson_models.jobs()), chosen and chosen['id']


class Policy:
  def __init__(self, clock=time.monotonic):
    self.clock, self.minutes, self.until, self.car_at = clock, 0, None, clock()
    self.lock = self.asked = self.work = self.work_at = None
    self.looked = -1.

  def later(self, seconds):
    self.until = max(self.until, self.clock() + seconds)

  def awake(self, minutes):
    """Call it often: whether the Jetson has to be awake now."""
    now, off = self.clock(), _off()
    if off is not None:
      self.car_at = now
    first, changed, self.minutes = self.until is None, minutes != self.minutes, minutes
    if first or changed or off is False or now - self.car_at > CAR_STALE or _door_open():
      self.until = now + minutes * 60
    if off is False:
      self.lock = self.work = None
      return True
    if self.work is None or now - self.looked >= 1:
      self.looked, work = now, _work()
    else:
      work = self.work
    lock, asked = _locked(), _time(WAKE)
    if lock is not None and self.lock is not None and lock != self.lock:
      if lock:
        self.until = min(self.until, now + LOCKED)
      else:
        self.later(UNLOCKED)
    self.lock = self.lock if lock is None else lock
    if asked != self.asked and not first:
      self.later(ASKED)
    self.asked = asked
    if work != self.work:
      if self.work is not None:
        self.later(ASKED)
      self.work, self.work_at = work, now
    working = bool(work[0]) and now - self.work_at < WORK
    return minutes <= 0 or working or now < self.until
