"""When a Jetson with permanent power may sleep. jetlinkd acts on it (modeld/jetlink/nap.py). No Jetlink or network imports.

JetsonSleep: minutes from the ignition going off, 0 for never. Once the car is locked with its doors closed one minute is enough.
It wakes for an unlocked car, an open door or the ignition, and for a press on the web page.
Nobody opens a door within two minutes of the unlocking: it sleeps again.
An errand is an update, or a model to prepare or to change to, without a driver in sight. It sleeps again soon after that is done.
"""
import json
from pathlib import Path
import time

from openpilot.common import jetlink_status, jetson_models

PARAM = 'JetsonSleep'
WAKE = Path('/dev/shm/hl-jetson-wake')  # Its time says when somebody asked for the Jetson.
ERRAND = Path('/dev/shm/hl-jetson-errand')  # The same for an update, or a look at whether there is one.
DOOR = Path('/dev/shm/params/d/OffroadDoorOpen')  # navdy_bridge
LOCK = Path('/data/wayon_cloud/door_lock_status.json')  # wayon_impactd
LOCKED, UNLOCKED, ASKED, WORK, DONE = 60., 120., 180., 3600., 30.
GLANCE, RISE = 4., 25.  # s that a restart of the comma waits for a Jetson that may sleep, and for one that does
CALLED = 60.  # s for the work that was asked for to begin
UPDATE = 7200.  # s after which an update hangs for sure. One that begins with the setting on is ended after an hour (jetson_release.LIMIT).
CAR_STALE = 5.  # s without the manager's word on the ignition before the car no longer counts as off


def wake(errand=False):
  """For whoever knows first that the Jetson will be needed. Harmless when it is awake."""
  try:
    (ERRAND if errand else WAKE).touch()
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
  return {'minutes': setting(), 'asleep': napping(link), 'why': link.get('nap'), 'errand': link.get('errand') is True}


def rouse(limit=25., sleep=time.sleep, clock=time.monotonic):
  """wake() for an errand, and wait until a program can work on the Jetson: an update is turned away while a model is loaded."""
  wake(errand=True)  # Also when it is awake: it stays so for the work that is about to begin.
  end, slept, waited, sleeps = clock() + limit, False, False, setting() > 0
  while clock() < end:
    link = jetlink_status._snapshot()[2]
    state, stage = link.get('state'), (link.get('preparation') or {}).get('stage')
    slept = slept or stage in ('nap', 'wake')
    if state == 'ready' or not (slept or sleeps) or not (stage in (None, 'load', 'warmup') if state == 'loading' else slept):
      break
    waited = True
    sleep(.2)
  if waited:
    wake(errand=True)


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


def _work():
  """Models to prepare, with whether they are downloaded, and a choice that the Jetson has not taken yet."""
  request = jetson_models.selection()[1]
  return tuple((sha, (jetson_models.FILES / (sha + '.onnx')).is_file()) for sha, _ in jetson_models.jobs()), request and request['id']


def _progress():
  """What is done to the model that is prepared now, and how far that is."""
  now = jetson_models.work()
  return ((now['sha'], now.get('stage')), int(now['fraction'] * 20)) if type(now.get('fraction')) in (int, float) else None


class Policy:
  """until: for the driver, who is there or coming. unsure: nobody knows. task: for errands, until they are done."""

  def __init__(self, clock=time.monotonic, updating=lambda: False):
    self.clock, self.updating, self.minutes, self.until, self.unsure = clock, updating, 0, None, 0.
    self.car_at = self.task = clock()
    self.lock = self.door = self.asked = self.called = self.work = self.work_at = None
    self.looked, self.update, self.began, self.blind, self.updates, self.working, self.steps = -1., False, None, None, False, False, {}
    self.busy = self.driver = False  # whether there is such work, and whether it is awake for the driver, too

  def later(self, seconds):
    self.until = max(self.until, self.clock() + seconds)

  def running(self, sure=False):
    """Whether the Jetson is updated now. What cannot be read is as it was, and with sure it is. But none takes that long."""
    now = self.clock()
    try:
      runs, self.blind = self.updating(), None
      self.update = runs
    except Exception:
      self.blind = now if self.blind is None else self.blind
      self.update = self.update and self.unread()  # The next one may be another one.
      runs = self.update or sure
    self.began = None if not runs else now if self.began is None else self.began
    return runs and now - self.began < UPDATE

  def unread(self):
    """Whether that cannot be read. After such a long time that is no reason to stay awake any more."""
    return self.blind is not None and self.clock() - self.blind < UPDATE

  def awake(self, minutes):
    """Call it often: whether the Jetson has to be awake now."""
    now, off, door = self.clock(), jetson_models.ignition_off(), _door_open()
    self.busy = False
    if off is not None:
      self.car_at = now
    first, changed, self.minutes = self.until is None, minutes != self.minutes, minutes
    if first:
      self.until = now
    if changed or off is False:
      self.began = None  # Nothing is read then, so an update that is seen next may be another one.
    if first or changed or now - self.car_at > CAR_STALE:
      self.unsure = now + minutes * 60
      self.until = min(self.until, self.unsure)  # It may be from a longer setting.
    if off is False or door:
      self.until = now + minutes * 60
    if off is False:
      self.lock, self.work, self.driver = None, None, True
      return True
    lock, asked, called = _locked(), _time(WAKE), _time(ERRAND)
    if called != self.called and not first:
      self.task = max(self.task, now + CALLED)
    self.called = called
    if self.work is None or now - self.looked >= 1:
      self.looked, work, self.updates = now, _work(), self.running(sure=self.working or now < self.task)  # Something was asked for.
      if work != self.work:
        self.steps.clear()
      step = _progress()
      if step and step[1] > self.steps.get(step[0], -1):  # It goes on. The same way once more, after a failure, is no reason to stay awake.
        self.steps[step[0]], self.work_at = step[1], now
    else:
      work = self.work
    if lock is False and self.lock is True:
      self.later(UNLOCKED)
    elif lock and not door and (self.lock is False or self.door):
      self.until, self.unsure = min(self.until, now + LOCKED), min(self.unsure, now + LOCKED)
    self.lock, self.door = self.lock if lock is None else lock, door
    if asked != self.asked and not first:
      self.later(ASKED)
    self.asked = asked
    if work != self.work:
      if self.work is not None and any(work):
        self.task = now + ASKED
      self.work, self.work_at = work, now
    before, self.working = self.working, self.updates or any(work) and now - self.work_at < WORK
    if before and not self.working:
      self.task = now + DONE
    self.busy, self.driver = minutes > 0 and (self.working or now < self.task), now < self.until
    return minutes <= 0 or self.busy or now < max(self.until, self.unsure)


class BeforeRestart:
  """A Jetson that slept while the comma restarted did not come back to it in the night of 2026-12-30: first wake it. The manager asks
  in every loop whether to wait, and goes on with its work meanwhile. Not a moment with the ignition on: somebody is about to drive."""
  def __init__(self, clock=time.monotonic):
    self.clock, self.began, self.sleeps = clock, None, False

  def waits(self, off):
    try:
      if not off or setting() <= 0:
        return False
      if self.began is None:
        self.began = self.clock()
        wake(errand=True)
      link, waited = jetlink_status._snapshot()[2], self.clock() - self.began
      if link:  # Nothing is heard while the USB is set up again.
        self.sleeps = link.get('nap') != 'failed' and (link.get('preparation') or {}).get('stage') in ('nap', 'wake')
      return waited < (RISE if self.sleeps else GLANCE)  # The nap shows only when the comma has left the USB, seconds after the last word on it.
    except Exception:  # Nothing here may keep the comma from restarting.
      return False
