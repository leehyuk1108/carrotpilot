"""A comma update brings new Jetson programs with it. They are installed here, without a press on the page (2026-12-30).

Once for every version of the comma, and only after the comma has restarted with it: both sides change together, and the
commit that is running is the one that made the bundle. The ignition is off then. A Jetson with power from the ignition alone
does not answer at that time, and gets it while the car is held in P. For the others P is the second choice, after a long
wait: the driver may leave at any moment, and the cluster and the model of the Jetson are gone for some minutes. The work
itself, what stops it and the way back to the old programs are those of the button (tools/jetlink/jetson_release.py).
"""
import asyncio
import json
import os
import time

from openpilot.common import jetson_nap, restart_record
from openpilot.common.repo_update import RepoBusyError, repo_lock

from openpilot.selfdrive.carrot.server.config import CARROT_STATE_DIR
from .jetson_setup import AUTO_KEY, LOCK_KEY, HelperError, commit, helper, job, paired

PATH = os.path.join(CARROT_STATE_DIR, 'jetson_auto_update.json')
CHECK, WATCH = 5., 1.  # s between two steps, and between two looks at the car: P, D and P again is a new stop
# s that the car stands before anything begins. SILENT: in P, with a Jetson that did not answer while the ignition was off, or a
# comma that goes off with it and never sees that time.
SETTLED, SILENT = {'off': 30., 'parked': 600.}, 60.
TRIES, KEEP = 3, 10  # installations for each version, over all restarts, and the versions that this is known for
AGAIN = 900.  # s after one that failed. The Jetson takes up to 6 minutes to be back on its old programs.
# Nothing went wrong, the time was: s until the next look, longer every time, and no more than LOOKS while the car stands.
LOOKS, LATER = 4, {'connection': 60., 'car': 60., 'running': 60., 'leaving': 60., 'preparing': 120., 'waiting': 600., 'mobile': 1800.}
NO_ANSWER = 2  # looks in a row with the ignition off, after 90 s: the comma may turn itself off after 5 minutes
GONE = 60.  # s without a stop before the next one is another one. The state of the car may be missing for a moment.
WAITING = ('unconfirmed', 'wiring-unconfirmed')  # It is still busy with an earlier change.


def car():
  from tools.jetlink import v3_usb  # noqa: TID251 - top-level JetLink tools
  return v3_usb.standing()


def running_version():
  """The commit that the manager started with. The checkout may be ahead of it."""
  from openpilot.common.params import Params
  value = Params().get('GitCommit') or ''
  return value.decode() if isinstance(value, bytes) else value


def power_was_cut():
  """Whether the comma lost its power last time, as every time in a car where it has power from the ignition alone."""
  from openpilot.common.params import Params
  try:
    last = Params().get('LastRestart')
    # Nobody said why it went off, but the power chip was asked, and it did more than start again.
    return last['cause'] == 'power_loss' or last['cause'] == 'unexpected' and "'warm'" not in last['powerOn']
  except Exception:
    return False


def this_boot():
  try:
    return restart_record.boot_id()
  except OSError:
    return None


def load(path=PATH):
  try:
    with open(path, encoding='utf-8') as file:
      value = json.load(file)
    return value if isinstance(value, dict) and isinstance(value.get('tries'), dict) else {}
  except (OSError, ValueError):
    return {}


class AutoUpdate:
  """state: the version it is for, how often each one was tried, the looks at this stop, and the result once there is nothing
  more to do for the version."""

  def __init__(self, lock, path=PATH, clock=time.monotonic, car=car, commit=commit, running=running_version, paired=paired, job=job, helper=helper,
               rouse=jetson_nap.rouse, repo=repo_lock, cut=power_was_cut, boot=this_boot):
    self.lock, self.path, self.clock, self.repo, self.cut = lock, path, clock, repo, cut
    self.car, self.commit, self.running, self.paired, self.job, self.helper, self.rouse = car, commit, running, paired, job, helper, rouse
    self.state = load(path)
    if self.state.get('boot') != (started := boot()):  # Another stop, whatever the car did when the comma went off.
      self.state.update(boot=started, at=None, looks=0, mute=0)
    self.place, self.since, self.ours = None, clock(), False
    self.look = self.rest = 0.  # look: when the next one is due. rest: after a failure, wherever the car is.

  def save(self, **value):
    self.state = {**self.state, **value}
    os.makedirs(os.path.dirname(self.path), exist_ok=True)
    temporary = self.path + '.tmp'
    with open(temporary, 'w', encoding='utf-8') as file:
      json.dump(self.state, file)
      file.flush()
      os.fsync(file.fileno())  # The tries count over a power cut.
    os.replace(temporary, self.path)

  def tries(self, more=0):
    """All of them, with those of this version changed."""
    head, tries = self.state['commit'], self.state['tries']
    return {**tries, head: max(0, tries.get(head, 0) + more)}

  def tried(self):
    return self.state['tries'].get(self.state['commit'], 0)

  def looks(self):
    return self.state.get('looks', 0)

  def pending(self):
    """The version that the Jetson was not compared with yet."""
    head = self.commit()
    return head if head and not (self.state.get('commit') == head and self.state.get('result')) and self.paired() else None

  def plan(self):
    """What a waiting update waits for, for the page. None when nothing comes by itself."""
    head = self.pending()
    if head is None:
      return None
    if self.running() != head:
      return 'restart'
    silent = self.state.get('silent')
    if silent and self.place != 'parked' or self.place is None and self.cut():
      return 'park'
    if self.looks() >= LOOKS:
      return None
    return 'soon' if silent or self.place == 'parked' and self.cut() or self.place == 'off' else 'stop'

  def settled(self):
    now, place, at = self.clock(), self.car(), self.state.get('at')
    if place != self.place:
      self.place, self.since = place, now
    if place not in (None, at) or place is None and at and now - self.since >= GONE:  # Another stop. After a restart of this server it is the same one.
      self.look, value = 0., {'at': place, 'looks': 0, 'mute': 0}
      if self.looks():
        self.save(**value)
      else:
        self.state.update(value)
    waited = now - self.since
    return place is not None and (waited >= SETTLED[place] or place == 'parked' and waited >= SILENT and bool(self.state.get('silent') or self.cut()))

  def failed(self, code, begun=False):
    """begun: the installation, which was counted then. A comma that goes off in the middle never gets here."""
    now = self.clock()
    if code in LATER:
      looks = self.looks() + 1
      self.look = now + LATER[code] * looks
      value = {'looks': looks, 'mute': self.state.get('mute', 0) + 1 if code == 'connection' and not begun else 0}
      if begun and code != 'connection':  # Nothing was changed on the Jetson.
        value['tries'] = self.tries(-1)
      if self.place == 'off' and value['mute'] >= NO_ANSWER:
        value['silent'] = True
    else:
      self.rest = now + AGAIN
      value = {'tries': self.tries(0 if begun else 1), 'mute': 0}
      if value['tries'][self.state['commit']] >= TRIES:
        value['result'] = 'failed'
    self.save(**value)
    print(f'[jetson_auto_update] {code}, looks={self.looks()}, tries={self.tried()}', flush=True)

  async def step(self):
    head = self.pending()
    settled = self.settled()
    if head is None and not self.ours:
      return
    value = self.job('update') or {}
    if value.get('state') == 'running' or self.lock.locked() or (self.job('disk') or {}).get('state') in ('running', 'paused'):
      return
    if self.ours:
      self.ours = False
      if value.get('state') == 'error':
        self.failed(value.get('code') or 'unexpected', begun=True)
        return
    if head is None or self.running() != head:
      return
    if self.state.get('commit') != head:
      tries = dict(list(self.state.get('tries', {}).items())[-KEEP:])  # One that failed here before may come back.
      self.state = {name: self.state.get(name) for name in ('at', 'boot')}
      self.save(commit=head, tries=tries, looks=0, mute=0)
      self.look = self.rest = 0.
    if settled and self.looks() < LOOKS and self.clock() >= max(self.look, self.rest):
      async with self.lock:
        await self.attempt(head)

  async def attempt(self, head):
    tried = self.tried()
    try:
      await asyncio.to_thread(self.rouse)
      found = await self.helper('update', 'check')
      if self.state.get('mute') or self.place == 'off' and self.state.get('silent'):  # It has power.
        self.save(mute=0, silent=bool(self.state.get('silent')) and self.place != 'off')
      blockers = found['jetson'].get('blockers') or []
      if any(name not in WAITING for name in blockers):
        self.save(result='blocked')
      elif blockers:
        self.failed('waiting')
      elif not found['needed']:
        self.save(result='current', tries={name: count for name, count in self.state['tries'].items() if name != head})
      elif self.tried() >= TRIES:
        self.save(result='failed')  # The comma or this server went off during the last one.
      else:
        await self.install(head)
    except HelperError as error:
      self.failed(error.code)
    except RepoBusyError:
      self.failed('running')
    except (OSError, ValueError, KeyError, TypeError, TimeoutError) as error:
      print(f'[jetson_auto_update] {type(error).__name__}: {error}', flush=True)
      self.failed('unexpected', begun=self.tried() > tried)  # It may have begun, and counts once.

  async def install(self, head):
    with self.repo():  # An update of the comma changes the checkout only with this lock, and never while the Jetson's runs.
      # The look took a while. Whoever started the car meanwhile gets the whole wait again.
      if not self.settled() or self.commit() != head or self.running() != head:
        return
      self.save(tries=self.tries(1))
      try:
        await self.helper('update', 'auto', {'by': self.since})  # Only for the stop that was waited for, whatever takes long here.
      except HelperError:  # It did not begin.
        self.save(tries=self.tries(-1))
        raise
      self.ours = True
      print('[jetson_auto_update] started', flush=True)


def start(app):
  app[AUTO_KEY] = AutoUpdate(app[LOCK_KEY])
  return asyncio.create_task(loop(app[AUTO_KEY]))


async def loop(auto):
  async def every(seconds, work):
    while True:
      try:
        if asyncio.iscoroutine(value := work()):
          await value
      except Exception as error:
        print(f'[jetson_auto_update] {type(error).__name__}: {error}', flush=True)
      await asyncio.sleep(seconds)
  await asyncio.gather(every(WATCH, auto.settled), every(CHECK, auto.step))
