"""jetlinkd's side of the sleeping Jetson: ask it, leave the USB, and be back on it at once when it is needed.

The Jetson says whether it can sleep (tools/jetlink/jetson_v3/nap.py, sent along with the question). Then this side has the last
word, with the ignition looked up at that moment, and once more when the Jetson has begun to wait for the comma to leave. After that
jetlinkd always takes the comma off the USB, even if it is needed again by then, so that the Jetson never waits for a cable that is
pulled later. The comma's return is the signal that wakes it.
"""
import itertools
import json
from pathlib import Path
import shlex
import subprocess
import threading
import time

from openpilot.common import jetson_models, jetson_nap
from openpilot.common.swaglog import cloudlog

PROGRAM = Path(__file__).resolve().parents[4] / 'tools/jetlink/jetson_v3/nap.py'
AGAIN, NEVER = 30., ('platform', 'firmware', 'failed', 'stuck')  # A no is for now, except for these.
NOT_READY, LOADING, BUILD = 600., 2000., 1000.  # s to wait for a model link that does not get ready, for its model, and for the Jetson's work on one
GONE = .3  # s without a Jetson on the cable, which a sleeping one still is. Another one may follow.
AWAY = 120.  # s that the comma waits for one to come back to its work
SHORT, VAIN = 120., 3  # s: longer naps without any sleep are worth telling, at once after an error, else after so many in a row
LATE = 15.  # s after the last word the Jetson soon no longer waits for the comma to leave (LEAVE there)
AGAIN_ON = (8., 20., 30., 60.)  # s after which the comma goes off and on the USB once more, the last one over and over. Usually it takes 3.2.
FAILED = 60.


def command(action):
  from tools.jetlink import v3_usb  # noqa: TID251 - top-level JetLink tools
  _, login = v3_usb.connect(v3_usb.management.STATE)
  return [*login, 'sudo -n /usr/bin/python3 -IBc ' + shlex.join([PROGRAM.read_text(), action])]


def stay():
  """The comma does not leave after all, so the Jetson must not wait for that. It gives up by itself after some seconds, too."""
  subprocess.run(command('stay'), stdin=subprocess.DEVNULL, capture_output=True, timeout=10, check=True)


def ask(decide):
  """The Jetson's answer, or decide(answer) if it can sleep: None to let it, else why not."""
  with subprocess.Popen(command('ask'), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True) as process:
    limit = threading.Timer(30, process.kill)
    limit.start()
    try:
      answer = json.loads(process.stdout.readline())
      if answer.get('ok') is not True:
        return answer
      if reason := decide(answer):
        return {'why': reason}
      try:
        process.stdin.write('sleep\n')
        process.stdin.flush()
        return json.loads(process.stdout.readline())
      except (OSError, ValueError):
        return {'why': 'error', 'sent': True}  # It may have heard it, but whoever leaves now may leave it awake.
    finally:
      limit.cancel()
      process.kill()


def updating():
  from tools.jetlink import jetson_release  # noqa: TID251 - top-level JetLink tools
  return jetson_release.working()


class Nap:
  """asleep: the comma has to stay off the USB. A thread, because the unlocking of the car must not wait for the link's work."""

  def __init__(self, state, attached, ask=ask, policy=None, minutes=None, clock=time.monotonic, off=jetson_models.ignition_off, updating=updating,
               stay=stay):
    self.state, self.attached, self.ask, self.clock, self.off, self.updating, self.stay = state, attached, ask, clock, off, updating, stay
    self.policy = policy or jetson_nap.Policy(clock, updating)
    self.minutes = minutes or self.setting
    self.asleep, self.left, self.why, self.since, self.next_ask, self.idle_since = False, False, None, None, 0., None
    # Until it sleeps again. driver: awake for somebody at the car. errand: with nobody there, only for work that was asked for on the
    # web page. busy: for such work, so the comma may not shut down (automatic_shutdown.py): only it can put the Jetson to sleep.
    self.driver = self.errand = self.busy = False
    self.lost, self.missing = False, None  # another Jetson may be on the cable now; since when there is none
    self.loading_since = self.building_since = None
    self.length, self.vain = 0., 0  # s of the last nap; naps in a row without any sleep
    self.read_at, self.value = None, 0

  def setting(self):
    if self.read_at is None or self.clock() - self.read_at > 2:
      self.read_at, self.value = self.clock(), jetson_nap.setting()
    return self.value

  def step(self):
    minutes = self.minutes()
    if minutes <= 0:
      self.policy.minutes = 0  # Its time begins when it is switched on again.
      self.why = self.why if self.why == 'failed' else None
      self.driver = self.errand = self.busy = False
      if not self.asleep:
        return  # Off: nothing is read or done beside the setting.
    now = self.clock()
    self.missing = None if self.attached() else now if self.missing is None else self.missing
    if self.missing is not None and now - self.missing > GONE:  # Watched here: jetlinkd is busy while it leaves and comes back.
      return self.gone()
    awake = self.policy.awake(minutes)
    if awake:
      self.driver = self.policy.driver
      self.errand = not self.driver and (self.policy.busy or self.errand)
      self.busy = self.policy.busy or self.busy and self.off() is not False
      if self.asleep and self.left:
        self.over()
      self.idle_since = self.loading_since = self.building_since = None
      return
    if self.idle_since is None:
      self.idle_since = now
    if self.why in NEVER or now - self.idle_since > NOT_READY:
      self.busy = False  # It may not sleep at all.
    if self.asleep or self.why in NEVER or not self.settled() or now < self.next_ask:
      return
    self.next_ask = now + AGAIN
    try:
      answer = self.ask(self.decide)
    except (OSError, ValueError, AttributeError, RuntimeError, subprocess.SubprocessError) as error:
      answer = {'why': 'login', 'error': f'{type(error).__name__}: {error}'[:200]}
    if answer.get('ok') is True and (reason := self.reason() or ('error' if self.late() else None)):
      answer = {'why': reason, 'sent': True}  # The answer took a while.
    if answer.get('sent'):
      try:
        self.stay()
      except (OSError, ValueError, RuntimeError, subprocess.SubprocessError):
        cloudlog.exception('The Jetson was not told that the comma stays')
    if answer.get('ok') is True:
      self.why, self.left, self.lost, self.asleep = None, False, False, True
      self.driver = self.errand = self.busy = False
    else:
      self.why = str(answer.get('why') or 'error')
      if self.why == 'needed':
        self.why = None
      elif self.why == 'started' and now - self.idle_since <= NOT_READY:
        self.busy = True  # A comma that turned itself off now would leave it awake for good.
    cloudlog.event('jetson nap', answer=answer)

  def settled(self):
    """No model is on its way into the Jetson. One that does not get ready counts only for so long, and so does a link that does not."""
    state, now = self.state(), self.clock()
    if state == 'ready':
      self.loading_since = self.building_since = None
      return True
    if state != 'building':
      self.building_since = None
    elif self.building_since is None:
      self.building_since = now
    if self.loading_since is None:
      if state not in ('loading', 'building'):
        return now - self.idle_since >= NOT_READY
      self.loading_since = now
    if self.building_since is not None and self.building_since - self.loading_since < LOADING + AGAIN and now - self.building_since < BUILD:
      return False  # After long downloads, too. Only the one that began until about then, or it would go on forever.
    return now - self.loading_since >= LOADING

  def reason(self):
    """Why it has to stay awake, with everything looked up at this moment, or None."""
    self.read_at, self.policy.looked = None, -1.
    if self.policy.running() or self.policy.unread():
      return 'update'
    if self.policy.awake(self.minutes()) or self.off() is not True:
      return 'needed'
    return None if self.settled() else 'model'

  def decide(self, answer):
    """The Jetson could sleep. The last word, and why not."""
    last, length, self.length = answer.get('last') or {}, self.length, 0.
    if last.get('sleeps'):
      self.vain = 0
    elif length > SHORT:
      self.vain += 1
      if last.get('error') or self.vain >= VAIN:
        return 'stuck'
    self.since = self.clock()
    return self.reason()

  def late(self):
    return self.clock() - self.since > LATE

  def leave(self):
    """The comma is off the USB. If that took too long it comes back at once: the Jetson may not have waited, or may sleep already."""
    self.left = True
    if self.late():
      cloudlog.error('It took too long to leave the Jetson for its nap')
      self.asleep, self.next_ask = False, self.clock() + NOT_READY

  def over(self):
    self.length = self.clock() - self.since
    cloudlog.event('jetson nap over', minutes=round(self.length / 60, 1))
    self.asleep = False

  def gone(self):
    """Its cable was pulled, or its power. The next Jetson is met like any other. One that did not wake is still not tried again."""
    self.asleep, self.lost, self.length, self.vain = False, True, 0., 0
    self.idle_since = self.loading_since = self.building_since = None
    self.driver = self.errand = False
    self.missing = self.clock() if self.missing is None else self.missing  # come_back() may see it first
    self.busy = self.policy.running(sure=self.busy) or self.busy and self.clock() - self.missing < AWAY
    if self.why != 'failed':
      self.why = None

  def failed(self):
    """It did not wake for the comma. Not again until this program is started anew."""
    self.why = 'failed'
    cloudlog.error('The Jetson did not wake')

  def run(self):
    while True:
      try:
        self.step()
      except Exception:
        cloudlog.exception('jetson nap')
        self.asleep = False
        time.sleep(10)
      time.sleep(.1 if self.asleep else .5)

  def start(self):
    threading.Thread(target=self.run, name='jetson-nap', daemon=True).start()
    return self


def come_back(nap, owner, cable, udc, attached, alive, wait=time.sleep, clock=time.monotonic):
  """Onto the bus, again and again until the Jetson has the comma or is gone: every time is a signal to wake up. owner has its
  descriptors written already. Returns the network and the seconds it took, or None."""
  began, failed, missing = clock(), False, None
  owner.bind(udc)
  link = cable(owner)
  try:
    link.start()
    for number in itertools.count():
      end = clock() + AGAIN_ON[min(number, len(AGAIN_ON) - 1)]
      while clock() < end:
        if owner._configured():
          return link, clock() - began
        missing = None if attached() else clock() if missing is None else missing
        if missing is not None and clock() - missing > GONE:
          return link, None
        alive()
        wait(.02)
      if not failed and clock() - began > FAILED:
        nap.failed()
        failed = True
      cloudlog.warning('The Jetson did not take the comma after its nap: once more')
      link.close()
      owner.rebind()
      link = cable(owner)
      link.start()
  except BaseException:
    link.close()
    raise
