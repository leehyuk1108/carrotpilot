"""jetlinkd's side of the sleeping Jetson: ask it, leave the USB, and be back on it at once when it is needed.

The Jetson says whether it can sleep (tools/jetlink/jetson_v3/nap.py, sent along with the question). Then this side has the last
word, with the ignition looked up at that moment. After that word jetlinkd always takes the comma off the USB, even if it is needed
again by then, so that the Jetson never waits for a cable that is pulled later. The comma's return is the signal that wakes it.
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
NOT_READY, LOADING = 600., 2000.  # s to wait for a model link that does not get ready, and for one that may be building a model (900 s)
GONE = .3  # s without a Jetson on the cable, which a sleeping one still is. Another one may follow.
SHORT = 120.  # s: a longer nap without any sleep is worth telling
AGAIN_ON = (8., 20., 30., 60.)  # s after which the comma goes off and on the USB once more, the last one over and over. Usually it takes 3.2.
FAILED = 60.


def ask(decide):
  """The Jetson's answer, or decide(answer) if it can sleep: None to let it, else why not."""
  from tools.jetlink import v3_usb  # noqa: TID251 - top-level JetLink tools
  _, command = v3_usb.connect(v3_usb.management.STATE)
  remote = 'sudo -n /usr/bin/python3 -IBc ' + shlex.join([PROGRAM.read_text(), 'ask'])
  with subprocess.Popen([*command, remote], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True) as process:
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
        return {'ok': True}  # It may have heard it.
    finally:
      limit.cancel()
      process.kill()


def updating():
  from tools.jetlink import jetson_release  # noqa: TID251 - top-level JetLink tools
  return jetson_release.running()


class Nap:
  """asleep: the comma has to stay off the USB. A thread, because the unlocking of the car must not wait for the link's work."""

  def __init__(self, state, ask=ask, policy=None, minutes=None, clock=time.monotonic, off=jetson_models.ignition_off, updating=updating):
    self.state, self.ask, self.clock, self.off, self.updating = state, ask, clock, off, updating
    self.policy = policy or jetson_nap.Policy(clock)
    self.minutes = minutes or self.setting
    self.asleep, self.left, self.why, self.since, self.next_ask, self.idle_since = False, False, None, None, 0., None
    self.length = 0.  # s of the last nap
    self.read_at, self.value = None, 0

  def setting(self):
    if self.read_at is None or self.clock() - self.read_at > 2:
      self.read_at, self.value = self.clock(), jetson_nap.setting()
    return self.value

  def step(self):
    minutes = self.minutes()
    if minutes <= 0:
      self.why = None
    awake, now = self.policy.awake(minutes), self.clock()
    if awake:
      if self.asleep and self.left:
        self.over()
      self.idle_since = None
      return
    if self.asleep or now < self.next_ask or self.why in NEVER:
      return
    self.idle_since = self.idle_since or now
    state = self.state()
    if state != 'ready' and now - self.idle_since < (LOADING if state == 'loading' else NOT_READY):
      return
    self.next_ask = now + AGAIN
    try:
      answer = self.ask(self.decide)
    except (OSError, ValueError, AttributeError, RuntimeError, subprocess.SubprocessError) as error:
      answer = {'why': 'login', 'error': f'{type(error).__name__}: {error}'[:200]}
    if answer.get('ok') is True:
      self.why, self.since, self.left, self.asleep = None, self.clock(), False, True
    else:
      self.why = str(answer.get('why') or 'error')
      if self.why == 'needed':
        self.why = None
    cloudlog.event('jetson nap', answer=answer)

  def decide(self, answer):
    """The Jetson could sleep. The last word, and why not."""
    last = answer.get('last') or {}
    if self.length > SHORT and last.get('error') and not last.get('sleeps'):
      return 'stuck'
    if self.updating():
      return 'update'
    return 'needed' if self.policy.awake(self.minutes()) or self.off() is not True else None

  def over(self):
    self.length = self.clock() - self.since
    cloudlog.event('jetson nap over', minutes=round(self.length / 60, 1))
    self.asleep = False

  def gone(self):
    """Its cable was pulled, or its power. The next Jetson is met like any other."""
    self.asleep, self.idle_since, self.length = False, None, 0.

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
  began, failed = clock(), False
  owner.bind(udc)
  link = cable(owner)
  try:
    link.start()
    for number in itertools.count():
      end = clock() + AGAIN_ON[min(number, len(AGAIN_ON) - 1)]
      while clock() < end:
        if owner._configured():
          return link, clock() - began
        if not attached():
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
