"""jetlinkd's side of the sleeping Jetson: ask it, leave the USB, and be back on it at once when it is needed.

The Jetson decides whether it can sleep (tools/jetlink/jetson_v3/nap.py, sent along with the question). jetlinkd then takes the
comma off the USB and prepares everything for its return, because that is the signal that wakes the Jetson.
"""
import json
from pathlib import Path
import shlex
import subprocess
import threading
import time

from openpilot.common import jetson_nap
from openpilot.common.swaglog import cloudlog

PROGRAM = Path(__file__).resolve().parents[4] / 'tools/jetlink/jetson_v3/nap.py'
AGAIN, NEVER = 30., ('platform', 'firmware')  # A no is for now, except for these.
NOT_READY = 600.  # s to wait for a model link that does not get ready
GONE = 3.  # s without a Jetson on the cable, which a sleeping one still is
CONNECTED = 8.  # s after which the comma goes off and on the USB once more. Usually it takes 3.2.
FAILED = 60.


def ask():
  from tools.jetlink import v3_usb  # noqa: TID251 - top-level JetLink tools
  _, command = v3_usb.connect(v3_usb.management.STATE)
  remote = 'sudo -n /usr/bin/python3 -IBc ' + shlex.join([PROGRAM.read_text(), 'ask'])
  done = subprocess.run([*command, remote], stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=30)
  answer = json.loads((done.stdout.splitlines() or [''])[-1])
  return answer if isinstance(answer, dict) else {}


class Nap:
  """asleep: the comma has to stay off the USB. A thread, because the unlocking of the car must not wait for the link's work."""

  def __init__(self, ready, ask=ask, policy=None, minutes=None, clock=time.monotonic):
    self.ready, self.ask, self.clock = ready, ask, clock
    self.policy = policy or jetson_nap.Policy(clock)
    self.minutes = minutes or self.setting
    self.asleep, self.why, self.since, self.next_ask, self.idle_since = False, None, None, 0., None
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
      if self.asleep:
        cloudlog.event('jetson nap over', minutes=round((now - self.since) / 60, 1))
      self.asleep, self.idle_since = False, None
      return
    if self.asleep or now < self.next_ask or self.why in ('failed', *NEVER):
      return
    self.idle_since = self.idle_since or now
    if not self.ready() and now - self.idle_since < NOT_READY:
      return
    self.next_ask = now + AGAIN
    try:
      answer = self.ask()
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
      answer = {'why': 'login', 'error': f'{type(error).__name__}: {error}'[:200]}
    if answer.get('ok') is True:
      if self.policy.awake(self.minutes()):  # Meanwhile. The Jetson gives up by itself when the comma stays.
        return
      self.why, self.since, self.asleep = None, self.clock(), True
    else:
      self.why = str(answer.get('why') or 'error')
    cloudlog.event('jetson nap', answer=answer)

  def gone(self):
    """Its cable was pulled, or its power. The next Jetson is met like any other."""
    self.asleep, self.idle_since = False, None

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


def come_back(nap, owner, cable, udc, attached, wait=time.sleep, clock=time.monotonic):
  """Onto the bus. owner has its descriptors written already. Returns the seconds until the Jetson had the comma, or None."""
  def configured(limit):
    while clock() - began < limit:
      if owner._configured():
        return True
      if not attached():
        break
      wait(.02)
    return False

  began = clock()
  owner.bind(udc)
  link = cable(owner)
  try:
    link.start()
    if not configured(CONNECTED):
      cloudlog.warning('The Jetson did not take the comma after its nap: once more')
      link.close()
      owner.rebind()
      link = cable(owner)
      link.start()
      if not configured(FAILED):
        if attached():
          nap.failed()
        return link, None
  except BaseException:
    link.close()
    raise
  return link, clock() - began
