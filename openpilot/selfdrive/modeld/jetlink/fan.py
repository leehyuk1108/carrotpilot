"""jetlinkd's side of the Jetson's fan: tell it the percentage from the web page (JetsonFan, 100 is NVIDIA's own speed).

The Jetson keeps it until it starts anew (tools/jetlink/jetson_v3/fan.py, sent along), so it is told each time that it comes onto the
cable. A comma that never had anything but 100 does not even log in for it.
"""
import json
from pathlib import Path
import shlex
import subprocess
import threading
import time

from openpilot.common.swaglog import cloudlog

PARAM, STOCK, LOW, HIGH = 'JetsonFan', 100, 30, 300
PROGRAM = Path(__file__).resolve().parents[4] / 'tools/jetlink/jetson_v3/fan.py'
TOLD = Path('/data/carrot/state/jetson_fan')  # There may be a Jetson, or another one, with something else than 100. It stays.
FINAL = ('percent', 'service', 'table', 'refused')  # A no with NVIDIA's speed. It is one until the next Jetson, too.
LOOK = 2.  # s. A value that is still being changed is not sent.
AGAIN = 30.  # s after a login that failed
PATIENCE = 60.  # s that it waits for the driving model, which goes first


def setting():
  try:
    from openpilot.common.params import Params
    value = Params().get_int(PARAM)
  except Exception:  # Unknown until the comma has restarted after the update that brought it
    return STOCK
  return min(max(value, LOW), HIGH) if value > 0 else STOCK


def send(percent):
  from tools.jetlink import v3_usb  # noqa: TID251 - top-level JetLink tools
  _, login = v3_usb.connect(v3_usb.management.STATE)
  command = [*login, 'sudo -n /usr/bin/python3 -IBc ' + shlex.join([PROGRAM.read_text(), str(percent)])]
  return json.loads(subprocess.run(command, stdin=subprocess.DEVNULL, capture_output=True, timeout=60, check=True, text=True).stdout)


class Fan:
  def __init__(self, state, attached, asleep=lambda: False, send=send, percent=setting, told=TOLD, clock=time.monotonic):
    self.state, self.attached, self.asleep, self.send, self.percent, self.told, self.clock = state, attached, asleep, send, percent, told, clock
    self.done = self.seen = self.since = None  # what this Jetson has; the last look at the setting; since when it is on the cable
    self.next, self.failing = 0., False

  def step(self):
    percent, now = self.percent(), self.clock()
    steady, self.seen = percent == self.seen, percent
    if not self.attached():
      self.done, self.since, self.next = None, None, 0.
      return
    self.since = now if self.since is None else self.since
    if percent == self.done or not steady or self.asleep() or now < self.next or self.state() != 'ready' and now - self.since < PATIENCE:
      return
    if percent == STOCK and not self.told.exists():
      self.done = percent
      return
    try:
      if percent != STOCK:
        self.told.parent.mkdir(parents=True, exist_ok=True)
        self.told.touch()
      self.done = None  # Until it answers nobody knows what it has.
      answer = self.send(percent)
      if answer.get('ok') is not True and answer.get('why') not in FINAL:
        raise RuntimeError(answer.get('why'))
    except (OSError, ValueError, AttributeError, RuntimeError, subprocess.SubprocessError) as error:
      if not self.failing:
        cloudlog.error(f'The fan of the Jetson was not set: {type(error).__name__}')
      self.next, self.failing = self.clock() + AGAIN, True
      return
    self.done, self.failing = percent, False
    cloudlog.event('jetson fan', percent=percent, answer=answer)

  def run(self):
    pause = threading.Event()
    while not pause.wait(LOOK):
      try:
        self.step()
      except Exception:
        cloudlog.exception('jetson fan')
        pause.wait(AGAIN)

  def start(self):
    threading.Thread(target=self.run, name='jetson-fan', daemon=True).start()
    return self
