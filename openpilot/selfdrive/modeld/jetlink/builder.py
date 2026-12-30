"""Make Jetson models ready ahead of time: download them, also in a drive, and in park have the Jetson build them beside the model
that drives. Changing to one that is ready takes seconds.

The manager runs this for as long as there is something to do (jetson_models.builder_wanted). The driver's choice comes first, then
the models that were asked for ahead of time. jetlinkd changes to the choice once the Jetson has it (orin.needs_switch). A Jetson
that this comma cannot log in to builds the choice the old way, inside of its model server (stage "server").
Last come the engines that the Jetson has, but that cannot forget a lane change (jetson_models.renewals).
"""
import contextlib
import json
import os
from pathlib import Path
import select
import shlex
import shutil
import signal
import subprocess
import threading
import time

from openpilot.common import jetlink_status, jetson_models as choices
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.jetlink import orin_download
from tools.jetlink import v3_usb  # noqa: TID251 - top-level JetLink tools
from tools.jetlink.image_download import DRIVING_RATE, driving, low_priority  # noqa: TID251
from tools.jetlink.image_store import SPARE, SPARE_PERCENT  # noqa: TID251
from tools.jetlink.jetson_disk import network  # noqa: TID251

PROGRAM = Path(v3_usb.__file__).with_name('jetson_v3') / 'build_model.py'
USB_RATE = 50e6  # Bytes per second. The model that drives and the display's data use the same cable.
TRIES = 3


class Stopped(RuntimeError):  # orin_download passes these on
  """Something else comes first now, or the car left P."""


class Failed(Exception):
  """Trying again right away would not help. stage: what the web page shows."""

  def __init__(self, stage, detail=''):
    super().__init__(f'{stage}: {detail}')
    self.stage = stage


class NoLogin(Exception):
  """No SSH to the Jetson, or no right to do this there."""


class Jetson:
  """build_model.py on the Jetson, sent along with every call."""

  def __init__(self, check, connect=v3_usb.connect):
    self.check = check
    try:
      _, self.command = connect(v3_usb.management.STATE)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
      raise NoLogin(str(error)[:200]) from None

  def start(self, *args):
    remote = 'sudo -n /usr/bin/python3 -IBc ' + shlex.join([PROGRAM.read_text(), *map(str, args)])
    return subprocess.Popen([*self.command, remote], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)

  def call(self, *args, data=(), said=lambda value: None, sign=lambda: b'.', timeout=60):
    """Ends the program there when it is interrupted: that sees its input close. sign: what it hears twice a second."""
    process = self.start(*args)
    try:
      with contextlib.suppress(BrokenPipeError):  # It ended early, and its answer says why.
        for block in data:
          self.check()
          process.stdin.write(block)
        process.stdin.flush()
      end, text = time.monotonic() + timeout, b''
      while time.monotonic() < end:
        self.check()
        with contextlib.suppress(BrokenPipeError):
          process.stdin.write(sign())
          process.stdin.flush()
        if not select.select([process.stdout], [], [], .5)[0]:
          continue
        if not (block := os.read(process.stdout.fileno(), 1 << 16)):
          break
        *lines, text = (text + block).split(b'\n')
        for value in map(json.loads, lines):
          if 'ok' not in value:
            said(value)
          elif value['ok']:
            return value
          else:
            raise Failed(str(value.get('stage')), value.get('error'))
      raise NoLogin('no answer')
    except (OSError, ValueError) as error:
      raise NoLogin(f'{type(error).__name__}: {error}'[:200]) from None
    finally:
      for stream in (process.stdin, process.stdout):
        with contextlib.suppress(OSError):
          stream.close()
      process.kill()
      process.wait()


class Builder:
  def __init__(self, jetson=Jetson, clock=time.monotonic, sleep=time.sleep, network=network, driving=driving):
    self.jetson, self.clock, self.sleep, self.network, self.driving = jetson, clock, sleep, network, driving
    self.job, self.shown, self.looked, self.due, self.tries = (None, None), None, 0., 0., {}
    self.later = {}  # Until when others of the list go first

  # ---- What the web page shows and jetlinkd reads

  def say(self, stage, fraction=None):
    sha, request = self.job
    self.shown = {'sha': sha, 'request': request and request['id'], 'stage': stage, 'fraction': fraction}
    self.publish()

  def publish(self):
    shown = self.shown
    if shown:
      temporary = choices.WORK.with_suffix(f'.{os.getpid()}.{threading.get_ident()}')
      with contextlib.suppress(OSError):
        temporary.write_text(json.dumps({**shown, 'updated': time.monotonic()}))
        temporary.replace(choices.WORK)

  def heartbeat(self):
    while True:
      time.sleep(1)
      self.publish()

  # ---- Whether to go on

  def check(self):
    if self.looked < 0 or self.clock() - self.looked >= .5:
      self.looked = self.clock()
      jobs, first = choices.jobs(), choices.next_job()
      if jobs and jobs[0][0] == self.job[0]:
        if self.job != jobs[0]:  # Chosen while it was being made ready, or no more. jetlinkd waits only for the choice.
          self.job = jobs[0]
          self.shown = self.shown and {**self.shown, 'request': self.job[1] and self.job[1]['id']}
          self.publish()
      elif self.job not in jobs or first[1]:  # The choice comes first as soon as something can be done for it.
        raise Stopped

  def sign(self):
    """Whether the Jetson may start its model server anew: only for the choice, or while no model can be at work. Looked up anew each
    time, because the Jetson acts on it at once."""
    self.looked = -1.
    self.check()
    return b'r' if self.job[1] or choices.ignition_off() else b'.'

  def near(self):
    return choices.connected() and choices.parked()

  def check_near(self):
    if not self.near():
      raise Stopped
    self.check()

  def wait(self, stage, seconds):
    """Shorter when the driver chooses the model now."""
    self.say(stage)
    end, job = self.clock() + seconds, self.job
    while self.clock() < end and self.job == job:
      self.check()
      self.sleep(.5)

  def pace(self, size, rate):
    now = self.clock()
    self.due = max(self.due, now - 1) + size / rate
    if self.due > now:
      self.sleep(self.due - now)

  # ---- The work

  def download(self, row):
    if (choices.FILES / (row['sha'] + '.onnx')).is_file():
      self.say('verify')
    else:
      while self.network() == 'none':
        self.wait('offline', 10)
    before = 0.

    def report(stage, fraction):
      nonlocal before
      fraction = fraction or 0.
      if stage == 'download' and self.driving():
        self.pace(max(0., fraction - before) * row['size'], DRIVING_RATE)
      before = fraction
      self.say(stage, fraction)

    with choices.download_lock(self.check):  # This also removes what an interrupted download left.
      space = shutil.disk_usage(choices.FILES)
      if not (choices.FILES / (row['sha'] + '.onnx')).is_file() and space.free - row['size'] < max(SPARE, space.total * SPARE_PERCENT // 100):
        raise Failed('space')
      return orin_download.model_file(row, self.check, report, mirror=orin_download.mirror_url(), cache=choices.FILES)

  def blocks(self, path, size):
    done = 0
    with path.open('rb') as f:
      while block := f.read(1 << 20):
        yield block
        done += len(block)
        self.pace(len(block), USB_RATE)
        self.say('upload', done / size)

  def build(self, row, path):
    sha = row['sha']
    self.say('upload', 0.)
    jetson = self.jetson(self.check_near)
    if not jetson.call('here', sha)['here']:
      jetson.call('receive', sha, row['size'], data=self.blocks(path, row['size']))
    self.say('parse')
    # When its memory is short the model server has to start anew.
    jetson.call('build', sha, said=lambda value: self.say(value['stage'], value['fraction']), timeout=1500, sign=self.sign)

  def renewing(self):
    return self.job[1] is None and self.job[0] in choices.held()

  def renew(self):
    """The Jetson still has the model file, and nobody pays for downloading it again if not."""
    sha = self.job[0]

    def said(value):
      if value['stage'] == 'restart':
        choices.set_renewal(sha, 'built')  # jetlinkd looks whether it can forget now.
      self.say('load' if value['stage'] == 'restart' else value['stage'], value['fraction'])
    self.say('parse')
    self.jetson(self.check_near).call('renew', sha, said=said, timeout=1500, sign=self.sign)

  def make(self):
    sha = self.job[0]
    row = choices.MODELS[sha]
    self.say('check')
    if self.renewing():
      return self.renew()
    path = self.download(row)
    if not self.near():
      return
    self.build(row, path)
    choices.set_held([sha], more=True)
    choices.set_ahead(sha, None)
    if self.job[1] is None:
      if sha not in {(choices.read(slot) or {}).get('sha') for slot in ('requested', 'approved')}:
        path.unlink(missing_ok=True)  # The Jetson keeps its own copy.

  def failed(self, stage, error):
    sha, request = self.job
    cloudlog.warning('Jetson model %s: %s', sha[:16], error)
    if self.renewing():
      choices.set_renewal(sha, 'failed')
    elif request is None:
      choices.set_ahead(sha, stage)
    elif choices.read('requested') == request:
      choices.save('failed', {**request, 'stage': stage})
      if sha in choices.ahead():
        choices.set_ahead(sha, stage)  # It was on the list as well, and would be tried again from there.

  def again(self, stage, error, pause, last):
    """A few times. Each download can cost its full size in mobile data."""
    self.tries[self.job[0]] = count = self.tries.get(self.job[0], 0) + 1
    cloudlog.warning('Jetson model %s, try %d: %s', self.job[0][:16], count, error)
    if count < TRIES:
      return self.wait('pause', pause * count)
    self.tries.pop(self.job[0])
    last(stage, error)

  def leave(self, stage='', error=''):
    """The model server builds the choice, as it always did. One of the list waits until it is chosen."""
    while self.near():
      self.wait('server' if self.job[1] else 'login', 1)

  def jetlinkd_prepares(self):
    """It gave up on waiting for this program, or it loads the present model."""
    link = jetlink_status._snapshot()[2]
    return link.get('state') == 'loading' and (link.get('preparation') or {}).get('stage') not in (None, 'waiting')

  def step(self):
    self.later = {sha: until for sha, until in self.later.items() if until > self.clock()}
    self.job = choices.next_job(self.later)
    if postponed := self.job[0] is None:
      self.job = choices.next_job()
    if self.job[0] is None:
      self.shown = None
      return
    try:
      if postponed:
        self.wait('later', 5)
      elif self.jetlinkd_prepares():
        self.wait('check', 2)
      else:
        self.make()
        self.tries.pop(self.job[0], None)
    except Stopped:
      pass
    except NoLogin as error:
      with contextlib.suppress(Stopped):
        self.again('login', error, 5, self.failed if self.renewing() else self.leave)
    except Failed as error:
      if error.stage == 'later':
        self.later[self.job[0]] = self.clock() + 60
      elif error.stage == 'memory' and self.renewing():
        # N16 on 2026-12-30: short of 65 MB beside the other programs, and 49 minutes later it went through
        with contextlib.suppress(Stopped):
          self.again('memory', error, 60, self.failed)
      else:
        self.failed(error.stage, error)
    except (OSError, RuntimeError) as error:  # The download
      with contextlib.suppress(Stopped):
        self.again('download', error, 60, self.failed)


def main():
  low_priority()
  signal.signal(signal.SIGTERM, signal.default_int_handler)
  builder = Builder()
  threading.Thread(target=builder.heartbeat, daemon=True).start()
  while True:
    try:
      builder.step()
    except Exception:
      cloudlog.exception('Jetson model builder')
      time.sleep(30)
    time.sleep(1)


if __name__ == '__main__':
  main()
