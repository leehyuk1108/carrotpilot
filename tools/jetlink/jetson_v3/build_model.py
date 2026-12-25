"""Build a driving model's engine on the Jetson next to the running server, so that the present model goes on driving.

The comma sends this program along with every call (openpilot/selfdrive/modeld/jetlink/builder.py), so a Jetson needs no update
for it. Measured on an Orin NX 8 GB, 2026-12-26: 31 s with a filled timing cache (about 5 min without), at most 3.9 GB of memory,
and a model running at 20 Hz beside it did not slow down (p99 39.2 ms, 39.6 ms alone). The server never gives back what a build
inside of it took. A second one there ran out of memory and took the server down.

The server's own program says that two of them must not build into the same cache. So this one has a cache of its own on the same
disk, and only a finished engine is moved over.
"""
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import select
import shutil
import signal
import subprocess
import sys
import time

SERVER, UNIT = 'jetlink-server.service', 'hl-model-build.service'
BINARY = '/opt/jetlink/current/bin/jetlink-server'
CACHE = Path('/mnt/data/jetlink')
WORK = CACHE.with_name('jetlink-build')
RESTARTED = Path('/run/hl-model-build.restarted')
MEMORY = 4200  # MB
LONGEST = 1200  # s
SILENT = 5  # s without a sign from the comma, which gives one every second. sshd notices a pulled cable only after a minute.
PROGRESS = re.compile(r'main: (patch|parse|build|load) +([0-9.]+)%')


def available():
  return next(int(line.split()[1]) // 1024 for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith('MemAvailable:'))


def active():
  return subprocess.run(['systemctl', 'is-active', '--quiet', UNIT]).returncode == 0


def engine(folder, sha):
  """The plan and its description, once both are there. The name also carries the TensorRT version and the chip."""
  for note in (folder / 'engines').glob(sha[:16] + '.trt*.json'):
    if note.with_suffix('.plan').is_file():
      return note.with_suffix('.plan'), note
  return None


class Failed(Exception):
  """stage: what the web page shows"""

  def __init__(self, stage, detail=''):
    super().__init__(detail or stage)
    self.stage = stage


class Comma:
  """The other end of the input. It says something twice a second: RESTART while the model server may be started anew for this
  build, else anything else."""
  RESTART = b'r'

  def __init__(self, stream=None):
    self.stream, self.heard = stream or sys.stdin.buffer, time.monotonic()

  def _read(self, limit):
    if not select.select([self.stream], [], [], limit)[0]:
      return b''
    if not (said := os.read(self.stream.fileno(), 4096)):
      raise Failed('build', 'interrupted')
    self.heard = time.monotonic()
    return said[-1:]

  def listen(self, seconds):
    end = time.monotonic() + seconds
    while (left := end - time.monotonic()) > 0:
      self._read(left)
    if time.monotonic() - self.heard > SILENT:
      raise Failed('build', 'the comma is gone')

  def now(self):
    """What it says at this moment. Whatever came in during a longer step does not show that it is still there."""
    while self._read(0):
      pass
    if not (said := self._read(SILENT)):
      raise Failed('build', 'the comma is gone')
    return said


def receive(sha, size, stream=None):
  """The file comes in through stdin and counts only when its checksum is right."""
  target = WORK / 'models' / (sha + '.onnx')
  shutil.rmtree(target.parent, ignore_errors=True)  # One at a time. Another one here was given up.
  target.parent.mkdir(parents=True)
  if shutil.disk_usage(WORK).free < 3 * size + (2 << 30):
    raise Failed('disk')
  part, value, left = target.with_suffix('.part'), hashlib.sha256(), size
  with part.open('wb') as out:
    while left and (block := (stream or sys.stdin.buffer).read(min(left, 1 << 20))):
      out.write(block)
      value.update(block)
      left -= len(block)
    out.flush()
    os.fsync(out.fileno())
  if left or value.hexdigest() != sha:
    part.unlink()
    raise Failed('upload', 'damaged on the way')
  part.rename(target)
  return {}


def start(sha, comma):
  model = WORK / 'models' / (sha + '.onnx')
  if not model.is_file():
    raise Failed('upload', 'no model file')
  stop()
  if available() < MEMORY:
    # The comma sees the server go, and comes back to this point once it is connected again. Only once in ten minutes.
    if comma.now() != comma.RESTART:
      raise Failed('later', f'{available()} MB')  # The present model may be at work, and nobody waits for the new one.
    if not RESTARTED.exists() or time.time() - RESTARTED.stat().st_mtime > 600:  # noqa: TID251 - the clock of file times
      RESTARTED.touch()
      subprocess.run(['systemctl', 'restart', SERVER], check=True, timeout=60)
      comma.listen(10)  # It loads the present model again.
    if available() < MEMORY:
      raise Failed('memory', f'{available()} MB')
  shutil.rmtree(WORK / 'engines', ignore_errors=True)
  (WORK / 'engines').mkdir()
  for timing in (CACHE / 'engines').glob('timing*.cache'):
    shutil.copy(timing, WORK / 'engines')
  subprocess.run(['systemctl', 'reset-failed', UNIT], capture_output=True, timeout=30)
  comma.now()
  properties = {'Nice': 19, 'IOSchedulingClass': 'idle', 'OOMScoreAdjust': 1000, 'LimitCORE': 1, 'RuntimeMaxSec': LONGEST,
                'StandardOutput': f'truncate:{WORK}/log', 'StandardError': f'append:{WORK}/log'}
  subprocess.run(['systemd-run', '--quiet', '--unit', UNIT, *(f'--property={k}={v}' for k, v in properties.items()),
                  BINARY, 'build', str(model), '--backend', 'trt', '--cache', str(WORK)], check=True, timeout=30)
  return {}


def log():
  try:
    return (WORK / 'log').read_text(errors='replace')
  except OSError:
    return ''


def watch(comma, say=lambda value: print(json.dumps(value), flush=True)):
  """One line a second until the build ends. The comma ends it by hanging up, for example to drive off, or by falling silent."""
  while active():
    found = PROGRESS.findall(log())
    say({'stage': found[-1][0], 'fraction': min(1., float(found[-1][1]) / 100)} if found else {'stage': 'parse', 'fraction': None})
    comma.listen(1)


def finish(sha):
  """Into the server's cache, the description last: without it the server does not take a plan for an engine."""
  built = None if active() else engine(WORK, sha)
  if built is None:
    raise Failed('build', ' / '.join(line[-120:] for line in log().splitlines() if 'ERROR' in line)[-300:])
  for path in (*(WORK / 'engines').glob('timing*.cache'), *built):
    with path.open('rb') as f:
      os.fsync(f.fileno())
    os.replace(path, CACHE / 'engines' / path.name)
  (WORK / 'models' / (sha + '.onnx')).replace(CACHE / 'models' / (sha[:16] + '.onnx'))
  shutil.rmtree(WORK, ignore_errors=True)
  return {}


def build(sha):
  """In one go: nothing here may build without somebody on the comma's side who can stop it."""
  for number in (signal.SIGTERM, signal.SIGHUP):
    signal.signal(number, signal.default_int_handler)
  comma = Comma()
  try:
    start(sha, comma)
    watch(comma)
    return finish(sha)
  except BaseException:
    stop()
    raise


def stop():
  subprocess.run(['systemctl', 'stop', UNIT], capture_output=True, timeout=60)


def main(action, *args):
  sha = args[0]
  if not re.fullmatch('[0-9a-f]{64}', sha):
    raise ValueError('Expected a model hash')
  if action == 'here':  # It was sent, and the build was interrupted.
    return {'here': (WORK / 'models' / (sha + '.onnx')).is_file()}
  WORK.mkdir(exist_ok=True)
  with (CACHE.parent / '.jetlink-build.lock').open('a') as lock:
    for _ in range(20):  # One that was interrupted notices it when its input closes.
      with contextlib.suppress(BlockingIOError):
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        break
      time.sleep(.5)
    else:
      raise Failed('build', 'another one is at work')
    return {'receive': receive, 'build': build}[action](sha, *map(int, args[1:]))


if __name__ == '__main__':
  try:
    print(json.dumps({'ok': True, **main(*sys.argv[1:])}), flush=True)
  except Exception as error:
    print(json.dumps({'ok': False, 'stage': getattr(error, 'stage', 'build'), 'error': f'{type(error).__name__}: {error}'[:400]}), flush=True)
