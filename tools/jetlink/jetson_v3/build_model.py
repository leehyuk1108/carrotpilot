"""Build a driving model's engine on the Jetson next to the running server, so that the present model goes on driving.

The comma sends this program along with every call (openpilot/selfdrive/modeld/jetlink/builder.py), so a Jetson needs no update
for it. Measured on an Orin NX 8 GB, 2026-12-26: 31 s with a filled timing cache (about 5 min without), at most 3.9 GB of memory,
and a model running at 20 Hz beside it did not slow down (p99 39.2 ms, 39.6 ms alone). The server never gives back what a build
inside of it took. A second one there ran out of memory and took the server down.

The engine is built from a copy of the model that can also forget a lane change (forgetful): the server has no such command, and a
model that was asked for one goes on with it. The server knows this engine by the name of the original.

The server's own program says that two of them must not build into the same cache. So this one has a cache of its own on the same
disk, and only a finished engine is moved over.
"""
import contextlib
import fcntl
import hashlib
import json
import mmap
import os
from pathlib import Path
import re
import select
import shutil
import signal
import struct
import subprocess
import sys
import time

SERVER, UNIT = 'jetlink-server.service', 'hl-model-build.service'
BINARY = '/opt/jetlink/current/bin/jetlink-server'
CACHE = Path('/mnt/data/jetlink')
WORK = CACHE.with_name('jetlink-build')
RESTARTED = Path('/run/hl-model-build.restarted')
COPY = 'forgetful.onnx'  # what the engine is built from
MEMORY = 4200  # MB
DROP = Path('/proc/sys/vm/drop_caches')
LONGEST = 1200  # s
SILENT = 5  # s without a sign from the comma, which gives one every second. sshd notices a pulled cable only after a minute.
PROGRESS = re.compile(r'main: (patch|parse|build|load) +([0-9.]+)%')


def available():
  return next(int(line.split()[1]) // 1024 for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith('MemAvailable:'))


def active():
  return subprocess.run(['systemctl', 'is-active', '--quiet', UNIT]).returncode == 0


def engine(folder, sha='*'):
  """The plan and its description, once both are there. The name also carries the TensorRT version and the chip: the latest counts."""
  there = [note for note in (folder / 'engines').glob(sha[:16] + '.trt*.json') if note.with_suffix('.plan').is_file()]
  note = max(there, key=lambda path: path.stat().st_mtime_ns, default=None)
  return note and (note.with_suffix('.plan'), note)


def varint(b, i):
  value = shift = 0
  while True:
    value |= (b[i] & 127) << shift
    i += 1
    if b[i - 1] < 128:
      return value, i
    shift += 7


def fields(b, i, end):
  """Of a protobuf message: the number, where the field and its content begin, where both end (a number: its value instead)."""
  while i < end:
    at = i
    tag, i = varint(b, i)
    if tag & 7 == 0:
      value, i = varint(b, i)
      yield tag >> 3, at, value, i
    elif tag & 7 in (1, 2, 5):
      size, i = varint(b, i) if tag & 7 == 2 else ({1: 8, 5: 4}[tag & 7], i)
      if i + size > end:
        raise ValueError('Not a model file')
      yield tag >> 3, at, i, i + size
      i += size
    else:
      raise ValueError('Not a model file')


def number(value):
  out = bytearray()
  while value > 127:
    out.append(value & 127 | 128)
    value >>= 7
  return bytes([*out, value])


def field(at, content):
  content = content.encode() if isinstance(content, str) else content
  return number(at << 3) + number(content) if isinstance(content, int) else number(at << 3 | 2) + number(len(content)) + content


def node(kind, takes, gives):
  return field(1, b''.join(field(1, name) for name in takes) + field(2, gives) + field(3, gives) + field(4, kind))


def tensor(name, shape, values, kind):
  """kind: 1 float32, 7 int64, 10 float16"""
  raw = struct.pack(f'<{len(values)}' + {1: 'f', 7: 'q', 10: 'e'}[kind], *values)
  return field(5, b''.join(field(1, size) for size in shape) + field(2, kind) + field(8, name) + field(9, raw))


def inputs(b, graph):
  """Name: (type, shape) of the graph's inputs"""
  found = {}
  for at, _, start, end in fields(b, *graph):
    if at != 11:
      continue
    parts = {n: (x, y) for n, _, x, y in fields(b, start, end)}
    kind, shape = next((x, y) for n, _, x, y in fields(b, *parts[2]) if n == 1), []
    parts = {n: (b[x:y].decode() if n == 1 else (x, y)) for n, (x, y) in parts.items() if n <= 2}
    for n, _, x, y in fields(b, *kind):
      if n == 1:
        elem = x
      elif n == 2:
        shape = [next((v for m, _, v, _ in fields(b, u, w) if m == 1), 0) for _, _, u, w in fields(b, x, y)]
    found[parts[1]] = elem, shape
  return found


def forgetting(found):
  """What takes the place of which input, and the nodes and numbers for it. The comma never sets the first of the eight desires, so a
  1 there says: forget the others from before this frame. From then on the model gives what it would have given if it had never been
  asked, bit for bit (measured with 7 small and 2 big models, 2026-12-30)."""
  if 'state_desire_q' in found:  # The model keeps the history, and hands it back with every frame.
    kind, shape = found['desire']
    if shape != [8] or found['state_desire_q'][0] != kind or found['state_desire_q'][1][-1] != 8:
      raise ValueError('Unknown inputs')
    return {'desire': 'hl_desire', 'state_desire_q': 'hl_state'}, b''.join((
      node('Slice', ['desire', 'hl_0', 'hl_1'], 'hl_said'), node('Sub', ['hl_one', 'hl_said'], 'hl_keep'),
      node('Mul', ['state_desire_q', 'hl_keep'], 'hl_state'), node('Mul', ['desire', 'hl_others'], 'hl_desire'))), b''.join((
        tensor('hl_0', [1], [0], 7), tensor('hl_1', [1], [1], 7), tensor('hl_one', [1], [1], kind), tensor('hl_others', [8], [0] + [1] * 7, kind)))
  # The server keeps it, and gives the steps of the last five seconds, the latest one last. The 1 stays among them as long as what it is
  # about: at each step counts whether one came then or later.
  kind, shape = found['desire_pulse']
  if len(shape) != 3 or shape[0] != 1 or shape[2] != 8:
    raise ValueError('Unknown inputs')
  steps = shape[1]
  return {'desire_pulse': 'hl_desire'}, b''.join((
    node('Slice', ['desire_pulse', 'hl_0', 'hl_1', 'hl_2'], 'hl_said'), node('MatMul', ['hl_later', 'hl_said'], 'hl_count'),
    node('Min', ['hl_count', 'hl_one'], 'hl_gone'), node('Sub', ['hl_one', 'hl_gone'], 'hl_keep'),
    node('Mul', ['desire_pulse', 'hl_keep'], 'hl_kept'), node('Mul', ['hl_kept', 'hl_others'], 'hl_desire'))), b''.join((
      tensor('hl_0', [1], [0], 7), tensor('hl_1', [1], [1], 7), tensor('hl_2', [1], [2], 7), tensor('hl_one', [1], [1], kind),
      tensor('hl_later', [1, steps, steps], [int(b >= a) for a in range(steps) for b in range(steps)], kind),
      tensor('hl_others', [8], [0] + [1] * 7, kind)))


def forgetful(source, target):
  """A copy of the model with that at its front. Without a library for such files, as neither the Jetson nor the comma has one."""
  with source.open('rb') as f, mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ) as b:
    top = list(fields(b, 0, len(b)))
    graph, = ((at, start, end) for n, at, start, end in top if n == 7)
    instead, nodes, numbers = forgetting(inputs(b, graph[1:]))
    parts, changed, first = [], set(), True
    for n, at, start, end in fields(b, *graph[1:]):
      if n != 1:
        parts.append((at, end))
        continue
      if first:
        parts.append(nodes)
        first = False
      takes = [b[x:y].decode() for m, _, x, y in fields(b, start, end) if m == 1]
      if instead.keys() & set(takes):
        changed |= instead.keys() & set(takes)
        rest = b''.join(b[a:z] for m, a, _, z in fields(b, start, end) if m != 1)
        parts.append(field(1, b''.join(field(1, instead.get(name, name)) for name in takes) + rest))
      else:
        parts.append((at, end))
    if changed != instead.keys():
      raise ValueError('Unknown inputs')
    parts.append(numbers)
    size = sum(len(p) if isinstance(p, bytes) else p[1] - p[0] for p in parts)
    with target.open('wb') as out:
      for part in ((0, graph[0]), number(7 << 3 | 2) + number(size), *parts, (graph[2], len(b))):
        if isinstance(part, bytes):
          out.write(part)
        else:
          for i in range(part[0], part[1], 1 << 24):
            out.write(b[i:min(i + (1 << 24), part[1])])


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
  if shutil.disk_usage(WORK).free < 4 * size + (2 << 30):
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


def here(sha):
  """It was sent, and the build was interrupted. Or it is that of an engine: the server keeps those."""
  model, kept = WORK / 'models' / (sha + '.onnx'), CACHE / 'models' / (sha[:16] + '.onnx')
  if not model.is_file() and kept.is_file():
    value = hashlib.sha256()
    with kept.open('rb') as f:
      while block := f.read(1 << 20):
        value.update(block)
    if value.hexdigest() == sha:
      shutil.rmtree(model.parent, ignore_errors=True)
      model.parent.mkdir(parents=True)
      os.link(kept, model)
  return {'here': model.is_file()}


def start(sha, comma, sure=False):
  """sure: only an engine that can forget will do."""
  model, copy = WORK / 'models' / (sha + '.onnx'), WORK / 'models' / COPY
  if not model.is_file():
    raise Failed('upload', 'no model file')
  if shutil.disk_usage(WORK).free < 3 * model.stat().st_size + (2 << 30):
    raise Failed('disk')
  stop()
  # Without the memory the comma sees the server go, and comes back to this point once it is connected again. Only once in ten minutes.
  if available() < MEMORY and comma.now() != comma.RESTART:
    raise Failed('later', f'{available()} MB')  # The present model may be at work, and nobody waits for the new one.
  try:
    forgetful(model, copy)
  except (ValueError, LookupError, StopIteration) as error:  # It is unlike all others. As it is, it can still drive.
    copy.unlink(missing_ok=True)
    if sure:
      raise Failed('build', f'no way to make it forget: {error}') from None
  if available() < MEMORY:
    if comma.now() != comma.RESTART:
      raise Failed('later')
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
  # The model has just come over, so files fill 3 to 5 GB of what counts as available, and the driver of the GPU is refused memory
  # instead of getting it from there: "NvMapMemAllocInternalTagged ... error 12" on L4T 36.4.7. A build failed of that on 2026-12-31.
  # One with full caches was refused 5 times, and none after this.
  os.sync()
  with contextlib.suppress(OSError):
    DROP.write_text('1')
  comma.now()  # That may have taken a while: the car may drive now.
  properties = {'Nice': 19, 'IOSchedulingClass': 'idle', 'OOMScoreAdjust': 1000, 'LimitCORE': 1, 'RuntimeMaxSec': LONGEST,
                'StandardOutput': f'truncate:{WORK}/log', 'StandardError': f'append:{WORK}/log'}
  subprocess.run(['systemd-run', '--quiet', '--unit', UNIT, *(f'--property={k}={v}' for k, v in properties.items()),
                  BINARY, 'build', str(copy if copy.is_file() else model), '--backend', 'trt', '--cache', str(WORK)], check=True, timeout=30)
  return {}


def log():
  try:
    return (WORK / 'log').read_text(errors='replace')
  except OSError:
    return ''


def tell(value):
  print(json.dumps(value), flush=True)


def watch(comma, say=tell):
  """One line a second until the build ends. The comma ends it by hanging up, for example to drive off, or by falling silent."""
  while active():
    found = PROGRESS.findall(log())
    say({'stage': found[-1][0], 'fraction': min(1., float(found[-1][1]) / 100)} if found else {'stage': 'parse', 'fraction': None})
    comma.listen(1)


def finish(sha):
  """Into the server's cache, the description last: without it the server does not take a plan for an engine."""
  built, model = None if active() else engine(WORK), WORK / 'models' / (sha + '.onnx')
  if built is None:
    raise Failed('memory' if re.search('out.of.memory', log(), re.IGNORECASE) else 'build', ' / '.join(line[-120:] for line in log().splitlines() if 'ERROR' in line)[-300:])
  if (WORK / 'models' / COPY).is_file():
    # The server and the comma go by the checksum and the size of the original. What goes in and comes out is the same.
    about = json.loads(built[1].read_text())
    about.update(onnx=sha[:16] + '.onnx', forgets=1, spec={**about['spec'], 'sha256': sha, 'nbytes': model.stat().st_size})
    built[1].write_text(json.dumps(about))
  for path in (*(WORK / 'engines').glob('timing*.cache'), *built):
    with path.open('rb') as f:
      os.fsync(f.fileno())
    os.replace(path, CACHE / 'engines' / (sha[:16] + path.name[path.name.index('.trt'):] if path in built else path.name))
  model.replace(CACHE / 'models' / (sha[:16] + '.onnx'))
  shutil.rmtree(WORK, ignore_errors=True)
  return {}


def build(sha, comma=None, sure=False):
  """In one go: nothing here may build without somebody on the comma's side who can stop it."""
  for number in (signal.SIGTERM, signal.SIGHUP):
    signal.signal(number, signal.default_int_handler)
  comma = comma or Comma()
  try:
    start(sha, comma, sure)
    watch(comma)
    return finish(sha)
  except BaseException:
    stop()
    raise


def renew(sha):
  """An engine that is here already, and is from before they could forget. The server goes on with the one that it has loaded until it
  starts anew, and it may do that only while nobody needs it."""
  comma, there = Comma(), engine(CACHE, sha)
  if not (there and json.loads(there[1].read_text()).get('forgets')):
    here(sha)
    build(sha, comma, sure=True)
  if comma.now() != comma.RESTART:
    raise Failed('later', 'the one from before is loaded')
  for number in (signal.SIGTERM, signal.SIGHUP):
    signal.signal(number, signal.SIG_IGN)
  tell({'stage': 'restart', 'fraction': None})  # The comma may hang up as soon as it has read this.
  subprocess.run(['systemctl', 'restart', SERVER], check=True, timeout=60)
  return {}


def stop():
  subprocess.run(['systemctl', 'stop', UNIT], capture_output=True, timeout=60)


def main(action, *args):
  sha = args[0]
  if not re.fullmatch('[0-9a-f]{64}', sha):
    raise ValueError('Expected a model hash')
  WORK.mkdir(exist_ok=True)
  with (CACHE.parent / '.jetlink-build.lock').open('a') as lock:
    for _ in range(20):  # One that was interrupted notices it when its input closes.
      with contextlib.suppress(BlockingIOError):
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        break
      time.sleep(.5)
    else:
      raise Failed('build', 'another one is at work')
    return {'here': here, 'receive': receive, 'build': build, 'renew': renew}[action](sha, *map(int, args[1:]))


if __name__ == '__main__':
  try:
    print(json.dumps({'ok': True, **main(*sys.argv[1:])}), flush=True)
  except Exception as error:
    print(json.dumps({'ok': False, 'stage': getattr(error, 'stage', 'build'), 'error': f'{type(error).__name__}: {error}'[:400]}), flush=True)
