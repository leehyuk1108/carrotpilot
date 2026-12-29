"""Comma only, root. Turn a USB SSD into a ready Jetson disk while the car is off, or in P with the driving programs stopped.

The image comes in pinned pieces, from the comma itself (image_store.py) or written as it is downloaded. The partition table is
the last thing written: a disk that was interrupted does not boot. Starting again keeps every piece that is already right.
Only a disk behind a real USB device is ever opened, and one exclusive descriptor is used from the first byte to the last,
so another disk that takes over the same name later cannot receive anything.
"""
import argparse
import contextlib
import fcntl
import hashlib
import http.client
import json
import mmap
import os
from concurrent.futures import Future, ThreadPoolExecutor, wait
from pathlib import Path
import re
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import traceback
import uuid

ROOT = Path(__file__).resolve().parents[2]
if __package__ in (None, ''):  # sudo removes PYTHONPATH.
  sys.path[:0] = [str(ROOT / 'pydeps'), str(ROOT)]

from tools.jetlink import comma_job, disk_layout as layout, image_store, jetson_firmware as firmware, job_log  # noqa: TID251 - top-level JetLink tools

RELEASE = Path(__file__).with_name('jetson_image.json')
FILES = 'https://github.com/leehyuk1108/carrotpilot/releases/download/jetson-image-{version}/'  # Public: every comma can make a disk.
STATE = Path('/data/hl-jetson')
STATUS = Path('/dev/shm/hl-jetson-disk.json')
LAST = 'disk-last.json'  # In STATE: a job that did not finish, for after a power cut
LOCK = Path('/run/hl-jetson-disk.lock')
WORK = Path('/run/hl-jetson-disk')
UNIT = 'hl-jetson-disk'
SYS = Path('/sys')
MARKER_AT, MARKER = 512 * 1024, b'HL-JETSON-DISK\n'
PIECE_MAX = 64 << 20
MANIFEST_MAX = 32 << 20
PAGE = 4096
BLOCK = 1 << 18  # Of a download
WINDOW = 3  # Pieces in flight. Each needs its compressed and its raw size in memory.
MEMORY = 400 << 20  # The job itself used 210 MB with the heaviest pieces. Without enough the kernel would end it, with the SSD erased.
ERASED_KEPT = 4  # Registrations of erased disks
OFFLINE_LIMIT = 20 * 60
FIRMWARE_LIMIT = 10 * 60  # For the boot firmware files, without the waits for the car
LINK_LOOK = 5  # Seconds between two looks at the network while they come
PAUSE_LIMIT = 60 * 60
AWAY_LIMIT = 15  # Out of P
LEFT_P_LIMIT = AWAY_LIMIT + 5  # The manager waits that long before it says parked again.
STOP_LIMIT = 21  # For the programs to exit
OFF_LIMIT = 60  # The ignition may drop for a moment while the engine starts
RENEW = 1
# What the owner did not agree to. The question about LTE names the data of a phone hotspot too.
REFUSED = {'wifi': ('metered', 'mobile'), 'metered': ('mobile',), 'mobile': ()}
TARGET = 'opt/hl-jetson-usb'
USER = 'jetlink'


class DiskError(Exception):
  """A reason the owner can act on. The web page has the words for each code."""

  def __init__(self, code, detail=''):
    super().__init__(f'{code}: {detail}' if detail else code)
    self.code, self.detail, self.cause = code, str(detail), detail


class Cancelled(Exception):
  pass


def text(path, default=''):
  try:
    return Path(path).read_text(errors='replace').strip()
  except OSError:
    return default


def run(*args, timeout=60, **kw):
  result = subprocess.run(args, capture_output=True, text=True, timeout=timeout, **kw)
  if result.returncode:
    raise RuntimeError(f'{args[0]} failed: {(result.stderr or result.stdout).strip()[-300:]}')
  return result.stdout.strip()


# ---- Finding the disk

def usb_parent(name, sys_root=SYS):
  """The USB device a SCSI disk hangs from, or None. The comma's own storage is on UFS and never passes."""
  if not re.fullmatch('sd[a-z]{1,2}', name):
    return None
  path = (Path(sys_root) / 'block' / name).resolve()
  if 'ufs' in str(path) or not re.search(r'/usb\d+/', str(path)):
    return None
  for parent in path.parents:
    if (parent / 'idVendor').is_file():
      return parent
  return None


def describe(name, sys_root=SYS):
  usb = usb_parent(name, sys_root)
  if usb is None:
    return None
  block = Path(sys_root) / 'block' / name
  device = block / 'device'
  try:
    size = int(text(block / 'size', '0')) * layout.SECTOR
  except ValueError:
    size = 0
  return {'name': name, 'vendor': text(device / 'vendor'), 'model': text(device / 'model') or text(usb / 'product'), 'size': size,
          'serial': text(usb / 'serial'), 'usb': text(usb / 'idVendor') + ':' + text(usb / 'idProduct'), 'speed': text(usb / 'speed'),
          'read_only': text(block / 'ro', '0') != '0', 'port': usb.name, 'number': text(block / 'dev'), 'wwid': text(device / 'wwid'),
          'session': text(usb / 'busnum') + '-' + text(usb / 'devnum')}  # Another number after every time it is plugged in.


def disks(sys_root=SYS):
  try:
    names = sorted(entry.name for entry in (Path(sys_root) / 'block').iterdir())
  except OSError:
    return []
  return [disk for disk in (describe(name, sys_root) for name in names) if disk]


def busy(name, mounts='/proc/mounts', swaps='/proc/swaps', sys_root=SYS):
  used = [line.split()[0] for line in (text(mounts) + '\n' + text(swaps)).splitlines() if line.strip()]
  if any(re.fullmatch(rf'/dev/{name}p?\d*', device) for device in used):
    return True
  block = Path(sys_root) / 'block' / name
  return any(any(folder.iterdir()) for folder in [block / 'holders', *block.glob(name + '*/holders')] if folder.is_dir())


def attempt(release):
  """What an SSD holds instead of a table from the erasing until the very end."""
  value = json.dumps({'version': release['version'], 'manifest': release['manifest']}).encode()
  return (MARKER + struct.pack('<I', len(value)) + value).ljust(PAGE, b'\0')


def contents(head, release=None):
  """What the owner is about to lose, as far as the partition table says. An unfinished SSD has no table: without a word
  about it, it looks like one that is empty or broken."""
  found = layout.parse(head)
  if found:
    names = [p['name'] for p in found['partitions']]
    sector = found['sector']
    return {'table': 'gpt', 'jetson': 'APP' in names and 'A_kernel' in names,
            'partitions': [{'name': p['name'], 'type': p['type'], 'size': (p['end'] - p['start'] + 1) * sector} for p in found['partitions']]}
  old = layout.mbr_partitions(head)
  # Everything in front of the marker was erased together with it. Anything there now is from someone else.
  if not any(head[:MARKER_AT]) and head[MARKER_AT:MARKER_AT + len(MARKER)] == MARKER:
    return {'table': 'none', 'jetson': False, 'partitions': [], 'unfinished': True,
            'resumes': bool(release) and head[MARKER_AT:MARKER_AT + PAGE] == attempt(release)}
  return {'table': 'mbr' if old else 'none', 'jetson': False,
          'partitions': [{'name': '', 'type': p['type'], 'size': p['sectors'] * layout.SECTOR} for p in old]}


def fingerprint(disk, head):
  """Identifies the disk that the owner looked at. Another disk, a repartitioned one, or one that was unplugged since then
  has another value: an enclosure can give two SSDs the same name and serial number."""
  identity = json.dumps([disk[key] for key in ('vendor', 'model', 'serial', 'wwid', 'usb', 'size', 'port', 'session', 'number')])
  return hashlib.sha256(identity.encode() + hashlib.sha256(head).digest()).hexdigest()[:32]


# ---- Reading and writing

class Device:
  """Uncached I/O through one exclusive descriptor."""

  def __init__(self, path, writable):
    direct = getattr(os, 'O_DIRECT', 0)
    try:
      self.fd = os.open(path, (os.O_RDWR | os.O_EXCL if writable else os.O_RDONLY) | direct | os.O_CLOEXEC)
    except OSError as error:
      raise DiskError('busy' if error.errno == 16 else 'open', error) from None
    self.buffer = mmap.mmap(-1, PIECE_MAX, flags=mmap.MAP_PRIVATE | mmap.MAP_ANON)  # Page aligned, as uncached I/O needs.
    self.check = lambda: None  # Before every few megabytes that are written or read back
    self.written = False  # Anything at all, by this one
    self.size = os.lseek(self.fd, 0, os.SEEK_END)
    # Only the very end of a disk may need steps smaller than a page.
    self.step = PAGE if self.size % PAGE == 0 else layout.SECTOR

  def close(self):
    if self.fd is not None:
      os.close(self.fd)
      self.fd = None

  def release(self):
    """Give the memory back while the driving programs are up."""
    if hasattr(mmap, 'MADV_DONTNEED'):
      self.buffer.madvise(mmap.MADV_DONTNEED)

  def _transfer(self, call, offset, length, base=0, check=lambda: None):
    if offset % self.step or length % self.step or base % PAGE or offset < 0 or offset + length > self.size or base + length > PIECE_MAX:
      raise ValueError('Unaligned or out-of-range transfer')
    view = memoryview(self.buffer)
    done = 0
    while done < length:
      check()
      try:
        count = call(self.fd, [view[base + done:base + min(length, done + (4 << 20))]], offset + done)
      except OSError as error:
        raise DiskError('lost', error) from None
      if count <= 0 or count % self.step:
        raise DiskError('lost', 'short transfer')
      done += count

  def _put(self, *args):
    count = os.pwritev(*args)
    self.written = self.written or count > 0
    return count

  def write(self, offset, data):
    if not isinstance(data, memoryview):
      data = memoryview(data)
    for start in range(0, len(data), PIECE_MAX):
      part = data[start:start + PIECE_MAX]
      self.buffer[:len(part)] = part
      self._transfer(self._put, offset + start, len(part), check=self.check)

  def read(self, offset, length):
    if length > PIECE_MAX:
      raise ValueError('Too large')
    self._transfer(os.preadv, offset, length)
    return self.buffer[:length]

  def digest(self, extents):
    value = hashlib.sha256()
    for offset, length in extents:
      while length:
        part = min(length, PIECE_MAX)
        self._transfer(os.preadv, offset, part, check=self.check)
        value.update(memoryview(self.buffer)[:part])
        offset, length = offset + part, length - part
    return value.hexdigest()

  def flush(self):
    try:
      os.fsync(self.fd)
    except OSError as error:
      raise DiskError('lost', error) from None

  def tail_offset(self):
    # The last page-aligned megabyte holds the whole backup table.
    return (self.size - (1 << 20)) // PAGE * PAGE

  def erase_tables(self, marker=b''):
    """Both tables, with the marker of the new attempt in the same write as the erased start."""
    head = bytearray(layout.HEAD)
    head[MARKER_AT:MARKER_AT + len(marker)] = marker
    self.write(0, head)
    self.write(self.tail_offset(), bytes(self.size - self.tail_offset()))
    self.flush()
    self.same(0, head)
    self.same(self.tail_offset(), bytes(self.size - self.tail_offset()))

  def place(self, offset, data):
    """Written and read back, also more than one transfer holds."""
    self.write(offset, data)
    if self.digest([(offset, len(data))]) != hashlib.sha256(data).hexdigest():
      raise DiskError('unreliable', f'at {offset}')

  def same(self, offset, data):
    if self.read(offset, len(data)) != data:
      raise DiskError('unreliable', f'at {offset}')

  def write_tables(self, head, tail, ready=lambda: None):
    """The backup first, and the primary last, once the backup is really there. "ready" runs right before the first write."""
    base = self.tail_offset()
    block = bytearray(self.read(base, self.size - base))
    start = self.size // layout.SECTOR * layout.SECTOR - len(tail) - base
    block[start:start + len(tail)] = tail
    ready()
    self.write(base, block)
    self.flush()
    self.same(base, block)
    self.write(0, head)
    self.flush()
    self.same(0, head)


# ---- The image

def load_release(path=RELEASE):
  try:
    value = json.loads(Path(path).read_text())
  except (OSError, ValueError):
    return None
  if (value.get('format') != 1 or not re.fullmatch(r'[0-9][0-9a-z.-]{3,30}', str(value.get('version')))
      or not re.fullmatch('[0-9a-f]{64}', str(value.get('manifest')))):
    return None
  return value


def check_manifest(data, release):
  if hashlib.sha256(data).hexdigest() != release['manifest']:
    raise DiskError('image', 'manifest hash')
  value = json.loads(data)
  growing = layout.validate(value['partitions'])
  if value['format'] != 1 or value['version'] != release['version'] or value['root'] != growing['number'] or value['root_size'] % PAGE:
    raise DiskError('image', 'manifest')
  start, end = layout.HEAD, growing['start'] * layout.SECTOR + value['root_size']
  last = 0
  for piece in value['pieces']:
    if (not re.fullmatch('[0-9a-f]{64}', piece['sha256']) or not re.fullmatch('[0-9a-f]{64}', piece['packed_sha256'])
        or not 0 < piece['size'] <= PIECE_MAX or not 0 < piece['packed_size'] <= PIECE_MAX * 2
        or piece['size'] != sum(length for _, length in piece['extents'])):
      raise DiskError('image', 'piece')
    for offset, length in piece['extents']:
      if offset % PAGE or length % PAGE or length <= 0 or offset < max(start, last) or offset + length > end:
        raise DiskError('image', 'extent')
      last = offset + length
  return value


def smallest_disk(manifest):
  growing = layout.validate(manifest['partitions'])
  return growing['start'] * layout.SECTOR + manifest['root_size'] + (2 << 30)


class Paused(OSError):
  """A download that ended because of the car or the network, not because of the server."""


class Left(Exception):
  """The disk may not be used any more, in the middle of a piece. The piece is done again from its start later."""


def gone(path):
  try:
    path.stat()
  except OSError as error:
    return isinstance(error, FileNotFoundError)  # Else nobody knows.
  return False


class Source:
  """What this comma already has, else the public release. Every byte is checked against the hashes in this repository."""

  def __init__(self, release, opener, store=None):
    self.release, self.opener, self.store = release, opener, store
    self.halt = False  # Set while the owner drives or did not agree to this network: running downloads end at once.
    self.admit = lambda: None  # Before every download. Raises Paused when this network is not the one that was agreed to.

  def allowed(self):
    """Right before every request. GitHub answers with the address of another server, so each file takes two of them."""
    if not self.halt:
      self.admit()  # That may take a while.
    if self.halt:
      raise Paused('Paused')

  def blocks(self, name, limit):
    return self.stream(FILES.format(version=self.release['version']) + name, limit)

  def stream(self, url, limit):
    """Blocks of up to 256 KB. A slow server gives a smaller one every second: nothing that ends the download may wait for the rest."""
    self.allowed()
    with self.opener(url) as response:
      size, read = 0, getattr(response, 'read1', response.read)
      while True:
        block, part, started, room = bytearray(), True, time.monotonic(), min(BLOCK, limit + 1 - size)
        while part and len(block) < room and not (block and time.monotonic() - started >= 1):
          if self.halt:
            raise Paused('Paused')
          part = read(room - len(block))
          block += part
        if self.halt:
          raise Paused('Paused')
        if not block:
          return
        size += len(block)
        if size > limit:
          raise ValueError('Oversized reply')
        yield bytes(block)

  def apart(self):
    """For a download that can be ended without the others."""
    return Source(self.release, self.opener, self.store)

  def get(self, name, limit):
    return b''.join(self.blocks(name, limit))

  def lacks(self, pieces=None):
    """Whether the network is needed for these pieces, or for the list of all of them."""
    if self.store is None:
      return pieces is None or bool(pieces)
    return self.store.manifest(self.release) is None if pieces is None else any(not self.store.has(piece) for piece in pieces)

  def manifest(self):
    data = self.store.manifest(self.release) if self.store else None
    return check_manifest(self.get('manifest.json', MANIFEST_MAX) if data is None else data, self.release)

  def fetch(self, piece):
    return self.unpack(piece, self.get(piece['packed_sha256'] + '.zst', piece['packed_size']))

  def piece(self, piece):
    return self.fetch(piece) if self.lacks([piece]) else self.own(piece)

  def own(self, piece):
    """From the comma, never from the network."""
    for _ in range(3):  # One failed read is no reason to throw a good copy away: there may be no network.
      with contextlib.suppress(OSError, ValueError):
        return self.unpack(piece, self.store.read(piece))
    self.store.drop(piece)
    raise Paused('Damaged copy')  # Again, now from the network and under its conditions.

  @staticmethod
  def unpack(piece, packed):
    import zstandard
    if len(packed) != piece['packed_size'] or hashlib.sha256(packed).hexdigest() != piece['packed_sha256']:
      raise ValueError('Damaged piece')
    raw = zstandard.ZstdDecompressor().decompress(packed, max_output_size=piece['size'])
    if len(raw) != piece['size'] or hashlib.sha256(raw).hexdigest() != piece['sha256']:
      raise ValueError('Damaged piece')
    return raw


NETWORK_ERRORS = (OSError, ValueError, http.client.HTTPException)


# ---- Conditions

def network(command=run):
  """wifi, metered, mobile or none. Only the interface that really carries the Internet counts."""
  try:
    rows = json.loads(command('ip', '-j', '-4', 'route', 'get', '1.1.1.1', timeout=5))
    device = rows[0]['dev']
    kind = command('nmcli', '-g', 'GENERAL.TYPE', 'device', 'show', device, timeout=8)
    metered = command('nmcli', '-g', 'GENERAL.METERED', 'device', 'show', device, timeout=8)
  except (OSError, ValueError, KeyError, IndexError, RuntimeError, subprocess.SubprocessError):
    return 'none'
  if kind not in ('wifi', 'ethernet'):
    return 'mobile'
  return 'metered' if metered.startswith('yes') else 'wifi'


def leaving(params=Path('/data/params/d')):
  """The comma is about to restart or turn off. The manager still says "parked" meanwhile, and does not wait for this service:
  the job would erase the SSD and end there. An automatic update that found no job a moment ago has asked by the time it lets go
  of the lock, and one that looks later finds this one."""
  from openpilot.system.hardware.automatic_shutdown import restart_lock
  with restart_lock(params):
    for name in ('DoReboot', 'DoShutdown', 'DoUninstall'):
      with contextlib.suppress(OSError):
        if (params / name).read_bytes() == b'1':
          return True
  return False


def why(params=Path('/data/params/d')):
  """What the manager wrote before it stopped everything, such as "AutomaticShutdown low_voltage 2026-...". Nothing while it runs."""
  try:
    words = (params / 'LastManagerExitReason').read_text().split()
  except (OSError, ValueError):
    return None
  return words[1 if words[0] == 'AutomaticShutdown' and len(words) > 1 else 0][:40] if words else None


def car_off():
  from tools.jetlink import v3_usb  # noqa: TID251
  return v3_usb.offroad()


def car_parked():
  """In P with the ignition on. A comma that loses its power with the ignition can only do it here."""
  from tools.jetlink import v3_usb  # noqa: TID251
  return v3_usb.stopped() and not v3_usb.offroad()


def compiling():
  """A driving model is being compiled. Making room for the SSD would end that."""
  from openpilot.selfdrive.modeld import internal_model as model
  # Written once, when it starts, and with the wall clock.
  return any(value.get('phase') == 'compiling' and abs(time.time() - value.get('updated_at', 0)) < 3600  # noqa: TID251
             for value in map(model.read_json, (model.status_path(), model.ahead_status_path())))


class Car:
  """When the disk may be written: with the car off, or, once the owner agreed, in P while the manager keeps the driving
  models, the cameras and everything else that is large stopped for this job, and once all of those have really exited
  (openpilot/system/manager/parked.py).

  Leaving P starts them again at once. The job then ends instead of waiting: in the next stop it would take the driving
  programs away again without anybody asking."""

  def __init__(self, in_p=False, *, off=car_off, clock=time.monotonic, in_p_at=None):
    from openpilot.system.manager import parked
    self.parked, self.in_p, self.off, self.clock = parked, in_p, off, clock
    self.asked, self.had, self.since, self.off_since, self.failed = False, False, None, None, None
    self.in_p_at = clock() if in_p_at is None else in_p_at  # Last seen. The owner started this in P.
    self.over, self.lock = threading.Event(), threading.Lock()
    self.renewing = threading.Thread(target=self._watch, daemon=True)

  def __enter__(self):
    if self.in_p:
      self.renewing.start()
    return self

  def __exit__(self, *_):
    self.over.set()
    if self.renewing.is_alive():
      self.renewing.join(5)  # Or it could write the request again right after this removes it.
    self.parked.end_request(self.parked.JETSON_DISK)

  def _watch(self):
    """In a thread of its own, because one step of the job can take minutes: the time away from P has to count then too."""
    while not self.over.wait(RENEW):
      self.watch()

  def watch(self):
    with self.lock:
      self.parked.renew_request(self.parked.JETSON_DISK)
      self._look()

  def _look(self):
    now, state = self.clock(), None
    if self.off():
      if self.in_p and self.off_since is None and now - self.in_p_at > AWAY_LIMIT:  # It drove, and only then was turned off.
        self.failed = self.failed or 'drove'
      self.since, self.in_p_at = None, now
      self.off_since = now if self.off_since is None else self.off_since
      if now - self.off_since > OFF_LIMIT:
        self.in_p = False  # A job with the car off by now. Turning the car on again only pauses it.
      return not self.failed, None
    self.off_since = None
    if self.in_p:
      state = self.parked.read_state()
      if now - self.in_p_at > LEFT_P_LIMIT:  # Also when the car is in P again by now
        self.failed = self.failed or ('drove' if state or self.had else 'programs')
      if not (state and state.get('parked')):
        self.since = None
        return False, state
      self.in_p_at = now
      if state.get('allowed') and state.get('room') and self.parked.stopped_for(state) == self.parked.JETSON_DISK:
        self.had, self.since = True, None
        return not self.failed, state
      if self.asked:
        self.since = now if self.since is None else self.since
        if now - self.since > STOP_LIMIT:
          self.failed = self.failed or 'programs'
    return False, state

  def ready(self):
    with self.lock:
      self.asked = True  # From here on it also counts when the programs do not stop.
      ready, state = self._look()
      if self.failed:
        raise DiskError(self.failed)
      if not ready and state and state.get('parked') and not state.get('compile_now') and self.parked.asked_by() != self.parked.JETSON_DISK:
        # Again after every pause: a compile may have started with the car off. And again after the request, because one
        # may have started in between. The compiler looks for this request before it starts.
        if not compiling():
          self.parked.request_compile_now(job=self.parked.JETSON_DISK)
        if compiling():
          self.parked.end_request(self.parked.JETSON_DISK)
          raise DiskError('compiling')
      return ready


# ---- The job

class Job:
  def __init__(self, disk, device, source, manifest=None, *, safe=car_off, link=network, data='wifi', in_p=lambda: False, publish=None,
               prepared=None, erased=None, story=None, clock=time.monotonic, sleep=time.sleep):
    self.disk, self.device, self.source, self.manifest = disk, device, source, manifest
    self.safe, self.link, self.in_p = safe, link, in_p
    self.refused = REFUSED[data]
    self.clock, self.sleep = clock, sleep
    self.publish_to = publish or (lambda value: None)
    self.prepared = prepared or (lambda: None)
    self.enough = lambda: None  # Raises when the comma has too little memory left
    self.erased = erased or (lambda table: None)
    self.begun = lambda: None
    self.story, self.trouble = story or job_log.Silent(), None
    self.stage, self.done, self.total, self.reason = 'check', 0, 0, None
    self.updates = None  # The boot firmware files for the SSD and the program that uses them, or None without one of them
    self.rate, self.samples = None, []
    self.stopping = False
    self.last_publish = -1e9
    self.story.watch = self.position
    self.source.admit = self.admit
    if device is not None:
      device.check = self.still

  # -- Progress

  def begin(self, stage, total=0):
    self.stage, self.done, self.total, self.samples, self.rate = stage, 0, total, [], None
    self.story.add('stage', stage=stage, total=total)
    self.publish(force=True)

  def advance(self, size):
    self.done += size
    now = self.clock()
    self.samples = [s for s in self.samples if now - s[0] < 20] + [(now, self.done)]
    if len(self.samples) > 1 and now > self.samples[0][0]:
      self.rate = (self.done - self.samples[0][1]) / (now - self.samples[0][0])
    self.publish()

  def position(self):
    return {'stage': self.stage, 'done': self.done, 'total': self.total, 'rate': self.rate and round(self.rate), 'reason': self.reason}

  def failed(self, error):
    """A download, or None for one that worked. It is tried again every few seconds: once in the log while it stays the same."""
    text, now = error and job_log.short(error), self.clock()
    before, since = self.trouble or (None, now)
    if text is None and before:
      self.story.add('go', waited=round(now - since))
    elif text != before:
      self.story.add('retry', detail=text)
    self.trouble = text and (text, since)

  def publish(self, state='running', force=False, **extra):
    now = self.clock()
    if not force and now - self.last_publish < .5:
      return
    self.last_publish = now
    self.publish_to({'state': state, 'stage': self.stage, 'done': self.done, 'total': self.total, 'rate': self.rate,
                     'reason': self.reason, 'disk': {key: self.disk[key] for key in ('vendor', 'model', 'size')},
                     'version': self.source.release['version'], 'in_p': self.in_p(), **extra})

  # -- Waiting for the conditions

  def admit(self):
    """In the threads of the downloads, right before each one: the network may have changed since the last gate."""
    link = self.link()
    if link == 'none' or link in self.refused:
      raise Paused(link)

  def still(self):
    """In the middle of a piece. Cheap: this runs every few megabytes."""
    if self.stopping:
      raise Cancelled
    if not self.safe():
      raise Left

  def steady(self, action, shed=lambda: None):
    """One piece of work on the disk, again from its start when the car left P in the middle of it."""
    while True:
      self.gate(shed=shed)
      try:
        return action()
      except Left:
        continue

  def car(self):
    try:
      return None if self.safe() else 'programs' if self.in_p() else 'car'
    except DiskError:
      self.source.halt = True  # The end of this job waits for the downloads that still run.
      raise

  def connection(self):
    """The commands behind it may take 20 s. None when the car left P meanwhile: nothing may wait for them then."""
    future = Future()

    def look():
      try:
        future.set_result(self.link())
      except BaseException as error:  # Raised again by the one who asked.
        future.set_exception(error)
    threading.Thread(target=look, daemon=True).start()
    while not wait([future], timeout=.5).done:
      if self.car():
        return None
    return future.result()

  def gate(self, online=False, shed=lambda: None):
    """Returns when writing is allowed, with the seconds that it waited. The disk stays consistent however long this takes.
    "shed" lets go of the downloaded data when the driving programs come back and need the memory."""
    since = None
    while True:
      asked, reason = online() if callable(online) else online, self.car()
      if asked and reason is None:
        link = self.connection()
        reason = self.car()  # That took a while.
        if reason is None:
          reason = link if link in self.refused else 'offline' if link in ('none', None) else None
      if asked or reason or self.stopping:  # Without a look at the network this cannot let downloads go on.
        self.source.halt = reason is not None or self.stopping
      if reason in ('programs', 'car'):
        shed()
        if self.device is not None:
          self.device.release()
      if self.stopping:
        raise Cancelled
      if reason is None:
        if since is not None:
          self.story.add('go', waited=round(self.clock() - since))
          self.reason, self.samples, self.rate = None, [], None
          self.publish(force=True)
        return 0 if since is None else self.clock() - since
      now = self.clock()
      if since is None or reason != self.reason:
        self.story.add('wait', reason=reason)
      since = now if since is None else since
      if now - since > PAUSE_LIMIT:
        raise DiskError('waited', reason)
      self.reason = reason
      self.publish('paused', force=True)
      self.sleep(1)

  # -- Pieces

  def marker(self):
    return attempt(self.source.release)

  def resumable(self):
    return self.device.read(MARKER_AT, PAGE) == self.marker()

  def kept(self):
    """Pieces of an interrupted attempt that are already right. They were written in order, so a few wrong ones in a
    row mean that the rest was never written. The early ones may differ because the setup had already mounted them."""
    pieces, wrong, kept = self.manifest['pieces'], 0, set()
    self.begin('resume', sum(p['size'] for p in pieces))
    for index, piece in enumerate(pieces):
      if self.steady(lambda piece=piece: self.device.digest(piece['extents'])) == piece['sha256']:
        kept.add(index)
        wrong = 0
      else:
        wrong += 1
        if wrong >= 12:
          break
      self.advance(piece['size'])
    return kept

  def store(self, piece, raw):
    view, position = memoryview(raw), 0
    for offset, length in piece['extents']:
      self.device.write(offset, view[position:position + length])
      position += length

  @staticmethod
  def fetched(future):
    """Whether this download has ended, and its data or the error."""
    try:
      return True, future.result(timeout=1)
    except TimeoutError as error:
      return future.done(), error
    except NETWORK_ERRORS as error:
      return True, error

  def fetch_all(self, indexes):
    """Download ahead with a few threads and write in order. A failed download waits and tries again."""
    pieces = self.manifest['pieces']
    queue, running, last_success, delay = list(indexes), [], self.clock(), 2

    def online():
      return self.source.lacks([pieces[i] for i in [*(i for i, _ in running), *queue[:WINDOW]]])
    def shed():
      for _, other in running:
        other.cancel()
      queue[:0] = [i for i, _ in running]
      running.clear()
    with ThreadPoolExecutor(2) as pool:
      try:
        while queue or running:
          raw = future = None  # Each can hold a whole piece.
          last_success += self.gate(online=online, shed=shed)  # Only the server's own trouble counts.
          while queue and len(running) < WINDOW:
            index = queue.pop(0)
            running.append((index, pool.submit(self.source.piece, pieces[index])))
          index, future = running[0]
          ended, raw = self.fetched(future)
          if not ended:
            self.publish()
            continue
          if isinstance(raw, Exception):  # Put everything back in order and wait for the network or the server.
            shed()
            if isinstance(raw, Paused):
              continue
            self.failed(raw)
            if self.clock() - last_success > OFFLINE_LIMIT:
              raise DiskError('download', job_log.short(raw))
            self.reason = 'server'
            self.publish('paused', force=True)
            for _ in range(delay):  # Another download may still be running.
              last_success += self.gate(online=online)
              self.sleep(1)
            delay = min(delay * 2, 30)
            continue
          self.reason, delay = None, 2
          self.failed(None)
          try:
            self.store(pieces[index], raw)
          except Left:  # It stays the first one.
            continue
          running.pop(0)
          last_success = self.clock()
          self.advance(pieces[index]['size'])
      finally:
        for _, future in running:
          future.cancel()

  def read_copies(self, pieces):
    """What the comma has already. A damaged copy that turns up in the middle would leave an SSD that starts nothing
    until the server answers again. So all of them are read before anything is erased, and from here on nothing else counts
    as being there."""
    store = self.source.store
    if store is None:
      return
    store.tidy()
    copies = {piece['packed_sha256']: piece for piece in pieces if store.has(piece)}.values()
    store.known, store.strict = {}, True
    if not copies:
      return
    self.begin('check', sum(piece['packed_size'] for piece in copies))
    for piece in copies:
      if not self.steady(lambda piece=piece: store.right(piece, lambda _: self.still())):
        store.drop(piece)
      self.advance(piece['packed_size'])

  def keep(self, piece):
    """From the server into the copies on the comma. When there is no room for it, it is asked for again in its turn: the SSD
    does not need these copies."""
    store = self.source.store
    packed = self.source.get(store.path(piece).name, piece['packed_size'])
    self.source.unpack(piece, packed)
    with contextlib.suppress(OSError):
      store.save(piece, [packed])
    return True

  def memory(self):
    """Only where the driving programs are gone, and while the old system is still there: later the rest is needed anyway."""
    if not self.device.written:
      self.enough()

  def answer(self, pieces):
    """The piece that is written first. When some are missing, the first of those has come from the server itself, over the
    network of this moment. One that is not written first went to the copies, because an attempt that is continued counts on
    the order. True without any pieces. None when the copies have changed meanwhile: look again."""
    missing = next((piece for piece in pieces if self.source.lacks([piece])), None)
    if missing is not None:
      def ask():
        if self.source.store is not None and self.source.store.right(missing):
          return None
        return self.source.fetch(missing) if missing is pieces[0] else self.keep(missing)
      value = self.patiently(ask, lambda: self.source.lacks([missing]))
      if value is not True:
        return value
    if self.gate():  # The memory belonged to others meanwhile, and what the server said before that counts no more.
      return None
    self.memory()
    try:
      return self.source.own(pieces[0]) if pieces else True
    except Paused:
      return None

  def doubt(self, pieces):
    """The copies that cannot be looked at any more are read once more. Returns which ones that were."""
    store = self.source.store
    if store is None:
      return set()
    found = store.unreachable(pieces)
    for piece in pieces:
      if piece['packed_sha256'] in found and not self.steady(lambda piece=piece: store.right(piece, lambda _: self.still())):
        store.drop(piece)
    return found

  def erase(self, pieces):
    """Nothing is erased before the server has just delivered one of the missing pieces. After every wait again: the comma can
    be somewhere else by then, on a Wi-Fi that leads nowhere. Once the first table is gone there is no old system to keep, and
    the other one has to go too, whatever the server does. Returns what answer() did."""
    ready, begun = [], False
    while True:
      ready.clear()
      doubted = set() if begun else self.doubt(pieces)
      whole = not self.source.lacks(pieces)
      if not begun:
        ready.append(self.answer(pieces))
        if ready[0] is None:
          continue
        self.prepared()  # Everything that the comma has to write itself afterwards
      if self.gate(online=not begun and self.source.lacks(pieces), shed=ready.clear):
        continue
      if not begun and (self.source.store and self.source.store.unreachable(pieces) - doubted or whole and self.source.lacks(pieces)):
        continue  # Something happened to a copy meanwhile, and nobody has asked the server because of it yet.
      try:
        self.still()
        self.memory()  # Again right before it: what came in between can take half a minute.
        self.device.erase_tables(self.marker())
        return ready.pop() if ready else True
      except Left:
        begun = self.device.written and self.resumable()  # The marker of an earlier job says nothing about the tables of now.
        if self.device.written:
          self.begun()  # The wait can take an hour, and the power can go in it.

  def write(self):
    pieces = self.manifest['pieces']
    kept = set()
    if self.resumable():
      kept = self.kept()
    todo = [i for i in range(len(pieces)) if i not in kept]
    self.read_copies([pieces[i] for i in todo])
    before = layout.parse(self.device.read(0, layout.HEAD))
    raw = self.erase([pieces[i] for i in todo])
    self.begun()
    self.story.add('erased', kept=len(kept), pieces=len(pieces))
    if before:
      with contextlib.suppress(OSError, ValueError):  # Only tidies up. The SSD is erased already and needs the rest.
        self.erased(before['guid'])
    self.begin('write', sum(p['size'] for p in pieces))
    self.done = sum(pieces[i]['size'] for i in kept)
    if raw is not True:
      with contextlib.suppress(Left):
        self.store(pieces[todo[0]], raw)
        self.advance(pieces[todo.pop(0)]['size'])
    del raw
    self.fetch_all(todo)
    self.device.flush()

  def prepare(self):
    self.begin('check')
    self.manifest = self.patiently(self.source.manifest, self.source.lacks)
    if self.device.size < smallest_disk(self.manifest):
      raise DiskError('small')
    self.firmware()

  def firmware(self):
    """The files that let the SSD raise the boot firmware of an old Jetson. Most Jetsons do without, so nothing here ends the job
    or waits for a network: what cannot be had now is left out, and the page says so at the end."""
    store, capsules, front = self.source.store, firmware.capsules(), firmware.program()
    if store is None:
      return
    missing = [capsule for capsule in capsules if not self.steady(lambda capsule=capsule: store.right(capsule))] if front else []
    if missing:
      self.begin('firmware', sum(capsule['download'] for capsule in missing))
      with contextlib.suppress(OSError):
        if not store.folder.is_dir():  # The owner did not ask for the image ahead of time.
          store.folder.mkdir(mode=0o755, parents=True)
          owner = store.folder.parent.stat()
          os.chown(store.folder, owner.st_uid, owner.st_gid)
      self.limit, barred = self.clock() + FIRMWARE_LIMIT, {'none', *self.refused}
      if not all(gone(store.path(capsule)) for capsule in missing):  # A damaged copy. The page took it for a good one when it named the size.
        barred.update(('metered', 'mobile'))
      for capsule in missing:
        if self.crowded(store, sum(row['size'] for row in missing if not store.has(row))) or not self.bring(capsule, barred):
          break
    if front and all(store.has(capsule) for capsule in capsules):
      self.updates = [store.path(capsule) for capsule in capsules], front
    self.story.add('firmware', here=self.updates is not None)

  @staticmethod
  def crowded(store, size):
    try:
      return store.full(size)
    except OSError:
      return True

  def bring(self, capsule, barred):
    """Whether it is here now. Ends for good at the time limit, on a network that is barred, and at the second failure. Only a car that
    leaves P is waited for, outside of the limit."""
    failures, patience, before = 0, 15, self.done
    source = future = link = None

    def admit():
      if (now := self.link()) in barred:
        raise Paused(now)

    def paced(blocks):
      for block in blocks:
        self.done = min(self.done + len(block), self.total)
        yield block

    def going():
      nonlocal looked, link
      self.publish()
      if self.stopping or self.car() or self.clock() > self.limit:
        return False
      if self.clock() - looked >= LINK_LOOK:
        link, looked = self.connection(), self.clock()
      return link is not None and link not in barred
    while failures < 2 and link not in barred and self.clock() <= self.limit:
      self.limit += self.gate()
      if future and not wait([future], timeout=1).done:  # It was told to end, but is still in a read. It writes to the same file.
        patience -= 1
        if not patience:
          break
      elif future:
        error, future = future.exception(), None
        if error is None:
          self.failed(None)
          return True
        self.done = before
        barred.update(('metered', 'mobile'))  # Who agreed to these megabytes did not agree to them twice.
        if not source.halt:
          failures += 1
          self.failed(error)
          self.sleep(2)
      else:
        link = self.connection()  # None: the car left P meanwhile
        if link is not None and link not in barred and not self.car() and self.clock() <= self.limit:
          before, looked, source = self.done, self.clock(), self.source.apart()
          source.admit = admit
          future = firmware.fetch_apart(source, self.source.store, capsule, paced, going)
    return False

  def patiently(self, download, online=lambda: True):
    """Before anything is erased. A server that does not answer at all ends the job soon. What arrives during a wait is
    dropped and asked for again: it says nothing about the network after the wait, and the memory belongs to others then."""
    started = self.clock()
    with ThreadPoolExecutor(1) as pool:
      while True:
        started += self.gate(online=online)
        self.memory()  # Before anything is unpacked, and again after every wait
        running, ended, waited = [pool.submit(download)], False, 0
        while running and not ended:
          ended, value = self.fetched(running[0])
          if not ended:
            value = None  # The traceback of "not yet" holds the download, and that its data.
            waited = self.gate(online=online, shed=running.clear)
            if waited:
              running.clear()
        started += waited
        if not running:
          continue
        if not isinstance(value, Exception):
          self.failed(None)
          return value
        if not isinstance(value, Paused):
          self.failed(value)
          if self.clock() - started > 90:
            raise DiskError('download', job_log.short(value)) from None
          self.sleep(3)

  def verify(self):
    pieces = self.manifest['pieces']
    wrong = self.compare(range(len(pieces)))
    if wrong:
      self.begin('write', sum(pieces[i]['size'] for i in wrong))
      self.fetch_all(wrong)
      self.device.flush()
      if self.compare(wrong):
        raise DiskError('unreliable')

  def compare(self, indexes):
    pieces = self.manifest['pieces']
    self.begin('verify', sum(pieces[i]['size'] for i in indexes))
    wrong = []
    for index in indexes:
      if self.steady(lambda index=index: self.device.digest(pieces[index]['extents'])) != pieces[index]['sha256']:
        wrong.append(index)
      self.advance(pieces[index]['size'])
    return wrong


# ---- This comma's identity on the new disk

def looked_at(command, still, limit=900):
  """A check that can take minutes. It ends as soon as "still" raises: with the job, or when the driving programs need the
  memory and the processor again."""
  started = time.monotonic()
  with subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) as process:
    try:
      while True:
        try:
          return process.wait(1)
        except subprocess.TimeoutExpired:
          still()
        if time.monotonic() - started > limit:
          raise DiskError('unreliable', 'filesystem check takes too long')
    finally:
      if process.poll() is None:
        process.kill()


@contextlib.contextmanager
def mounted(device, device_path, offset, size, steady=lambda action: action(), still=lambda: None):
  """The root filesystem alone, through a loop device. No partition table is needed or read. The kernel does not give the
  name of an open disk to another one, and the first page has to be the one that this job wrote."""
  WORK.mkdir(mode=0o700, exist_ok=True)
  folder = WORK / 'root'
  folder.mkdir(exist_ok=True)
  loop = run('losetup', '--find', '--show', '--offset', str(offset), '--sizelimit', str(size), device_path)
  try:
    with open(loop, 'rb') as stream:
      if os.stat(device_path).st_rdev != os.fstat(device.fd).st_rdev or stream.read(PAGE) != device.read(offset, PAGE):
        raise DiskError('lost', 'another disk')
    steady(still)
    run('mount', '-t', 'ext4', '-o', 'noatime,nodev,nosuid', loop, str(folder))
    try:
      yield folder
      os.sync()
    finally:
      run('umount', str(folder), timeout=300)
    if steady(lambda: looked_at(['e2fsck', '-fn', loop], still)):
      raise DiskError('unreliable', 'filesystem check')
  finally:
    subprocess.run(['losetup', '-d', loop], capture_output=True, timeout=60)


def put(path, data, mode=0o644):
  if path.is_symlink():
    raise ValueError('Unexpected symlink on the new disk')
  path.parent.mkdir(mode=0o755, parents=True, exist_ok=True)
  path.write_bytes(data if isinstance(data, bytes) else data.encode())
  os.chown(path, 0, 0)
  path.chmod(mode)


def replace_once(path, old, new, count=1, gate=lambda: None):
  body = path.read_text()
  if body.count(old) != count:
    raise DiskError('image', 'expected identifiers')
  gate()
  put(path, body.replace(old, new), path.stat().st_mode & 0o777)


def personalize(root, manifest, guids, name, host_key, comma_key, comma_fingerprint, gate=lambda: None):
  """Everything that differs between two disks made from one image. The image itself holds no key."""
  start = {p['number']: p['guid'] for p in manifest['partitions']}
  own = manifest['root']
  for relative, count in manifest['root_guid_in'].items():
    replace_once(root / relative, start[own], guids[own], count, gate)
  esp = manifest.get('esp')
  if esp:
    replace_once(root / 'etc/fstab', start[esp], guids[esp], gate=gate)
  folder = root / TARGET
  if (folder / 'host_key').exists():
    raise DiskError('image', 'already has a key')
  for path, data, mode in ((root / 'etc/machine-id', uuid.uuid4().hex + '\n', 0o444),
                           (folder / 'host_key', host_key, 0o600),
                           (folder / 'authorized_keys', f'restrict,pty,from="192.168.60.1,192.168.55.100" {comma_key}\n', 0o644),
                           (folder / 'identity', json.dumps({'board': name, 'user': USER, 'comma': comma_fingerprint}, sort_keys=True), 0o644)):
    gate()
    put(path, data, mode)


def as_comma():
  """The pairing must stay readable for the ordinary comma user."""
  from tools.jetlink.remote_support import comma_identity  # noqa: TID251
  return comma_identity()


def new_host_key():
  WORK.mkdir(mode=0o700, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=WORK) as folder:
    path = Path(folder) / 'key'
    run('ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-C', 'hl-jetson', '-f', str(path))
    return path.read_bytes(), path.with_suffix('.pub').read_text()


def room(state, owner=as_comma):
  """Before anything is erased. An SSD whose keys cannot be stored here would be of no use, and the old system gone."""
  try:
    with owner():
      folder = state / 'v3' / '.room'
      folder.mkdir(mode=0o700, parents=True, exist_ok=True)
      try:
        for number in range(10):  # More files than a registration has
          with (folder / str(number)).open('wb') as stream:
            stream.write(bytes(1 << 15))
            stream.flush()
            os.fsync(stream.fileno())
      finally:
        for path in list(folder.iterdir()):
          path.unlink()
        folder.rmdir()
  except OSError as error:
    raise DiskError('storage', error) from None


def register(state, name, host_public, disk, table, version, owner=as_comma):
  """Pair in advance. The keys on the disk and here were made for each other, so nobody has to type anything later."""
  from tools.jetlink import manage_jetson as management, v3_usb  # noqa: TID251
  host = management.public_key(' '.join(host_public.split()[:2]))
  with owner():
    folder = v3_usb.directory(state, name)
    comma = management.init_key(folder)
    receipt = {'format': 1, 'board': name, 'user': USER, 'comma': management.fingerprint(comma), 'host': host,
               'fingerprint': management.fingerprint(host)}
    management.private_json(folder / 'disk.json', {'size': disk['size'], 'model': disk['model'], 'table': table, 'version': version})
    (folder / 'known_hosts').write_text(management.ALIAS + ' ' + host + '\n')
    (folder / 'known_hosts').chmod(0o600)
    (folder / 'internet.enabled').touch(mode=0o600)
  return comma, receipt


def activate(state, name, receipt, owner=as_comma):
  """Right before the disk can boot. A folder without this file is not a registration."""
  from tools.jetlink import manage_jetson as management, v3_usb  # noqa: TID251
  with owner():
    management.private_json(v3_usb.directory(state, name) / 'config.json', receipt)


def sweep(state, owner=as_comma):
  """What an attempt left that lost power before its disk could boot."""
  from tools.jetlink import v3_usb  # noqa: TID251
  for name in v3_usb.names(state):
    if name not in v3_usb.BOARDS and not (v3_usb.directory(state, name) / 'config.json').exists():
      abandon(state, name, owner)


def forget(state, disk, table, owner=as_comma):
  """A finished disk was just erased, so its pairing is of no use any more. A copy of that SSD has the same table, and it may still be in
  a Jetson, so the keys only go to the end of the line. The last few stay."""
  from tools.jetlink import manage_jetson as management, v3_usb  # noqa: TID251
  with owner():
    for name in v3_usb.names(state):
      folder, old = v3_usb.directory(state, name), None
      with contextlib.suppress(OSError, ValueError):  # An unreadable one may belong to another SSD. It stays.
        old = management.read_json(folder / 'disk.json') if name not in v3_usb.BOARDS else None
      if isinstance(old, dict) and (old.get('table'), old.get('size')) == (table, disk['size']):
        (folder / v3_usb.ERASED).touch(mode=0o600)
    erased = [folder for folder in (v3_usb.directory(state, name) for name in v3_usb.names(state)) if (folder / v3_usb.ERASED).exists()]
    for folder in erased[ERASED_KEPT:]:
      for path in sorted(folder.iterdir()):
        path.unlink()
      folder.rmdir()


def finish(job, path, state):
  """Identity, file system check, and only then the partition table."""
  manifest, device = job.manifest, job.device
  job.gate()
  job.begin('setup')
  name = 'disk-' + uuid.uuid4().hex[:8]
  guids = {p['number']: str(uuid.uuid4()) for p in manifest['partitions']}
  table = str(uuid.uuid4())
  sweep(state)
  private, public = new_host_key()
  comma, receipt = register(state, name, public, job.disk, table, manifest['version'])
  growing = layout.validate(manifest['partitions'])
  bootable = False

  def ready():
    nonlocal bootable
    job.gate()
    activate(state, name, receipt)  # From here on the disk may boot, so the registration stays.
    bootable = True

  try:
    with mounted(device, path, growing['start'] * layout.SECTOR, manifest['root_size'], job.steady, job.still) as root:
      personalize(root, manifest, guids, name, private, comma, receipt['comma'], job.gate)
    add_firmware(job)
    device.flush()
    job.gate()
    job.begin('finish')
    head, tail = layout.build(manifest['partitions'], device.size, table, guids)
    job.steady(lambda: device.write_tables(head, tail, ready))
  except BaseException:
    if not bootable:  # Otherwise the Jetson may start from this disk, and this comma has to know it.
      abandon(state, name)
    raise
  return name


def add_firmware(job):
  """Before the partition table is there. Without the files, or with an image that is built in another way, the SSD stays as it was."""
  if job.updates is None:
    return
  paths, front = job.updates
  job.updates = None
  original = job.steady(lambda: firmware.launcher(job.device, job.manifest))  # Once: the last step writes over it.
  if original is not None:
    boot, spare = (offset for offset, _ in firmware.places(job.manifest))
    try:
      start = firmware.boot_volume(job.manifest, original, front, os.urandom(8))
      job.steady(lambda: job.device.place(spare, firmware.spare_volume(job.manifest, paths)))
    except ValueError as error:  # A file on the comma went bad since it was checked. The boot partition is still the one of the image.
      job.story.add('retry', detail=job_log.short(error))
    else:
      # The program last: it must never be there without the files. From here on nothing is left out any more, because half of a boot
      # partition starts nothing. It is in the memory already, and what goes wrong now is the SSD.
      job.steady(lambda: job.device.place(boot, start))
      job.updates = paths, front
  job.story.add('firmware', here=job.updates is not None)


def abandon(state, name, owner=as_comma):
  from tools.jetlink import v3_usb  # noqa: TID251
  with contextlib.suppress(OSError), owner():
    folder = v3_usb.directory(state, name)
    for path in sorted(folder.iterdir()):
      path.unlink()
    folder.rmdir()


def detach(disk, sys_root=SYS):
  """Let the drive finish and disappear, so that it can be unplugged. Not another one that took its place."""
  now = describe(disk['name'], sys_root)
  if now and now['session'] == disk['session']:
    with contextlib.suppress(OSError):
      (Path(sys_root) / 'block' / disk['name'] / 'device/delete').write_text('1\n')


# ---- Commands

def save_status(value):
  value = {**value, 'updated': time.monotonic(), 'pid': os.getpid()}
  temporary = STATUS.with_suffix(f'.{os.getpid()}')
  temporary.write_text(json.dumps(value))
  temporary.chmod(0o644)
  temporary.replace(STATUS)


def take_over():
  """The first report has the number of the starter, which is gone by now. What keeps the comma on looks for a live process."""
  with contextlib.suppress(OSError, ValueError, AttributeError):
    value = json.loads(STATUS.read_text())
    if value.get('state') == 'running':
      save_status(value)


def remember(value, owner=as_comma):
  """The status is in memory and gone after a restart of the comma. The page would then show an SSD without anything on it and
  no reason. None forgets it. Only for a job that has erased its SSD: another one says nothing about the SSD that waits."""
  path = STATE / LAST
  value = value and {**value, 'pid': os.getpid(), 'at': time.time()}  # noqa: TID251 - read after a restart
  with contextlib.suppress(OSError, LookupError), owner():  # Never a reason to stop the job
    if value is None:
      path.unlink(missing_ok=True)
    else:
      STATE.mkdir(mode=0o700, exist_ok=True)
      temporary = path.with_suffix('.tmp')
      with temporary.open('w') as stream:
        stream.write(json.dumps(value))
        stream.flush()
        os.fsync(stream.fileno())
      temporary.replace(path)
    folder = os.open(STATE, os.O_RDONLY)  # The power can go at any moment.
    try:
      os.fsync(folder)
    finally:
      os.close(folder)


def source_for(release):
  from openpilot.selfdrive.modeld.jetlink import orin_download as download
  store = image_store.Store(writer=image_store.SSD)

  def source():
    value = Source(release, lambda url: download._open(url, check=value.allowed), store)
    value.apart = source  # With its own check, also for the request after a redirect
    return value
  return source()


def look(sys_root=SYS):
  """Every USB disk with what it holds. Opens them for reading only."""
  found, release = [], load_release()
  for disk in disks(sys_root):
    entry = {key: disk[key] for key in ('name', 'vendor', 'model', 'size', 'speed', 'read_only')}
    try:
      device = Device('/dev/' + disk['name'], writable=False)
      try:
        head = device.read(0, layout.HEAD)
        holds = contents(head, release)
        table = layout.parse(head) if holds['jetson'] else None
        holds['firmware'] = firmware.report(device, table['partitions']) if table and table['sector'] == layout.SECTOR else None
      finally:
        device.close()
      entry.update(contents=holds, token=fingerprint(disk, head), busy=busy(disk['name'], sys_root=sys_root))
    except (DiskError, ValueError) as error:
      entry.update(error=str(error))
    found.append(entry)
  return found


def running():
  result = subprocess.run(['systemctl', 'is-active', '--quiet', UNIT], capture_output=True, timeout=20)
  return result.returncode == 0


def status():
  try:
    job = json.loads(STATUS.read_text())
  except (OSError, ValueError):
    job = None
  active = running()
  if job and job.get('state') in ('running', 'paused') and not active:
    job.update(state='error', code='stopped')
  # A look at the disk would only disturb the writer.
  release = load_release()
  return {'job': job, 'active': active, 'disks': [] if active else look(), 'car_off': car_off(), 'parked': car_parked(), 'network': network(),
          'image': release and {'version': release['version'], 'download': release.get('download'), 'smallest': release.get('smallest'),
                                'stored': image_store.Store().complete(release), 'firmware': firmware.wanting(image_store.Store())}}


def choose(name, token, sys_root=SYS):
  disk = describe(name, sys_root)
  if disk is None or not re.fullmatch(r'\d+-\d+', disk['session']):
    raise DiskError('not-usb')
  if disk['read_only']:
    raise DiskError('read-only')
  if busy(name, sys_root=sys_root):
    raise DiskError('busy')
  return disk


def start(body):
  name, token = str(body.get('disk')), str(body.get('token'))
  if not re.fullmatch('sd[a-z]{1,2}', name) or not re.fullmatch('[0-9a-f]{32}', token):
    raise DiskError('not-usb')
  release = load_release()
  if release is None:
    raise DiskError('image', 'not released')
  if body.get('version') != release['version']:  # What the owner agreed to download was another one.
    raise DiskError('version')
  if running():
    raise DiskError('running')
  if leaving():
    raise DiskError('leaving')
  in_p, asked = not car_off(), time.monotonic()
  if in_p:  # The page has told the owner that the driving programs stop.
    if body.get('in_p') is not True or not car_parked():
      raise DiskError('car')
    from openpilot.system.manager import parked
    if parked.stopped_for(parked.read_state()) is not None or compiling():
      raise DiskError('compiling')
  data = next((kind for kind in ('mobile', 'metered') if body.get(kind) is True), 'wifi')
  link = 'wifi' if image_store.Store().complete(release) else network()  # Nothing to download any more
  if link == 'none':
    raise DiskError('offline')
  if link in REFUSED[data]:  # It was another network when the page asked.
    raise DiskError(link)
  disk = choose(name, token)
  entry = next((d for d in look() if d['name'] == name), None)
  if not entry or entry.get('token') != token:
    raise DiskError('changed')
  if release.get('smallest') and disk['size'] < release['smallest']:
    raise DiskError('small')
  save_status({'state': 'running', 'stage': 'check', 'done': 0, 'total': 0, 'disk': {k: disk[k] for k in ('vendor', 'model', 'size')},
               'version': release['version'], 'in_p': in_p})
  comma_job.start(UNIT, sys.executable, '-B', str(Path(__file__).resolve()), 'run', name, token, data, str(asked) if in_p else 'off',
                  release['version'], properties=('TimeoutStopSec=120', 'KillMode=mixed'))
  return {'started': True}


def cancel():
  run('systemctl', 'stop', UNIT, timeout=150)
  # Here and not in the job: a comma that turns off stops the job the same way. What another job left stays.
  with contextlib.suppress(OSError, ValueError, KeyError, TypeError):
    if json.loads((STATE / LAST).read_text())['pid'] == json.loads(STATUS.read_text())['pid']:
      remember(None)
  return {'stopped': True}


@contextlib.contextmanager
def only_one():
  with LOCK.open('a') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    yield


def reported(error):
  """What the log says about an error, for others to read: never the words of a server, a device or a command."""
  cause = getattr(error, 'cause', error)
  chain = [frame for frame in traceback.extract_tb(error.__traceback__) if Path(frame.filename).parent == Path(__file__).parent]
  return {'detail': job_log.short(cause) if isinstance(cause, BaseException) else cause,
          'where': ' < '.join(f'{Path(frame.filename).name}:{frame.lineno} {frame.name}' for frame in reversed(chain[-3:]))}


def execute(name, token, data, in_p_at=None, version=None):
  """The transient service itself."""
  def report(value):
    save_status({**value, 'log': log.name})
  job, device, whole = None, None, False
  # In this order: a second one must not end the first one's request, and the car does not wait for the last lines of the log.
  with job_log.Log() as log, only_one(), Car(in_p_at is not None, in_p_at=in_p_at) as car:
    try:
      take_over()
      log.open(STATE, Path(__file__).parents[2])
      disk = describe(name) or {}
      # Without the name that the disk gives itself: some hold a serial number, and the owner sends the log to others.
      log.add('start', disk={k: disk.get(k) for k in ('size', 'usb', 'speed', 'port')}, version=version, in_p=car.in_p, data=data)
      limit = comma_job.limit()
      if limit is not None and limit < MEMORY:
        raise DiskError('memory', f'limit {limit >> 20} MB')
      release = load_release()
      if release is None or release['version'] != version:  # An update of the comma came between the yes and this.
        raise DiskError('version')
      disk = choose(name, token)
      path = '/dev/' + name
      device = Device(path, writable=True)
      disk = describe(name)  # Again, now that nothing else can get this name.
      if not disk or os.fstat(device.fd).st_rdev != os.makedev(*map(int, disk['number'].split(':'))):
        raise DiskError('changed')
      if fingerprint(disk, device.read(0, layout.HEAD)) != token:
        raise DiskError('changed')
      job = Job(disk, device, source_for(release), safe=car.ready, in_p=lambda: car.in_p, data=data, publish=report, story=log,
                erased=lambda table: forget(STATE, disk, table))

      def stop(*_):
        job.stopping = True
      signal.signal(signal.SIGTERM, stop)
      signal.signal(signal.SIGINT, stop)

      def cut():
        remember({'disk': {k: disk[k] for k in ('vendor', 'model', 'size')}, 'version': version, 'state': 'running', 'log': log.name})

      def enough():
        if lack := comma_job.lacking(MEMORY):
          raise DiskError('memory', lack)

      def prepared():
        room(STATE)
        if leaving():  # The last look, after everything that takes time
          raise DiskError('leaving')
      job.prepared, job.enough, job.begun = prepared, enough, cut
      job.prepare()
      job.write()
      job.verify()
      paired = finish(job, path, STATE)
      whole = True
      remember(None)
      device.close()
      detach(disk)
      image_store.Store().cancel()  # A download that still runs has no use any more.
      job.publish('done', force=True, paired=paired, firmware=job.updates is not None)
      if not image_store.Store().complete(release):  # Nobody asked for files that stay on the comma.
        firmware.drop(image_store.Store())
      log.add('done')
    except Cancelled:
      if device.written:  # Perhaps in the middle of the erasing
        cut()
      job.reason = None
      job.publish('cancelled', force=True)
      log.add('stopped', why=why())
    except Exception as error:
      untouched = device is None or not device.written
      code = error.code if isinstance(error, DiskError) else 'memory' if isinstance(error, MemoryError) and untouched else 'unexpected'
      if code == 'storage' and not untouched:  # Its words say that nothing was erased, and a part of the first table is gone.
        code = 'storage-late'
      detail = getattr(error, 'detail', None) or f'{type(error).__name__}: {error}'
      base = {'disk': None, 'version': None, 'stage': 'check', 'done': 0, 'total': 0}
      if job is not None:
        base = {'disk': {k: job.disk[k] for k in ('vendor', 'model', 'size')}, 'version': job.source.release['version'], 'stage': job.stage,
                'done': job.done, 'total': job.total}
      failed = {**base, 'state': 'error', 'code': code, 'detail': detail[-300:], 'log': log.name}
      if job is not None and device.written and not whole:
        remember(failed)
      save_status(failed)
      log.add('error', code=code, stage=base['stage'], done=base['done'], total=base['total'], **reported(error))
      raise SystemExit(1) from error
    finally:
      if device is not None:
        device.close()


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('action', choices=('status', 'start', 'cancel', 'run'))
  parser.add_argument('args', nargs='*')
  args = parser.parse_args()
  if os.geteuid() != 0:
    parser.error('Run as root')
  if args.action == 'run':
    if len(args.args) != 5:
      parser.error('run needs DISK TOKEN NETWORK CAR VERSION')
    execute(*args.args[:3], in_p_at=None if args.args[3] == 'off' else float(args.args[3]), version=args.args[4])
    return
  try:
    if args.action == 'status':
      result = status()
    elif args.action == 'cancel':
      result = cancel()
    else:
      result = start(json.loads(sys.stdin.read(4096) or '{}'))
    print(json.dumps({'ok': True, **result}))
  except DiskError as error:
    print(json.dumps({'ok': False, 'code': error.code, 'error': str(error)}))
    raise SystemExit(1) from None
  except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
    print(json.dumps({'ok': False, 'code': 'unexpected', 'error': f'{type(error).__name__}: {error}'[-300:]}))
    raise SystemExit(1) from None


if __name__ == '__main__':
  main()
