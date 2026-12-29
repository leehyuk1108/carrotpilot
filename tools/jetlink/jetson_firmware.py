"""What lets an SSD made by a comma raise the boot firmware of an old Orin Nano by itself (docs/jetson_firmware_ssd_20261229.md).

NVIDIA's two update files come from NVIDIA's own server, pinned by hash, and are not passed on by us. They go onto a partition of
the image that nothing uses, and a small program in front of the normal boot program (jetson_firmware/hlboot.c) hands them to the
UEFI of the Jetson when its firmware is too old. An SSD without all this works as before on every board with a newer firmware.
"""
from concurrent.futures import Future, wait
import contextlib
import hashlib
import json
from pathlib import Path
import struct
import tarfile
import threading

CONFIG = Path(__file__).with_name('jetson_firmware.json')
PROGRAM = Path(__file__).with_name('jetson_firmware') / 'hlboot.efi'
SPARE = 'esp_alt'  # The partition for the update files. No program and no firmware looks at it.
BOOT, LAUNCHER = 'EFI/BOOT/BOOTAA64.EFI', 'EFI/HL/LAUNCHER.EFI'
STATUS, DISK = 'EFI/HL/STATUS.TXT', 'EFI/HL/DISK.ID'
BLOCK, HISTORY = 512, 8  # The same as in decide.h and hlboot.c
SECTOR = 512
PAGE = 4096
LAUNCHER_MAX = 4 << 20
PROGRAM_MAX = 1 << 20
UNPACKED_MAX = 1 << 30
SLACK = 1 << 18  # One block more than was needed when the size was measured


def capsules(path=CONFIG):
  """In the form that image_store.Store keeps pieces of the image in."""
  config = json.loads(Path(path).read_text())
  return [{**capsule, 'packed_sha256': capsule['sha256'], 'packed_size': capsule['size'], 'suffix': 'cap'} for capsule in config['capsules']]


# ---- NVIDIA's packages

class _Blocks:
  """A file made of the blocks of a download."""

  def __init__(self, blocks):
    self.blocks, self.rest = iter(blocks), b''

  def read(self, size=-1):
    if not self.rest:
      self.rest = next(self.blocks, b'')
    data, self.rest = (self.rest, b'') if size < 0 else (self.rest[:size], self.rest[size:])
    return data

  def exactly(self, size):
    data = b''
    while len(data) < size:
      more = self.read(size - len(data))
      if not more:
        raise ValueError('Short package')
      data += more
    return data


def unpack(blocks, capsule):
  """The one file out of a Debian package while it is downloaded. What comes behind it is not downloaded at all. The caller checks
  the hash of the result."""
  import zstandard
  stream = _Blocks(blocks)
  if stream.exactly(8) != b'!<arch>\n':
    raise ValueError('Not a package')
  while True:
    head = stream.exactly(60)
    name, size = head[:16].decode('ascii', 'replace').strip().rstrip('/'), int(head[48:58])
    if name == 'data.tar.zst':
      break
    if size > 1 << 20:
      raise ValueError('Unexpected package')
    stream.exactly(size + size % 2)
  try:
    with zstandard.ZstdDecompressor().stream_reader(stream, read_size=1 << 17) as reader, tarfile.open(fileobj=reader, mode='r|') as archive:
      for entry in archive:
        if entry.offset > UNPACKED_MAX:
          break
        if entry.name.removeprefix('./') == capsule['member'] and entry.isreg() and entry.size == capsule['size']:
          source = archive.extractfile(entry)
          while block := source.read(1 << 18):
            yield block
          return
  except (tarfile.TarError, zstandard.ZstdError) as error:
    raise ValueError(f'Damaged package: {error}') from None
  raise ValueError('Not in the package')


def fetch(source, store, capsule, paced=lambda blocks: blocks):
  """Of a package that has changed, no more is read than of the right one: that is what the owner was told."""
  store.save(capsule, unpack(paced(source.stream(capsule['package'], capsule['download'] + SLACK)), capsule))


def fetch_apart(source, store, capsule, paced, going):
  """In a thread of its own, so that nothing a server does can hold up the caller. "going" is asked every second and ends the download by
  saying no. Returns the future of it. One that is not done then still has its unfinished file open for a while."""
  future = Future()

  def work():
    try:
      fetch(source, store, capsule, paced)
      future.set_result(None)
    except BaseException as error:  # For the one who asked
      future.set_exception(error)
  threading.Thread(target=work, daemon=True).start()
  try:
    while not wait([future], timeout=1).done and going():
      pass
  finally:
    if not future.done():
      source.halt = True
  return future


def drop(store):
  with contextlib.suppress(OSError):
    for capsule in capsules():
      store.path(capsule).unlink(missing_ok=True)


def wanting(store):
  """Bytes to download until both files are here."""
  return sum(capsule['download'] for capsule in capsules() if not store.has(capsule))


# ---- The file system of the two partitions. FAT32 with one sector per cluster, as in the image.

class Volume:
  """Read only, and only names of eight and three letters. "read" gets an offset and a size on the partition."""

  def __init__(self, read):
    self.read = read
    head = read(0, SECTOR)
    sector, self.per, reserved, fats = struct.unpack_from('<HBHB', head, 11)
    size, self.root = struct.unpack_from('<I', head, 36)[0], struct.unpack_from('<I', head, 44)[0]
    if head[510:512] != b'\x55\xaa' or sector != SECTOR or not self.per or fats != 2 or not 0 < size < 1 << 16 or head[82:87] != b'FAT32':
      raise ValueError('Not a FAT32 partition')
    self.fat, self.data, self.limit = reserved * SECTOR, (reserved + fats * size) * SECTOR, size * SECTOR // 4

  def chain(self, cluster, limit):
    """The content, by whole runs of clusters."""
    parts, step, total = [], self.per * SECTOR, 0
    while 2 <= cluster < 0x0ffffff8:
      if cluster >= self.limit or total >= limit:
        raise ValueError('Damaged file system')
      run = 1
      while True:
        following = struct.unpack('<I', self.read(self.fat + 4 * (cluster + run - 1), 4))[0] & 0x0fffffff
        if following != cluster + run or total + run * step >= limit:
          break
        run += 1
      parts.append(self.read(self.data + (cluster - 2) * step, run * step))
      total += run * step
      cluster = following
    return b''.join(parts)

  def file(self, path, limit=LAUNCHER_MAX):
    cluster, size, names = self.root, None, path.upper().split('/')
    for depth, name in enumerate(names):
      stem, _, suffix = name.partition('.')
      wanted, found = f'{stem:8}{suffix:3}'.encode(), None
      data = self.chain(cluster, 1 << 20)
      for at in range(0, len(data), 32):
        entry = data[at:at + 32]
        if entry[0] == 0:
          break
        if entry[:11] == wanted and entry[11] & 0x0f != 0x0f and bool(entry[11] & 0x10) == (depth < len(names) - 1):
          found = entry
          break
      if found is None:
        return None
      cluster, size = struct.unpack_from('<H', found, 20)[0] << 16 | struct.unpack_from('<H', found, 26)[0], struct.unpack_from('<I', found, 28)[0]
    if size > limit:
      raise ValueError('Too large')
    data = self.chain(cluster, limit + PAGE) if size else b''
    if len(data) < size:
      raise ValueError('Damaged file')
    return data[:size]


def _room(level, extra=0):
  """Sectors, folders included."""
  return -(-max(1, len(level) + extra) * 32 // SECTOR) + sum(
    _room(content, 2) if isinstance(content, dict) else -(-(content[1] if isinstance(content, tuple) else len(content)) // SECTOR)
    for content in level.values())


def _entry(name, attribute, first, length):
  stem, _, suffix = name.partition('.')
  if name not in ('.', '..') and (len(stem) > 8 or len(suffix) > 3 or name != name.upper()):
    raise ValueError('Not a short name')
  short = f'{name:11}' if name in ('.', '..') else f'{stem:8}{suffix:3}'
  date = (2026 - 1980) << 9 | 1 << 5 | 1
  return struct.pack('<11sBBBHHHHHHHI', short.encode(), attribute, 0, 0, 0, date, date, first >> 16, 0, date, first & 0xffff, length)


def _add(table, length):
  """The first cluster of a new run."""
  first, count = len(table), -(-length // SECTOR)
  table.extend(range(first + 1, first + count))
  table.append(0x0fffffff)
  return first


def _write(image, table, data, level, parent=None):
  """A folder with all that is in it. "data" is where cluster 2 is. Not inside of volume(): a function that calls itself there would keep
  the image in the memory of the comma until somebody looks for such things."""
  first = _add(table, max(1, len(level) + (0 if parent is None else 2)) * 32)
  rows = [] if parent is None else [_entry('.', 0x10, first, 0), _entry('..', 0x10, parent, 0)]
  for name, content in level.items():
    if isinstance(content, dict):
      rows.append(_entry(name, 0x10, _write(image, table, data, content, 0 if parent is None else first), 0))
      continue
    fill, length = content if isinstance(content, tuple) else (None, len(content))
    start = _add(table, length) if length else 0
    offset = data + (start - 2) * SECTOR if length else 0
    with memoryview(image)[offset:offset + length] as view:
      if fill is None:
        view[:] = content
      else:
        fill(view)
    rows.append(_entry(name, 0x20, start, length))
  at, packed = data + (first - 2) * SECTOR, b''.join(rows)
  image[at:at + len(packed)] = packed
  return first


def volume(files, size, serial):
  """A partition of this size with these files: {path: bytes, or (a function that fills a memoryview, its size)}.
  Only its first part comes back. Behind that nothing is in use, whatever is there."""
  sectors, reserved, fats = size // SECTOR, 32, 2
  fat = 1
  while (sectors - reserved - fats * fat + 2) * 4 > fat * SECTOR:
    fat += 1
  data, clusters = reserved + fats * fat, sectors - reserved - fats * fat
  if clusters < 65525:
    raise ValueError('Too small for FAT32')
  tree = {}
  for path, content in files.items():
    *folders, name = path.split('/')
    level = tree
    for folder in folders:
      level = level.setdefault(folder, {})
    level[name] = content
  used = _room(tree)
  if used > clusters:
    raise ValueError('No room')
  image, table = bytearray(-(-(data + used) * SECTOR // PAGE) * PAGE), [0x0ffffff8, 0x0fffffff]
  root = _write(image, table, data * SECTOR, tree)
  head = bytearray(SECTOR)
  head[:11] = b'\xeb\x58\x90HLPILOT '
  struct.pack_into('<HBHBHHBHHHII', head, 11, SECTOR, 1, reserved, fats, 0, 0, 0xf8, 0, 32, 64, 0, sectors)
  struct.pack_into('<IHHIHH', head, 36, fat, 0, 0, root, 1, 6)
  struct.pack_into('<BBBI11s8s', head, 64, 0x80, 0, 0x29, serial & 0xffffffff, b'NO NAME    ', b'FAT32   ')
  head[510:512] = b'\x55\xaa'
  information = bytearray(SECTOR)
  struct.pack_into('<I', information, 0, 0x41615252)
  struct.pack_into('<III', information, 484, 0x61417272, clusters + 2 - len(table), len(table))
  information[510:512] = b'\x55\xaa'
  for at in (0, 6):
    image[at * SECTOR:(at + 1) * SECTOR] = head
    image[(at + 1) * SECTOR:(at + 2) * SECTOR] = information
  packed = struct.pack(f'<{len(table)}I', *table)
  for copy in range(fats):
    at = (reserved + copy * fat) * SECTOR
    image[at:at + len(packed)] = packed
  return image


# ---- The SSD

def partition(rows, name=None, number=None):
  return next((row for row in rows if (row['name'] == name if name else row['number'] == number)), None)


def aligned(device, start):
  """Small reads for Volume. A disk is only read by whole pages, and mostly the same one again."""
  last = (None, b'')

  def read(offset, size):
    nonlocal last
    first, end = (start + offset) // PAGE * PAGE, -(-(start + offset + size) // PAGE) * PAGE
    if last[0] != (first, end):
      last = (first, end), bytes(device.read(first, end - first))
    return last[1][start + offset - first:start + offset - first + size]
  return read


def arm_program(data):
  if not data or data[:2] != b'MZ' or len(data) < 64:
    return False
  at = struct.unpack_from('<I', data, 60)[0]
  return data[at:at + 6] == b'PE\0\0\x64\xaa'


def program():
  """The one in front of NVIDIA's boot program, or None when this comma does not have it as it was built."""
  with contextlib.suppress(OSError, UnicodeError):
    with PROGRAM.open('rb') as stream:
      data = stream.read(PROGRAM_MAX + 1)
    if arm_program(data) and hashlib.sha256(data).hexdigest() == PROGRAM.with_suffix('.sha256').read_text().strip():
      return data
  return None


def places(manifest):
  """(offset, size) of the boot partition and of the one for the update files, or None when the image has no such places."""
  found = partition(manifest['partitions'], number=manifest.get('esp')), partition(manifest['partitions'], name=SPARE)
  if not all(found) or any(row['end'] == 'grow' for row in found):
    return None
  return [(row['start'] * SECTOR, (row['end'] + 1 - row['start']) * SECTOR) for row in found]


def launcher(device, manifest):
  """NVIDIA's boot program out of the image that was just written, or None when it is not where every image so far had it."""
  where = places(manifest)
  if where is None:
    return None
  try:
    data = Volume(aligned(device, where[0][0])).file(BOOT)
  except (ValueError, IndexError, struct.error):
    return None
  return data if arm_program(data) else None


def filler(path, capsule):
  """Straight from the file into the partition: 40 MB in between would be too much."""
  def fill(view):
    try:
      with open(path, 'rb') as stream:
        good = stream.readinto(view) == len(view) and hashlib.sha256(view).hexdigest() == capsule['sha256']
    except OSError as error:
      raise ValueError(f'Unreadable update file: {error}') from None
    if not good:
      raise ValueError('Damaged update file')
  return fill


def spare_volume(manifest, paths):
  """Of the partition for the update files. ValueError: one of them is damaged or gone."""
  return volume({'HL/' + capsule['file']: (filler(path, capsule), capsule['size']) for capsule, path in zip(capsules(), paths, strict=True)},
                places(manifest)[1][1], 0)


def boot_volume(manifest, original, front, disk_id):
  """Of the boot partition, with "front" from program() before the "original" from launcher()."""
  return volume({BOOT: front, LAUNCHER: original, STATUS: b' ' * (BLOCK * HISTORY), DISK: disk_id}, places(manifest)[0][1],
                int.from_bytes(disk_id[:4], 'little'))


# ---- What the Jetson left on the SSD

def parse(block):
  text = bytes(block).decode('ascii', 'replace')
  if not text.startswith('HL1\n') or '\nend\n' not in text:
    return None
  value = dict(line.split('=', 1) for line in text.split('\nend\n')[0].split('\n')[1:] if '=' in line)
  return {key: value.get(key, '')[:40] for key in ('state', 'reason', 'firmware', 'board', 'target', 'try', 'last', 'program')}


def report(device, partitions, esp_type='c12a7328-f81f-11d2-ba4b-00a0c93ec93b'):
  """What the last Jetson with this SSD said about its firmware. None for an SSD without the program, and without "last" when no
  Jetson has started it yet."""
  boot = next((row for row in partitions if row['type'].lower() == esp_type), None)
  if boot is None:
    return None
  with contextlib.suppress(OSError, ValueError, struct.error, IndexError):
    data = Volume(aligned(device, boot['start'] * SECTOR)).file(STATUS, BLOCK * HISTORY)
    if data is not None and len(data) == BLOCK * HISTORY:
      entries = [entry for entry in (parse(data[at:at + BLOCK]) for at in range(0, len(data), BLOCK)) if entry]
      return {'last': entries[0] if entries else None, 'earlier': entries[1:]}
  return None
