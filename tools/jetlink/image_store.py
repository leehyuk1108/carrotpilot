"""The Jetson image kept on the comma, downloaded ahead of time so that making the SSD needs no network.

The owner asks once. request.json is that yes. It survives a power cut, and the manager runs the download
(openpilot/selfdrive/carrot/jetson_image.py) for as long as it exists, also while driving. Every piece is stored under its
own hash and only after that was checked, so starting again fetches just what is missing.
"""
import contextlib
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import time
import uuid

from tools.jetlink import jetson_firmware as firmware  # noqa: TID251 - top-level JetLink tools

FOLDER = Path('/data/media/0/hl-jetson-image')
STATUS = Path('/dev/shm/hl-jetson-image.json')
REQUEST, COMPLETE, MANIFEST = 'request.json', 'complete.json', 'manifest.json'
PIECE = re.compile(r'[0-9a-f]{64}\.(zst|cap)')  # .cap: the boot firmware files (jetson_firmware.py), which are no part of the image
# The download and the SSD job can want the same piece at the same time, so each has its own name for unfinished files.
DOWNLOAD, SSD = '.part', '.disk.part'
UNFINISHED = {DOWNLOAD: re.compile(r'[0-9a-f]{64}\.part|manifest\.json\.part|(request|complete)\.json\.\d+\.tmp'),
              SSD: re.compile(r'[0-9a-f]{64}\.disk\.part')}
STALE = 45  # Longer than one connection attempt
SPARE = 3 << 30  # Leave this much free. The deleter of the drive logs makes room long before that,
SPARE_PERCENT = 8  # but there may be none left to delete, and below 7 % openpilot does not engage.


def settle(folder):
  """Without this a file may be there under its old name, or not at all, when the power goes right after it was renamed."""
  with contextlib.suppress(OSError):
    number = os.open(folder, os.O_RDONLY)
    try:
      os.fsync(number)
    finally:
      os.close(number)


def write_json(path, value):
  temporary = path.with_name(f'{path.name}.{os.getpid()}.tmp')
  with temporary.open('w') as stream:
    json.dump(value, stream)
    stream.flush()
    os.fsync(stream.fileno())
  temporary.replace(path)
  settle(path.parent)


def read_json(path):
  try:
    value = json.loads(path.read_text())
    return value if isinstance(value, dict) else None
  except (OSError, ValueError):
    return None


class Store:
  def __init__(self, folder=None, writer=DOWNLOAD):
    self.folder, self.writer = Path(folder or FOLDER), writer
    self.known = {}  # Whether a copy is right, as far as this process has read or written it itself.
    self.strict = False  # The SSD job: only copies that are known to be right count as being here.

  # -- What is here

  def path(self, piece):
    return self.folder / f'{piece["packed_sha256"]}.{piece.get("suffix", "zst")}'

  def has(self, piece):
    known = self.known.get(piece['packed_sha256'])
    if known is False or self.strict and not known:
      return False
    try:
      return self.path(piece).stat().st_size == piece['packed_size']
    except FileNotFoundError:
      return False
    except OSError:  # Its size cannot be told. This must stay cheap, see unreachable().
      return bool(known)

  def unreachable(self, pieces):
    """Copies whose size cannot be told, so that has() goes by what was read before."""
    found = set()
    for piece in pieces:
      try:
        self.path(piece).stat()
      except FileNotFoundError:
        pass
      except OSError:
        found.add(piece['packed_sha256'])
    return found

  def read(self, piece):
    return self.path(piece).read_bytes()

  def drop(self, piece):
    """A damaged copy. Without it the image is not complete."""
    self.known[piece['packed_sha256']] = False
    try:
      self.path(piece).unlink(missing_ok=True)
    except OSError:  # The web page must not call the image complete either.
      with contextlib.suppress(OSError):
        (self.folder / COMPLETE).unlink()

  def manifest(self, release):
    with contextlib.suppress(OSError):
      data = (self.folder / MANIFEST).read_bytes()
      if hashlib.sha256(data).hexdigest() == release['manifest']:
        return data
    return None

  def pieces(self, release):
    """What this release consists of, each file once. None before its list is here."""
    data = self.manifest(release)
    return None if data is None else list({piece['packed_sha256']: piece for piece in json.loads(data)['pieces']}.values())

  def complete(self, release):
    value = read_json(self.folder / COMPLETE)
    if not release or not value or value.get('manifest') != release['manifest']:
      return False
    pieces = self.pieces(release)
    return pieces is not None and all(self.has(piece) for piece in pieces)

  def size(self, release):
    """Of this release. Pieces that only an older one had do not count."""
    return sum(piece['packed_size'] for piece in self.pieces(release) or () if self.has(piece))

  def used(self):
    """What "Delete" gives back, older releases included."""
    total = 0
    with contextlib.suppress(OSError):
      for entry in os.scandir(self.folder):
        if PIECE.fullmatch(entry.name):
          with contextlib.suppress(OSError):
            total += entry.stat().st_size
    return total

  # -- Filling it

  def full(self, size, space=shutil.disk_usage):
    """Whether this much more would leave too little for everything else on the comma."""
    space = space(self.folder)
    return space.free - size < max(SPARE, space.total * SPARE_PERCENT // 100)

  def save_manifest(self, data):
    temporary = self.folder / f'{MANIFEST}.part'
    self._write(temporary, [data])
    temporary.replace(self.folder / MANIFEST)
    settle(self.folder)

  def save(self, piece, blocks):
    """Straight to the file: a piece can have 32 MB, and this runs beside the driving models."""
    temporary, digest, size = self.path(piece).with_suffix(self.writer), hashlib.sha256(), 0

    def checked():
      nonlocal size
      for block in blocks:
        digest.update(block)
        size += len(block)
        yield block
    try:
      self._write(temporary, checked())
      if size != piece['packed_size'] or digest.hexdigest() != piece['packed_sha256']:
        raise ValueError('Damaged piece')
      temporary.replace(self.path(piece))
      settle(self.folder)
      self.known[piece['packed_sha256']] = True
    except BaseException:  # Also when the manager ends this in the middle: after "Delete" nothing may stay behind.
      with contextlib.suppress(OSError):
        temporary.unlink()
      raise

  @staticmethod
  def _write(path, blocks):
    with path.open('wb') as stream:
      if os.geteuid() == 0:  # The SSD job. The folder belongs to the comma user.
        owner = path.parent.stat()
        os.fchown(stream.fileno(), owner.st_uid, owner.st_gid)
      for block in blocks:
        stream.write(block)
      stream.flush()
      os.fsync(stream.fileno())  # The power of the comma may end with the drive.
      if hasattr(os, 'posix_fadvise'):  # Nobody reads it again soon. Leave the memory to the others.
        os.posix_fadvise(stream.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)

  def right(self, piece, pause=lambda size: None):
    digest, name = hashlib.sha256(), piece['packed_sha256']
    try:
      with self.path(piece).open('rb') as stream:
        while block := stream.read(1 << 20):
          digest.update(block)
          pause(len(block))
        if hasattr(os, 'posix_fadvise'):
          os.posix_fadvise(stream.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
    except OSError:
      digest = None
    self.known[name] = digest is not None and digest.hexdigest() == name  # Also when it was right before
    return self.known[name]

  def tidy(self, pieces=None, writers=None):
    """Its own unfinished files, and with a list also the pieces that only an older image had."""
    unfinished = [UNFINISHED[writer] for writer in writers or (self.writer,)]
    keep = None if pieces is None else {self.path(piece).name for piece in pieces}
    for path in list(self.folder.iterdir()) if self.folder.is_dir() else ():
      if any(names.fullmatch(path.name) for names in unfinished) or (keep is not None and PIECE.fullmatch(path.name) and path.name not in keep):
        with contextlib.suppress(OSError):
          path.unlink()

  # -- The owner's wish

  def request(self):
    return read_json(self.folder / REQUEST) or {}

  def wanted(self, release=None):
    """With a release: whether the yes was for this one. Another one can be another 3.7 GB over LTE."""
    return (self.folder / REQUEST).exists() and (release is None or self.request().get('manifest') == release['manifest'])

  def ask(self, release, firmware=0):
    """"firmware": the bytes that the page has named for the boot firmware files. Only that much of them comes over LTE."""
    self.folder.mkdir(mode=0o755, parents=True, exist_ok=True)
    write_json(self.folder / REQUEST, {'format': 1, 'id': uuid.uuid4().hex, 'version': release['version'], 'manifest': release['manifest'],
                                      'firmware': firmware})

  def cancel(self):
    with contextlib.suppress(FileNotFoundError):
      (self.folder / REQUEST).unlink()

  def seal(self, release):
    """Everything of the image is here and right. An SSD can be made from it now, also while this goes on with other files."""
    write_json(self.folder / COMPLETE, {'version': release['version'], 'manifest': release['manifest']})

  def spend(self, request):
    """The one try over LTE for the boot firmware files begins. Whatever happens to it, they only come over Wi-Fi from then on."""
    spent = {**request, 'firmware': 0}
    if self.request() == request:
      write_json(self.folder / REQUEST, spent)
    return spent

  def delete(self):
    self.cancel()
    for name in (COMPLETE, MANIFEST):
      with contextlib.suppress(FileNotFoundError):
        (self.folder / name).unlink()
    self.tidy([], UNFINISHED)


def report(release, store=None, status=None, now=None):
  """For the web page. The download may not run yet, or be gone after a restart of the comma."""
  if release is None:
    return None
  store, now = store or Store(), time.monotonic() if now is None else now
  more = firmware.wanting(store)  # Not in "total": the image is complete without them
  if store.complete(release):
    return {'state': 'done', 'version': release['version'], 'done': store.size(release), 'total': release.get('download'), 'stored': store.used(),
            'firmware': more, 'getting': more > 0 and store.wanted(release)}
  if not store.wanted(release):
    return {'state': 'none', 'version': release['version'], 'done': store.size(release), 'total': release.get('download'), 'stored': store.used(),
            'firmware': more}
  live = read_json(status or STATUS)
  if live and 0 <= now - live.get('updated', -1e9) < STALE and live.get('request') == store.request().get('id'):  # Not of one that was deleted
    return {key: live.get(key) for key in ('state', 'version', 'done', 'total', 'rate', 'reason')}
  return {'state': 'running', 'version': release['version'], 'done': store.size(release), 'total': release.get('download'), 'rate': None, 'reason': None}
