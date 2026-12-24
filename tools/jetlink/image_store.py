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
import time

FOLDER = Path('/data/media/0/hl-jetson-image')
STATUS = Path('/dev/shm/hl-jetson-image.json')
REQUEST, COMPLETE, MANIFEST = 'request.json', 'complete.json', 'manifest.json'
PIECE = re.compile(r'([0-9a-f]{64})\.zst')
STALE = 45  # Longer than one connection attempt


def write_json(path, value):
  temporary = path.with_name(f'{path.name}.{os.getpid()}.tmp')
  with temporary.open('w') as stream:
    json.dump(value, stream)
    stream.flush()
    os.fsync(stream.fileno())
  temporary.replace(path)


def read_json(path):
  try:
    value = json.loads(path.read_text())
    return value if isinstance(value, dict) else None
  except (OSError, ValueError):
    return None


class Store:
  def __init__(self, folder=None):
    self.folder = Path(folder or FOLDER)

  # -- What is here

  def path(self, piece):
    return self.folder / f'{piece["packed_sha256"]}.zst'

  def has(self, piece):
    try:
      return self.path(piece).stat().st_size == piece['packed_size']
    except OSError:
      return False

  def read(self, piece):
    return self.path(piece).read_bytes()

  def drop(self, piece):
    """A damaged copy. Without it the image is not complete any more."""
    for path in (self.folder / COMPLETE, self.path(piece)):
      with contextlib.suppress(OSError):
        path.unlink()

  def manifest(self, release):
    with contextlib.suppress(OSError):
      data = (self.folder / MANIFEST).read_bytes()
      if hashlib.sha256(data).hexdigest() == release['manifest']:
        return data
    return None

  def complete(self, release):
    value = read_json(self.folder / COMPLETE)
    return bool(release and value and value.get('manifest') == release['manifest'] and self.manifest(release) is not None)

  def size(self):
    total = 0
    with contextlib.suppress(OSError):
      for entry in os.scandir(self.folder):
        if PIECE.fullmatch(entry.name):
          with contextlib.suppress(OSError):
            total += entry.stat().st_size
    return total

  # -- Filling it

  def save_manifest(self, data):
    temporary = self.folder / f'{MANIFEST}.part'
    self._write(temporary, [data])
    temporary.replace(self.folder / MANIFEST)

  def save(self, piece, blocks):
    """Straight to the file: a piece can have 32 MB, and this runs beside the driving models."""
    temporary, digest, size = self.path(piece).with_suffix('.part'), hashlib.sha256(), 0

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
    except BaseException:  # Also when the manager ends this in the middle: after "Delete" nothing may stay behind.
      with contextlib.suppress(OSError):
        temporary.unlink()
      raise

  @staticmethod
  def _write(path, blocks):
    with path.open('wb') as stream:
      for block in blocks:
        stream.write(block)
      stream.flush()
      os.fsync(stream.fileno())  # The power of the comma may end with the drive.
      if hasattr(os, 'posix_fadvise'):  # Nobody reads it again soon. Leave the memory to the others.
        os.posix_fadvise(stream.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)

  def right(self, piece, pause=lambda size: None):
    digest = hashlib.sha256()
    try:
      with self.path(piece).open('rb') as stream:
        while block := stream.read(1 << 20):
          digest.update(block)
          pause(len(block))
        if hasattr(os, 'posix_fadvise'):
          os.posix_fadvise(stream.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
    except OSError:
      return False
    return digest.hexdigest() == piece['packed_sha256']

  def tidy(self, pieces=None):
    """Unfinished files, and with a list also the pieces that only an older image had."""
    keep = None if pieces is None else {self.path(piece).name for piece in pieces}
    for path in list(self.folder.iterdir()) if self.folder.is_dir() else ():
      if path.suffix in ('.part', '.tmp') or (keep is not None and PIECE.fullmatch(path.name) and path.name not in keep):
        with contextlib.suppress(OSError):
          path.unlink()

  # -- The owner's wish

  def wanted(self):
    return (self.folder / REQUEST).exists()

  def ask(self):
    self.folder.mkdir(mode=0o755, parents=True, exist_ok=True)
    write_json(self.folder / REQUEST, {'format': 1})

  def cancel(self):
    with contextlib.suppress(FileNotFoundError):
      (self.folder / REQUEST).unlink()

  def finish(self, release):
    write_json(self.folder / COMPLETE, {'version': release['version'], 'manifest': release['manifest']})
    self.cancel()

  def delete(self):
    self.cancel()
    for name in (COMPLETE, MANIFEST):
      with contextlib.suppress(FileNotFoundError):
        (self.folder / name).unlink()
    self.tidy([])


def report(release, store=None, status=None, now=None):
  """For the web page. The download may not run yet, or be gone after a restart of the comma."""
  if release is None:
    return None
  store, now = store or Store(), time.monotonic() if now is None else now
  if store.complete(release):
    return {'state': 'done', 'version': release['version'], 'done': store.size(), 'total': release.get('download')}
  if not store.wanted():
    return {'state': 'none', 'version': release['version'], 'done': store.size(), 'total': release.get('download')}
  live = read_json(status or STATUS)
  if live and 0 <= now - live.get('updated', -1e9) < STALE:
    return {key: live.get(key) for key in ('state', 'version', 'done', 'total', 'rate', 'reason')}
  return {'state': 'running', 'version': release['version'], 'done': store.size(), 'total': release.get('download'), 'rate': None, 'reason': None}
