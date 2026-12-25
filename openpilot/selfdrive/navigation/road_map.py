"""The Korean road map of the driving model's navigation input (local_roads.py), downloaded once from our public release.

Without it mapsd falls back to a Mapbox key or comma's hosted map, and most commas have neither. The file is made from
OpenStreetMap (ODbL, © OpenStreetMap contributors); its hash is fixed here, so a new map is a new version of this file.
"""
import contextlib
import hashlib
import http.client
import json
import os
import shutil
import stat
import threading
import time
import urllib.request
import zlib

from openpilot.selfdrive.navigation.local_roads import KOREA_ROADS, LocalTiles
from openpilot.selfdrive.navigation.pmtiles import PMTiles

VERSION = '2026-12-22'
SIZE = 81551863
SHA256 = 'f731b9b367f17fc59705f0de072a5e8571202809dcf39b298a9ea2759e0145c3'
URL = 'https://github.com/leehyuk1108/carrotpilot/releases/download/road-map-kr-20261222/kr-roads.pmtiles'

BLOCK, SYNC = 1 << 18, 8 << 20
KEPT, KEPT_PERCENT = 5 << 30, 30  # below either system/loggerd/deleter.py deletes the oldest drives
DRIVES = 1 << 30  # and this much on top for the drives recorded meanwhile
SPARE, SPARE_PERCENT = 3 << 30, 8  # below 7 % openpilot does not engage, as tools/jetlink/image_download.py
DRIVING_RATE = 2e6  # bytes per second
CHECK_SECONDS = 20.
LINK_SECONDS = 10.
RETRY_SECONDS, RETRY_MOST = 60., 1800.


class Stopped(Exception):
  """The download may not go on. args[0]: why, or nothing when the owner's wish is another one by now."""


class StartsOver(Exception):
  """The server does not continue the file, and the owner agreed to send it over mobile data once."""


def read_json(path):
  try:
    value = json.loads(path.read_text())
  except (OSError, ValueError):
    return {}
  return value if isinstance(value, dict) else {}


def sync_folder(folder):
  """A disk that cannot do it has the new file all the same; the power would have to go as well to bring the last one back."""
  try:
    fd = os.open(folder, os.O_RDONLY)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)
  except OSError:
    pass


def save_json(path, value):
  """The old file or the new one, also when the disk is full or the power goes."""
  path.parent.mkdir(parents=True, exist_ok=True)
  new = path.with_name(path.name + '.new')
  with new.open('w') as out:
    json.dump(value, out)
    out.flush()
    os.fsync(out.fileno())
  os.replace(new, path)
  sync_folder(path.parent)


def readable(path):
  """OSError: the disk did not say, which is not the file's fault."""
  try:
    tiles = LocalTiles(path)
  except ValueError:
    return False
  try:
    PMTiles(tiles)
    return True
  except (ValueError, EOFError, zlib.error):
    return False
  finally:
    tiles.close()


class RoadMap:
  """One download at a time, in a thread of its own. What the owner asked for survives a restart; a partial file is continued.

  Every press is a new job. A download belongs to the job it began for and stops at the next block when there is a newer one;
  the lock keeps a press from coming between its last look and the file taking its place (Codex review 2026-12-25 R04).

  By itself it comes only while parked, on a Wi-Fi known to be free, for a driving model that reads the map, with enough room
  that no drive is deleted for it, and where there is no other file. The owner may have it in a drive, over mobile data, in
  place of the oldest drives and of the file that is there, and is told about each on the page. The request says which of them
  the owner agreed to; when one more is needed by the time it comes, it waits and the page asks (reviews B01, B02, B04)."""

  def __init__(self, path=KOREA_ROADS, *, network, driving, automatic, route=lambda: None, opener=urllib.request.urlopen,
               space=shutil.disk_usage, clock=time.monotonic, sleep=time.sleep):
    self.path, self.part = path, path.with_suffix(f'.{VERSION}.part')
    self.request_path, self.checked_path = path.with_suffix('.request'), path.with_suffix('.checked')
    self.network, self.route, self.driving, self.automatic, self.opener = network, route, driving, automatic, opener
    self.space, self.clock, self.sleep = space, clock, sleep
    self.lock, self.wake = threading.Lock(), threading.Event()
    self.job, self.running = 0, None
    self.reason, self.fails, self.retry_at = None, 0, -1e9
    self.note, self.unread, self.check_at = {}, None, -1e9  # what check() found, and the file it could not read
    self.shown_link, self.shown_time = None, -1e9  # for the page only
    self.done = self.part_size()

  # ---- What is there

  def part_size(self):
    try:
      return self.part.stat().st_size
    except OSError:
      return 0

  def file(self):
    """What tells one file from another without reading it. None: no file, []: not a regular one."""
    try:
      st = os.lstat(self.path)
    except OSError:
      return None
    return [st.st_ino, st.st_size, st.st_mtime_ns] if stat.S_ISREG(st.st_mode) else []

  def installed(self):
    """ready (this version), older (one of ours), other (somebody else's, it is used as well), broken, unchecked or None."""
    file = self.file()
    if not file:
      return file if file is None else 'broken'  # local_roads.py follows no link either
    checked = self.note if self.note.get('file') == file else read_json(self.checked_path)
    if checked.get('file') != file:
      return 'unchecked'
    kind = checked.get('kind')
    return 'ready' if kind == VERSION else kind if kind in ('other', 'broken') else 'older'

  def check(self):
    """Read the file once: its size alone does not tell what it is."""
    file = self.file()
    ours = file[1] == SIZE and self.digest(self.path) == SHA256
    kind = VERSION if ours else 'other' if readable(self.path) else 'broken'
    if self.file() == file:
      self.note = {'file': file, 'kind': kind}  # a disk that takes no note does not have the file read again and again
      save_json(self.checked_path, self.note)

  def digest(self, path, look=lambda: None):
    digest, looked, slow = hashlib.sha256(), self.clock(), self.driving()
    with path.open('rb') as stream:
      while block := stream.read(4 * BLOCK):
        digest.update(block)
        if self.clock() - looked >= 1:
          look()
          looked, slow = self.clock(), self.driving()
        if slow:
          self.sleep(.02)
    return digest.hexdigest()

  # ---- What the owner wants

  def request(self):
    """None when it was not asked for, else what the owner agreed to for this map: 'mobile' data, the oldest 'drives', and the
    'file' it replaces. again: it has to come from the start, which was not agreed to over mobile data."""
    value = read_json(self.request_path)
    if not value or 'declined' in value:
      return None
    agreed = value if value.get('version') == VERSION else {}
    return {**{name: agreed.get(name) is True for name in ('mobile', 'drives', 'again')}, 'file': agreed.get('file')}

  def ask(self, mobile=False, drives=False, seen=None):
    """seen: (version, installed) as the page showed them. False: it is another map or another file by now, nothing is done."""
    with self.lock:
      if seen is not None and seen != (VERSION, self.installed()):
        return False
      save_json(self.request_path, {'version': VERSION, 'mobile': mobile is True, 'drives': drives is True, 'file': self.file()})
      self.job += 1
      self.reason, self.fails, self.retry_at = None, 0, -1e9
    self.wake.set()
    return True

  def cancel(self):
    with self.lock:
      save_json(self.request_path, {'declined': VERSION})
      self.job += 1
      self.part.unlink(missing_ok=True)
      self.done, self.reason = 0, None

  def wanted(self):
    """The owner's request, {} for one that comes by itself, or None."""
    have, asked = self.installed(), self.request()
    if have == 'ready' or asked is not None:
      return None if have == 'ready' else asked
    by_itself = have in (None, 'older') and read_json(self.request_path).get('declined') != VERSION
    return {} if by_itself and self.automatic() and not self.driving() else None

  def held(self, asked):
    """Another file is there than the one the owner agreed to replace, or one came where there was none."""
    return self.installed() not in (None, 'older') and self.file() != asked['file']

  def room(self):
    """(free space with the whole map here, the space of the disk)"""
    space = self.space(self.path.parent if self.path.parent.exists() else self.path.parent.parent)
    return space.free - (SIZE - self.done), space.total

  def deletes_drives(self):
    left, total = self.room()
    return left < max(KEPT, total * KEPT_PERCENT // 100)

  def why_not(self, link):
    """None when the download may go on now, else why not. link: the network at hand, None when no byte is missing."""
    asked = self.wanted()
    if asked is None:
      return 'idle'
    if asked and self.held(asked):
      return 'changed'
    if link is None:
      return None
    left, total = self.room()
    if not asked:  # by itself
      return None if link == 'wifi' and left >= max(KEPT, total * KEPT_PERCENT // 100) + DRIVES else 'idle'
    if link == 'none':
      return 'offline'
    if link not in ('wifi', 'guessed') and not asked['mobile']:
      return 'again' if asked['again'] else 'wifi'
    if left < max(SPARE, total * SPARE_PERCENT // 100):
      return 'space'
    return 'drives' if self.deletes_drives() and not asked['drives'] else None

  def status(self):
    if self.installed() != 'ready' and self.clock() - self.shown_time >= LINK_SECONDS:
      self.shown_link, self.shown_time = self.network(), self.clock()  # takes its time: the rest is looked at afterwards
    with self.lock:
      have, asked, running = self.installed(), self.request(), self.running is not None and self.running == self.job
      unread = have == 'unchecked' and self.unread == self.file()
      state = 'ready' if have == 'ready' else 'downloading' if running else 'checking' if have == 'unchecked' and not unread else \
              'waiting' if asked else 'missing'
      return {'state': state, 'reason': None if state == 'ready' else self.reason, 'installed': have, 'done': min(self.done, SIZE), 'size': SIZE,
              'version': VERSION, 'mobile': bool(asked and asked['mobile']), 'network': None if state == 'ready' else self.shown_link,
              'deletes_drives': state != 'ready' and self.deletes_drives()}

  # ---- Getting it

  def step(self):
    """Returns after the download, or at once when there is nothing to do."""
    file = self.file()
    if self.installed() == 'unchecked' and (file != self.unread or self.clock() >= self.check_at):
      try:
        self.check()
        self.unread = None
      except OSError:
        self.unread, self.check_at = file, self.clock() + RETRY_MOST
    if self.clock() < self.retry_at:
      return
    job = self.job
    if self.running is None and self.part_size() > SIZE:
      self.part.unlink()
    self.done = have = self.part_size()
    if self.wanted() is None:
      if self.installed() == 'ready':
        self.forget(job)
      return
    why = self.why_not(None if have == SIZE else self.network())
    with self.lock:  # a press since then has the word
      if self.job != job:
        return
      if why is not None:
        self.reason = self.reason if why == 'idle' else why
        return
      self.running, self.reason = job, None
    try:
      if have < SIZE:
        self.receive(job)
      self.install(job)
    except Stopped as stop:
      self.ends(job, *(reason for reason in stop.args if reason != 'idle'))
    except StartsOver:
      with self.lock:
        if self.job == job:
          self.starts_over()
          self.part.unlink(missing_ok=True)
          self.done, self.reason = 0, 'again'
    except ValueError:  # Not again by itself, after a restart either: every try costs the whole file.
      with self.lock:
        if self.job == job:
          save_json(self.request_path, {'declined': VERSION})
          self.part.unlink(missing_ok=True)
          self.done, self.reason = 0, 'damaged'
    except (OSError, http.client.HTTPException):  # The network, urllib's errors as well
      self.fails = 1 if self.done > have else self.fails + 1
      self.ends(job, 'server', min(RETRY_SECONDS * 2 ** (self.fails - 1), RETRY_MOST))
    finally:
      self.running = None

  def ends(self, job, reason=None, wait=0.):
    with self.lock:
      if self.job == job:
        self.reason, self.retry_at = reason, self.clock() + wait if wait else -1e9

  def starts_over(self):
    """What came is lost: mobile data was agreed to for one time (review B04). Saved before any of it goes."""
    asked = self.request()
    if asked is not None:
      save_json(self.request_path, {**asked, 'version': VERSION, 'mobile': False, 'again': True})

  def forget(self, job):
    """The map is here: the request has been met."""
    with self.lock:
      if self.job == job and self.request_path.exists():
        self.request_path.unlink()
        sync_folder(self.path.parent)

  def run(self):
    with contextlib.suppress(OSError):
      for old in self.path.parent.glob(f'{self.path.stem}.*.part'):
        if old != self.part:
          old.unlink()  # of an older map
    while True:
      try:
        self.step()
      except Exception:
        self.reason, self.retry_at = 'server', self.clock() + RETRY_SECONDS
      self.wake.wait(CHECK_SECONDS)
      self.wake.clear()

  def go_on(self, job, link=None):
    if self.job != job:
      raise Stopped
    why = self.why_not(link)
    if self.job != job:
      raise Stopped
    if why is not None:
      raise Stopped(why)

  def receive(self, job):
    have, request = self.done, urllib.request.Request(URL)
    if have:
      request.add_header('Range', f'bytes={have}-')
    with self.opener(request, timeout=30) as response:
      # Opening took its time: the network, the car and the owner's wish are looked at again.
      route, link, linked = self.route(), self.network(), self.clock()
      self.go_on(job, link)
      over = have and response.status != 206
      if over and link not in ('wifi', 'guessed'):
        raise StartsOver
      with self.lock:  # cancel() takes the file away; it is not made again after that
        if self.job != job:
          raise Stopped
        if over:
          self.starts_over()
          have = 0
        self.part.parent.mkdir(parents=True, exist_ok=True)
        out = self.part.open('ab' if have else 'wb')
        self.done = have
      with out:
        slow, looked, due, unsaved = self.driving(), self.clock(), self.clock(), 0
        while block := response.read(BLOCK):
          if self.job != job:
            raise Stopped
          if self.done + len(block) > SIZE:
            raise ValueError('Oversized road map')
          out.write(block)
          self.done += len(block)
          unsaved += len(block)
          if unsaved >= SYNC:  # a little at a time, instead of 80 MB at the end
            out.flush()
            os.fsync(out.fileno())
            unsaved = 0
          now = self.clock()
          if now - looked >= 1:
            looked, slow = now, self.driving()
            if self.route() != route or now - linked >= LINK_SECONDS:
              route, link, linked = self.route(), self.network(), now
            self.go_on(job, link)
          if slow:
            due = max(due, now - 1) + len(block) / DRIVING_RATE
            if due > now:
              self.sleep(due - now)
    if self.done < SIZE:
      raise OSError('Short reply')

  def install(self, job):
    self.go_on(job)
    if self.digest(self.part, lambda: self.go_on(job)) != SHA256 or self.part_size() != SIZE:
      raise ValueError('Damaged road map')
    with self.part.open('rb') as stream:
      os.fsync(stream.fileno())
    with self.lock:
      if self.job != job:
        raise Stopped
      why = self.why_not(None)
      if why is not None:
        raise Stopped(why)
      os.replace(self.part, self.path)
      sync_folder(self.path.parent)  # the map before the request goes: at worst it is looked at once more
      self.note = {'file': self.file(), 'kind': VERSION}
      save_json(self.checked_path, self.note)
      self.request_path.unlink(missing_ok=True)
      sync_folder(self.path.parent)
      self.done, self.reason, self.fails = SIZE, None, 0
