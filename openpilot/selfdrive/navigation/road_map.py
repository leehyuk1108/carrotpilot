"""The Korean road map of the driving model's navigation input (local_roads.py), downloaded once from our public release.

Without it mapsd falls back to comma's hosted map, which most commas may not read. The file is made from
OpenStreetMap (ODbL, © OpenStreetMap contributors); its hash is fixed here, so a new map is a new version of this file.
"""
import contextlib
import hashlib
import http.client
import json
import os
import re
import shutil
import stat
import threading
import time
import urllib.error
import urllib.request
import zlib

from openpilot.selfdrive.navigation.local_roads import KOREA_ROADS, LocalTiles
from openpilot.selfdrive.navigation.pmtiles import PMTiles

VERSION = '2026-12-22'
SIZE = 81551863
SHA256 = 'f731b9b367f17fc59705f0de072a5e8571202809dcf39b298a9ea2759e0145c3'
URL = 'https://github.com/leehyuk1108/carrotpilot/releases/download/road-map-kr-20261222/kr-roads.pmtiles'

DATE = r'\d{4}-\d\d-\d\d'  # a VERSION
BLOCK, SYNC = 1 << 18, 8 << 20
KEPT, KEPT_PERCENT = 5 << 30, 30  # below either system/loggerd/deleter.py deletes the oldest drives
DRIVES = 1 << 30  # and this much on top for the drives recorded meanwhile
SPARE, SPARE_PERCENT = 3 << 30, 8  # below 7 % openpilot does not engage, as tools/jetlink/image_download.py
DRIVING_RATE = 2e6  # bytes per second
CHECK_SECONDS = 20.
LINK_SECONDS = 10.
RETRY_SECONDS, RETRY_MOST = 60., 1800.
# What the owner agreed to pay for, and the networks that goes with: guessed may be the hotspot of a phone
LINES = {'free': ('wifi',), 'wifi': ('wifi', 'guessed'), 'mobile': ('wifi', 'guessed', 'metered', 'mobile')}


class Stopped(Exception):
  """The download may not go on. args[0]: why, or nothing when the owner's wish is another one by now."""


class StartsOver(Exception):
  """The server does not continue the file, and the owner agreed to pay for it once."""


class Unreadable(OSError):
  """A block of the file does not come back from the disk."""


def read_json(path):
  """{} when there is none or it makes no sense. OSError: the disk did not say, which is not the same (E04)."""
  try:
    value = json.loads(path.read_text())
  except (FileNotFoundError, ValueError):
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
    layers = PMTiles(tiles).layers()
    return layers is None or 'roads' in layers
  except (ValueError, EOFError, zlib.error):
    return False
  finally:
    tiles.close()


class RoadMap:
  """One download at a time, in a thread of its own. What the owner asked for survives a restart; a partial file is continued.

  Every press is a new job. A download belongs to the job it began for and stops at the next block when there is a newer one;
  the lock keeps a press from coming between its last look and the file taking its place (Codex review 2026-12-25 R04).

  By itself it comes only while parked, on a Wi-Fi known to be free, for a driving model that reads the map, with enough room
  that no drive is deleted for it, and where there is no other file. The owner may have it in a drive, over a phone's hotspot
  or mobile data, in place of the oldest drives and of the file that is there, and is told about each on the page. The request
  says which of them the owner agreed to; when one more is needed by the time it comes, it waits and the page asks (reviews
  B01, B02, B04, C01-C04). What the disk does not say is never taken for "nothing there" (D01, E04)."""

  def __init__(self, path=KOREA_ROADS, *, network, driving, automatic, route=lambda: None, opener=urllib.request.urlopen,
               space=shutil.disk_usage, clock=time.monotonic, sleep=time.sleep):
    self.path, self.part = path, path.with_suffix(f'.{VERSION}.part')
    self.request_path, self.checked_path = path.with_suffix('.request'), path.with_suffix('.checked')
    self.aside = path.with_suffix('.moved-by-openpilot')  # it is put back or deleted: no name an owner would give a copy
    self.network, self.route, self.driving, self.automatic, self.opener = network, route, driving, automatic, opener
    self.space, self.clock, self.sleep = space, clock, sleep
    self.lock, self.wake = threading.Lock(), threading.Event()
    self.life = os.urandom(4).hex()  # with the job it tells one press from another across a restart as well
    self.job, self.running, self.asked = 0, None, {}
    self.reason, self.fails, self.retry_at = None, 0, -1e9
    self.note, self.unread, self.check_at = {}, None, -1e9  # what check() found, and the file it could not read
    self.shown_link, self.shown_time = None, -1e9  # for the page only
    self.done = 0
    with contextlib.suppress(OSError):
      self.done = self.part_size()

  # ---- What is there

  def part_size(self):
    try:
      return self.part.stat().st_size
    except FileNotFoundError:
      return 0

  def file(self, path=None):
    """What tells one file from another without reading it. None: no file, []: not a regular one, ['?']: the disk does not say."""
    try:
      st = os.lstat(path or self.path)
    except FileNotFoundError:
      return None
    except OSError:
      return ['?']
    return [st.st_ino, st.st_size, st.st_mtime_ns] if stat.S_ISREG(st.st_mode) else []

  def installed(self):
    return self.kind(self.file())

  def kind(self, file):
    """ready (this version), older (one of ours), other (somebody else's, it is used as well), broken, unchecked or None."""
    if not file:
      return file if file is None else 'broken'  # local_roads.py follows no link either
    checked = self.note
    if checked.get('file') != file:
      with contextlib.suppress(OSError):
        checked = read_json(self.checked_path)
    if checked.get('file') != file:
      return 'unchecked'
    kind = str(checked.get('kind'))
    return 'ready' if kind == VERSION else kind if kind in ('other', 'broken') else 'older' if re.fullmatch(DATE, kind) else 'unchecked'

  def check(self):
    """Read the file once: its size alone does not tell what it is."""
    file = self.file()
    if file is None:  # taken away since
      return
    if len(file) != 3:
      raise OSError('Unreadable folder')
    ours = file[1] == SIZE and self.digest(self.path) == SHA256
    kind = VERSION if ours else 'other' if readable(self.path) else 'broken'
    if self.file() == file:
      self.note = {'file': file, 'kind': kind}  # a disk that takes no note does not have the file read again and again
      save_json(self.checked_path, self.note)

  def digest(self, path, look=lambda: None):
    digest, looked, slow = hashlib.sha256(), self.clock(), self.driving()
    with path.open('rb') as stream:
      while True:
        try:
          block = stream.read(4 * BLOCK)
        except OSError as error:
          raise Unreadable(*error.args) from error
        if not block:
          break
        digest.update(block)
        if self.clock() - looked >= 1:
          look()
          looked, slow = self.clock(), self.driving()
        if slow:
          self.sleep(.02)
    return digest.hexdigest()

  # ---- What the owner wants

  def request(self, value=None):
    """None when it was not asked for, else what the owner agreed to for this map: the 'line' to pay for, the oldest 'drives',
    and the 'file' it replaces. again: the server did not continue what came. value: the request file, when it was read already."""
    value = read_json(self.request_path) if value is None else value
    if not value or 'declined' in value:
      return None
    agreed = value if value.get('version') == VERSION else {}
    line = agreed.get('line')
    return {'line': line if isinstance(line, str) and line in LINES else 'free', 'drives': agreed.get('drives') is True,
            'again': agreed.get('again') is True, 'file': agreed.get('file')}

  def seen(self, file):
    """What the page shows and a press answers: the version on offer, what is there, which file that is, and the last press. A
    press that arrives late, or twice, is none for what has become of it since (E03)."""
    return VERSION, self.kind(file), None if file is None else '-'.join(map(str, file)) or 'link', f'{self.life}-{self.job}'

  def ask(self, line='free', drives=False, seen=None):
    """seen: as the page had it from seen(). False: something of it is another by now, nothing is done."""
    if line not in LINES:
      raise ValueError('Unknown line')
    with self.lock:
      file, last = self.file(), self.request()
      if file == ['?']:
        raise OSError('Unreadable folder')  # nobody can say what this would replace
      if seen is not None and seen != self.seen(file):
        return False
      save_json(self.request_path, {'version': VERSION, 'line': line, 'drives': drives is True, 'file': file})
      self.job += 1
      if last and last['again']:  # the server does not continue what came, and the owner knows
        self.part.unlink(missing_ok=True)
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
    have, value = self.installed(), read_json(self.request_path)
    asked = self.request(value)
    if have == 'ready' or asked is not None:
      return None if have == 'ready' else asked
    by_itself = have in (None, 'older') and value.get('declined') != VERSION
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
    if not asked:  # by itself
      return self.no_room(asked) if link == 'wifi' else 'idle'
    if link == 'none':
      return 'offline'
    if link not in LINES[asked['line']]:
      return 'again' if asked['again'] else 'hotspot' if link == 'guessed' else 'wifi'
    return self.no_room(asked)

  def no_room(self, asked):
    """Why the rest of the map may not be written, or None."""
    left, total = self.room()
    drives = max(KEPT, total * KEPT_PERCENT // 100)
    if not asked:
      return None if left >= drives + DRIVES else 'idle'
    if left < max(SPARE, total * SPARE_PERCENT // 100):
      return 'space'
    return 'drives' if left < drives and not asked['drives'] else None

  def status(self):
    if self.installed() != 'ready' and self.clock() - self.shown_time >= LINK_SECONDS:
      self.shown_link, self.shown_time = self.network(), self.clock()  # takes its time: the rest is looked at afterwards
    with self.lock:
      file, asked, running = self.file(), self.request(), self.running is not None and self.running == self.job
      version, have, shown, job = self.seen(file)
      unread = have == 'unchecked' and self.unread == file
      state = 'ready' if have == 'ready' else 'downloading' if running else 'checking' if have == 'unchecked' and not unread else \
              'waiting' if asked else 'missing'
      return {'state': state, 'reason': None if state == 'ready' else self.reason, 'installed': have, 'done': min(self.done, SIZE), 'size': SIZE,
              'version': version, 'file': shown, 'job': job, 'line': asked and asked['line'],
              'network': None if state == 'ready' else self.shown_link, 'deletes_drives': state != 'ready' and self.deletes_drives()}

  # ---- Getting it

  def step(self):
    """Returns after the download, or at once when there is nothing to do."""
    self.put_back()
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
    try:
      part = self.file(self.part)
      if self.part_size() > SIZE or (part and len(part) == 3 and part == self.file()):  # the same as the map in place: not to be written to
        self.part.unlink()
      self.done = have = self.part_size()
      asked = self.wanted()
    except OSError:
      return  # what came or what was agreed to is not known: the next look may tell
    if asked is None:
      if self.installed() == 'ready':
        self.forget(job)
      return
    try:
      why = self.why_not(None if have == SIZE else self.network())
    except OSError:
      return
    with self.lock:  # a press since then has the word
      if self.job != job:
        return
      if why is not None:
        self.reason = self.reason if why == 'idle' else why
        return
      self.running, self.reason, self.asked = job, None, asked
    try:
      if have < SIZE:
        self.receive(job)
      self.install(job)
    except Stopped as stop:
      self.ends(job, *(reason for reason in stop.args if reason != 'idle'))
    except StartsOver:
      with self.lock:
        if self.job == job:  # what came stays: a free Wi-Fi may continue it yet, and the next yes is one to the whole file
          self.starts_over(again=True)
          self.job, self.reason = self.job + 1, 'again'  # the last yes is used up
    except ValueError:  # Not again by itself, after a restart either: every try costs the whole file.
      with self.lock:
        if self.job == job:
          save_json(self.request_path, {'declined': VERSION})
          self.part.unlink(missing_ok=True)
          self.job, self.done, self.reason = self.job + 1, 0, 'damaged'
    except (OSError, http.client.HTTPException):  # The network, urllib's errors as well
      self.fails = 1 if self.done > have else self.fails + 1
      self.ends(job, 'server', min(RETRY_SECONDS * 2 ** min(self.fails - 1, 9), RETRY_MOST))
    finally:
      self.running = None

  def ends(self, job, reason=None, wait=0.):
    with self.lock:
      if self.job == job:
        self.reason, self.retry_at = reason, self.clock() + wait if wait else -1e9

  def starts_over(self, again=False):
    """What came is lost: a line that may cost money was agreed to for one time (reviews B04, C04). Saved before any of it goes.
    again: it is still there, and goes with the next yes. Not so what comes from here on, or what the server continues after all."""
    if self.asked:
      self.asked = {**self.asked, 'line': 'free', 'again': again}
      save_json(self.request_path, {**self.asked, 'version': VERSION})

  def forget(self, job):
    """The map is here: the request has been met."""
    with self.lock:
      if self.job != job or not (self.request_path.exists() or self.part.exists()):
        return
      self.request_path.unlink(missing_ok=True)
      self.part.unlink(missing_ok=True)
    sync_folder(self.path.parent)

  def run(self):
    with contextlib.suppress(OSError):
      for old in self.path.parent.glob(f'{self.path.stem}.*.part'):
        if old != self.part and re.fullmatch(rf'{re.escape(self.path.stem)}\.{DATE}\.part', old.name):  # others are not ours (C05, E01)
          old.unlink()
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
    try:
      response = self.opener(request, timeout=30)
    except urllib.error.HTTPError as error:
      if not have or error.code != 416:
        raise
      error.close()
      self.refused(job)
    with response:
      # Opening took its time: the network, the car and the owner's wish are looked at again.
      route, link, linked = self.route(), self.network(), self.clock()
      self.go_on(job, link)
      over = have and response.status != 206
      if over and link != 'wifi':
        raise StartsOver
      with self.lock:  # cancel() takes the file away; it is not made again after that
        if self.job != job:
          raise Stopped
        if over:
          self.starts_over()
          have = 0
        elif have and self.asked.get('again'):
          self.starts_over()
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
          if (why := self.no_room(self.asked)) is not None:  # before it is written: a drive may have filled the disk meanwhile (C01)
            raise Stopped(why)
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

  def refused(self, job):
    """416: the server has no such place in its file. On a free Wi-Fi the next try is from the start, elsewhere the owner is asked."""
    link = self.network()
    self.go_on(job, link)
    if link != 'wifi':
      raise StartsOver
    with self.lock:
      if self.job != job:
        raise Stopped
      self.starts_over()
      self.part.unlink(missing_ok=True)
      self.done = 0
    raise OSError('The server does not continue the file')

  def install(self, job):
    self.go_on(job)
    with self.part.open('rb') as stream:
      os.fsync(stream.fileno())
      if hasattr(os, 'posix_fadvise'):  # what is read next comes from the disk: a write that failed there looks fine in memory
        os.posix_fadvise(stream.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
    try:
      ours = self.digest(self.part, lambda: self.go_on(job)) == SHA256 and self.part_size() == SIZE
    except Unreadable:  # it would be the same at every try
      ours = False
    if not ours:
      raise ValueError('Damaged road map')
    with self.lock:
      if self.job != job:
        raise Stopped
      why = self.why_not(None)
      if why is not None:
        raise Stopped(why)
      self.note = {'file': self.place(), 'kind': VERSION}
      self.done, self.reason, self.fails = SIZE, None, 0
    # The slow writes hold up no press. The map before the request goes: at worst it is looked at once more.
    sync_folder(self.path.parent)
    save_json(self.checked_path, self.note)
    self.forget(job)

  def place(self):
    """Nothing is lost that the owner has not agreed to: the file there is moved aside and only then looked at, and an empty place
    is taken only if it still is empty (C02, E02). Returns what tells the new file: by now another one may be there."""
    file, new, changed = self.file(), self.file(self.part), 'changed' if self.asked else 'idle'
    if file is not None and (file == ['?'] or not (self.kind(file) == 'older' or (self.asked and file == self.asked['file']))):
      raise Stopped(changed)
    if len(new) != 3:
      raise OSError('Unreadable folder')
    left = self.file(self.aside)
    if left == ['?']:
      raise OSError('Unreadable folder')
    if left is not None:  # put_back() could not, as when another file came to its place: nobody agreed to lose this one now
      os.rename(self.aside, self.path.with_suffix(f'.{time.time_ns()}.kept'))
    if file is not None:
      os.rename(self.path, self.aside)
      if self.file(self.aside) != file:
        self.put_back()
        raise Stopped(changed)
    try:
      os.link(self.part, self.path)
    except FileExistsError:
      raise Stopped(changed) from None
    except OSError:
      self.put_back()
      raise
    self.part.unlink()
    self.aside.unlink(missing_ok=True)
    return new

  def put_back(self):
    """The map that was moved aside, when no new one took its place: the power went in between, or it was not the one agreed to."""
    with contextlib.suppress(OSError):
      if os.path.lexists(self.aside):
        file = self.file()
        if file is None:
          os.link(self.aside, self.path, follow_symlinks=False)
          self.aside.unlink()
        elif self.kind(file) == 'ready' or (len(file) == 3 and file == self.file(self.aside)):  # ['?'] is like no other
          self.aside.unlink()
