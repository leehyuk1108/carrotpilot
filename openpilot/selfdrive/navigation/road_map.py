"""The Korean road map of the driving model's navigation input (local_roads.py), downloaded once from our public release.

Without it mapsd falls back to a Mapbox key or comma's hosted map, and most commas have neither. The file is made from
OpenStreetMap (ODbL, © OpenStreetMap contributors); its hash is fixed here, so a new map is a new version of this file.
"""
import hashlib
import http.client
import json
import os
import shutil
import stat
import threading
import time
import urllib.request

from openpilot.selfdrive.navigation.local_roads import KOREA_ROADS

VERSION = '2026-12-22'
SIZE = 81551863
SHA256 = 'f731b9b367f17fc59705f0de072a5e8571202809dcf39b298a9ea2759e0145c3'
URL = 'https://github.com/leehyuk1108/carrotpilot/releases/download/road-map-kr-20261222/kr-roads.pmtiles'

BLOCK = 1 << 18
SPARE, SPARE_PERCENT = 3 << 30, 8  # below 7 % openpilot does not engage, as tools/jetlink/image_download.py
DRIVING_RATE = 2e6  # bytes per second
CHECK_SECONDS = 20.
RETRY_SECONDS = 60.


class Stopped(Exception):
  pass


class RoadMap:
  """One download at a time, in a thread of its own. The request survives a restart; a partial file is continued."""

  def __init__(self, path=KOREA_ROADS, *, network, driving, automatic, opener=urllib.request.urlopen, space=shutil.disk_usage,
               clock=time.monotonic, sleep=time.sleep):
    self.path, self.part, self.request_path = path, path.with_suffix('.part'), path.with_suffix('.request')
    self.network, self.driving, self.automatic, self.opener = network, driving, automatic, opener
    self.space, self.clock, self.sleep = space, clock, sleep
    self.done, self.reason, self.running, self.link = 0, None, False, None
    self.link_time = self.retry_at = -1e9
    self.by_itself = True  # until the owner cancels it or a file arrives damaged: not again before the next restart
    self.wake = threading.Event()

  # ---- What is there

  def installed(self):
    """'ready' for this version, 'other' for another file (it is used as well), else None."""
    try:
      st = os.lstat(self.path)
    except OSError:
      return None
    return None if not stat.S_ISREG(st.st_mode) else 'ready' if st.st_size == SIZE else 'other'

  def request(self):
    """What the owner asked for: {'mobile': whether the car's data may be used}, or None."""
    try:
      value = json.loads(self.request_path.read_text())
      return {'mobile': value.get('mobile') is True}
    except (OSError, ValueError, AttributeError):
      return None

  def ask(self, mobile=False):
    self.path.parent.mkdir(parents=True, exist_ok=True)
    self.request_path.write_text(json.dumps({'mobile': mobile is True}))
    self.reason, self.link_time, self.retry_at = None, -1e9, -1e9
    self.wake.set()

  def cancel(self):
    self.by_itself, self.reason = False, None
    self.request_path.unlink(missing_ok=True)
    if not self.running:
      self.part.unlink(missing_ok=True)

  def connection(self):
    if self.clock() - self.link_time >= 10:
      self.link, self.link_time = self.network(), self.clock()
    return self.link

  def status(self):
    have, asked = self.installed(), self.request()
    state = 'ready' if have == 'ready' else 'downloading' if self.running else 'waiting' if asked else 'missing'
    return {'state': state, 'reason': None if state == 'ready' else self.reason, 'installed': have is not None, 'done': self.done, 'size': SIZE,
            'version': VERSION, 'mobile': bool(asked and asked['mobile']), 'network': None if state == 'ready' else self.connection()}

  # ---- Getting it

  def allowed(self):
    """None when the download may use this network now, else why not."""
    if self.installed() == 'ready':
      return 'ready'
    asked = self.request()
    if asked is None and (not self.by_itself or not self.automatic() or self.driving() or self.connection() != 'wifi'):
      return 'idle'  # by itself only in Wi-Fi, parked, and for a driving model that reads the map
    link = self.connection()
    if link == 'none':
      return 'offline'
    if link != 'wifi' and not (asked and asked['mobile']):
      return 'wifi'
    space = self.space(self.path.parent if self.path.parent.exists() else self.path.parent.parent)
    return 'space' if space.free - SIZE < max(SPARE, space.total * SPARE_PERCENT // 100) else None

  def step(self):
    """Returns after the download, or at once when there is nothing to do."""
    if self.clock() < self.retry_at:
      return
    why = self.allowed()
    if why is not None:
      if why == 'ready':
        self.request_path.unlink(missing_ok=True)
      elif why != 'idle':
        self.reason = why
      return
    self.running, self.reason = True, None
    try:
      self.download()
    except Stopped:
      pass
    except ValueError:  # Not again by itself: every try costs the whole file.
      self.request_path.unlink(missing_ok=True)
      self.part.unlink(missing_ok=True)
      self.by_itself, self.reason = False, 'damaged'
    except (OSError, http.client.HTTPException):  # The network, urllib's errors as well
      self.reason, self.retry_at = 'server', self.clock() + RETRY_SECONDS
    finally:
      self.running = False
      if self.request() is None and not self.by_itself:  # cancelled meanwhile
        self.part.unlink(missing_ok=True)
        self.reason = 'damaged' if self.reason == 'damaged' else None

  def run(self):
    while True:
      try:
        self.step()
      except Exception:
        self.reason, self.retry_at = 'server', self.clock() + RETRY_SECONDS
      self.wake.wait(CHECK_SECONDS)
      self.wake.clear()

  def download(self):
    self.path.parent.mkdir(parents=True, exist_ok=True)
    self.done = self.part.stat().st_size if self.part.exists() else 0
    if self.done > SIZE:
      self.part.unlink()
      self.done = 0
    if self.done < SIZE:
      self.receive()
    digest = hashlib.sha256()
    with self.part.open('rb') as stream:
      while block := stream.read(BLOCK):
        digest.update(block)
    if self.part.stat().st_size != SIZE or digest.hexdigest() != SHA256:
      raise ValueError('Damaged road map')
    with self.part.open('rb') as stream:
      os.fsync(stream.fileno())
    os.replace(self.part, self.path)
    self.request_path.unlink(missing_ok=True)
    self.reason = None

  def receive(self):
    request = urllib.request.Request(URL, headers={'Range': f'bytes={self.done}-'} if self.done else {})
    with self.opener(request, timeout=30) as response:
      if self.done and response.status != 206:
        self.done = 0  # the whole file again
      looked, slow, due = self.clock(), self.driving(), self.clock()
      with self.part.open('ab' if self.done else 'wb') as out:
        while block := response.read(BLOCK):
          if self.done + len(block) > SIZE:
            raise ValueError('Oversized road map')
          out.write(block)
          self.done += len(block)
          now = self.clock()
          if now - looked >= 1:
            looked, slow = now, self.driving()
            if self.allowed() is not None:
              raise Stopped
          if slow:
            due = max(due, now - 1) + len(block) / DRIVING_RATE
            if due > now:
              self.sleep(due - now)
    if self.done < SIZE:
      raise OSError('Short reply')
