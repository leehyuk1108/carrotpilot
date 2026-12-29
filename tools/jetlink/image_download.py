"""Fill the image store in the background. Runs as the comma user, also in a drive, so it stays small, slow and last in line."""
import contextlib
import os
from pathlib import Path
import shutil
import subprocess
import time

from openpilot.common.swaglog import cloudlog
from tools.jetlink import image_store, jetson_disk as disk, jetson_firmware as firmware  # noqa: TID251 - top-level JetLink tools

FIRMWARE_LIMIT = 20 * 60  # For the boot firmware files, which the image does not wait for any longer
DRIVING_RATE = 2e6  # Bytes per second. LTE rarely gets there, and nothing else has to wait for a fast hotspot.


def driving():
  """Unknown counts as driving."""
  from openpilot.system.manager.parked import read_state
  state = read_state()
  return not (state and state.get('allowed'))


def disk_job(status=None, proc=Path('/proc')):
  """The SSD is being written right now. It downloads what is missing by itself."""
  value = image_store.read_json(status or disk.STATUS)
  return bool(value and value.get('state') in ('running', 'paused') and value.get('pid') and (proc / str(value['pid'])).exists())


class Stopped(Exception):
  """The owner does not want it any more."""


class Download:
  def __init__(self, release, source, store, *, publish=lambda value: None, link=disk.network, driving=driving, busy=disk_job,
               space=shutil.disk_usage, clock=time.monotonic, sleep=time.sleep):
    self.release, self.source, self.store, self.publish_to = release, source, store, publish
    self.link, self.driving, self.busy, self.space, self.clock, self.sleep = link, driving, busy, space, clock, sleep
    self.done, self.total, self.reason, self.rate, self.samples = 0, release.get('download') or 0, None, None, []
    self.slow, self.looked, self.published, self.due = True, -1e9, -1e9, 0.
    self.request = store.request()

  def publish(self, force=False):
    now = self.clock()
    if force or now - self.published >= 1:
      self.published = now
      self.publish_to({'state': 'paused' if self.reason else 'running', 'reason': self.reason, 'version': self.release['version'],
                       'request': self.request.get('id'),
                       'done': self.done, 'total': self.total, 'rate': None if self.reason else self.rate})

  def wait(self, reason, seconds):
    self.reason, self.rate, self.samples = reason, None, []
    for _ in range(seconds):
      self.check()
      self.publish(force=True)
      self.sleep(1)

  def check(self):
    """Another request can be for another version."""
    if not self.store.wanted(self.release) or self.store.request() != self.request:
      raise Stopped

  def full(self, size):
    return self.store.full(size, self.space)

  def pace(self, size):
    """After every block. In a drive the next one waits if this one came faster than the limit."""
    self.check()
    now = self.clock()
    if now - self.looked >= .5:  # As often as the manager writes it
      self.looked, self.slow = now, self.driving()
    if self.slow:
      self.due = max(self.due, now - 1) + size / DRIVING_RATE
      if self.due > now:
        self.sleep(self.due - now)

  def blocks(self, piece):
    for block in self.source.blocks(self.store.path(piece).name, piece['packed_size']):
      self.pace(len(block))
      self.done += len(block)
      now = self.clock()
      self.samples = [s for s in self.samples if now - s[0] < 20] + [(now, self.done)]
      if now > self.samples[0][0]:
        self.rate = (self.done - self.samples[0][1]) / (now - self.samples[0][0])
      self.publish()
      yield block

  def fetch(self, piece):
    before = self.done
    try:
      self.store.save(piece, self.blocks(piece))
    except BaseException:  # Also a complete one that turned out to be wrong
      self.done = before
      raise

  def patiently(self, work, room=0):
    """Until it worked. There is no hurry, and the comma may be without a network for days."""
    delay = 5
    while True:
      self.check()
      if self.busy():
        self.wait('disk', 10)
        continue
      if room and self.full(room):
        firmware.drop(self.store)  # The image is of use without them.
        if self.full(room):
          self.wait('space', 30)
          continue
      try:
        value = work()
      except disk.NETWORK_ERRORS:
        self.wait('offline' if self.link() == 'none' else 'server', delay)
        delay = min(delay * 2, 60)
        continue
      self.reason = None
      return value

  def manifest(self):
    data = self.store.manifest(self.release)
    if data is None:
      data = self.source.get(image_store.MANIFEST, disk.MANIFEST_MAX)
      disk.check_manifest(data, self.release)
      self.store.save_manifest(data)
    return disk.check_manifest(data, self.release)

  def run(self):
    again = self.store.complete(self.release)  # An earlier start had only the boot firmware files left.
    self.publish(force=True)
    manifest = self.patiently(self.manifest)
    pieces = list({piece['packed_sha256']: piece for piece in manifest['pieces']}.values())
    self.store.tidy([*pieces, *firmware.capsules()])
    self.total = sum(piece['packed_size'] for piece in pieces)
    while True:
      missing = [piece for piece in pieces if not self.store.has(piece)]
      self.done = self.total - sum(piece['packed_size'] for piece in missing)
      self.publish(force=True)
      for piece in missing:
        self.patiently(lambda piece=piece: self.fetch(piece), piece['packed_size'])
      self.publish(force=True)
      # Only now is it complete: what an earlier start left is read back as well.
      damaged = [piece for piece in pieces if self.quiet() and not self.store.right(piece, self.pace_reading)]
      if not damaged:
        self.store.seal(self.release)
        with contextlib.suppress(OSError):
          self.firmware(again)
        return self.store.finish(self.release)
      for piece in damaged:  # One failed read is no reason, and an SSD job that started meanwhile may count on this file.
        if self.quiet() and not self.store.right(piece, self.pace_reading):
          self.store.drop(piece)

  def firmware(self, again=False):
    """For Jetsons with an old boot firmware. The image is complete without these files, and the SSD job asks for them once more, so nothing
    here is waited for."""
    missing = [capsule for capsule in firmware.capsules() if not (self.store.has(capsule) and self.store.right(capsule, self.pace_reading))]
    named = self.request.get('firmware')
    # Else the owner knows nothing of so much data: it is more than the page has named, or an earlier start may have used that up already.
    agreed = not again and type(named) is int and sum(capsule['download'] for capsule in missing) <= named
    ends = self.clock() + FIRMWARE_LIMIT

    def allowed():
      return self.link() in (('wifi', 'metered', 'mobile') if agreed else ('wifi',))

    def admit():
      if not allowed():
        raise disk.Paused('Network')

    def paced(blocks):
      for block in blocks:
        self.pace(len(block))
        yield block

    def going():
      nonlocal looked
      self.check()
      self.publish()
      if self.busy() or self.clock() > ends:
        return False
      if self.clock() - looked < disk.LINK_LOOK:
        return True
      looked = self.clock()
      return allowed()
    for capsule in missing:
      for attempt in range(2):
        if attempt:
          self.wait('server', 5)
          self.reason = None
        if self.busy() or self.clock() > ends or self.full(capsule['size']) or not allowed():
          return
        source, looked = self.source.apart(), self.clock()
        source.admit = admit
        future = firmware.fetch_apart(source, self.store, capsule, paced, going)
        if not future.done():
          return
        error = future.exception()
        if isinstance(error, Stopped):
          raise error
        if error is None:
          break
      else:
        return

  def quiet(self):
    """Not while the SSD is being written. That job reads the same files."""
    while self.busy():
      self.wait('disk', 10)
    self.reason = None
    return True

  def pace_reading(self, size):
    self.check()
    self.publish()
    self.sleep(size / 1e8)


def save_status(value):
  temporary = image_store.STATUS.with_suffix(f'.{os.getpid()}')
  with contextlib.suppress(OSError):
    image_store.write_json(temporary, {**value, 'updated': time.monotonic(), 'pid': os.getpid()})
    temporary.replace(image_store.STATUS)


def low_priority():
  os.nice(19)
  with contextlib.suppress(OSError, AttributeError):
    os.sched_setaffinity(0, range(4))
  with contextlib.suppress(OSError, subprocess.SubprocessError):
    subprocess.run(['ionice', '-c', '3', '-p', str(os.getpid())], capture_output=True, timeout=5)


def daemon():
  """The manager ends this once request.json is gone. Until then it must not exit: a drive would report a dead process."""
  low_priority()
  store = image_store.Store()
  while True:
    release = disk.load_release()
    if release is not None and store.wanted() and not store.wanted(release):
      store.cancel()  # The comma was updated meanwhile, and nobody has agreed to download the new one yet.
    elif release is not None and store.wanted():
      try:
        Download(release, disk.source_for(release), store, publish=save_status).run()
      except Stopped:
        store.tidy()
      except disk.DiskError as error:  # A list that does not fit this version
        save_status({'state': 'error', 'reason': error.code, 'request': store.request().get('id'), 'version': release['version'],
                     'done': store.size(release), 'total': release.get('download')})
        time.sleep(25)
      except Exception:
        cloudlog.exception('Jetson image download')
        time.sleep(60)
    time.sleep(5)
