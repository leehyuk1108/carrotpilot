"""The disk writer against ordinary files. Real USB disks, loop devices and mounts are tested on Linux separately."""
import contextlib
import gc
import hashlib
import json
import os
from pathlib import Path
import random
import re
import struct
import sys
import threading
import time
import types
import uuid
import weakref

import pytest

from tools.jetlink import disk_layout as layout, jetson_disk as disk, job_log, manage_jetson, v3_usb  # noqa: TID251 - top-level JetLink tools

zstandard = pytest.importorskip('zstandard')
MIB = 1 << 20
LINUX = '0fc63daf-8483-4772-8e79-3d69d8477de4'
PARTITIONS = [
  {'number': 1, 'name': 'APP', 'type': LINUX, 'guid': '11111111-1111-1111-1111-111111111111', 'start': 8192, 'end': layout.GROW},
  {'number': 2, 'name': 'A_kernel', 'type': LINUX, 'guid': '22222222-2222-2222-2222-222222222222', 'start': 2048, 'end': 4095},
  {'number': 10, 'name': 'esp', 'type': LINUX, 'guid': '33333333-3333-3333-3333-333333333333', 'start': 4096, 'end': 6143},
]
INFO = {'name': 'sdz', 'vendor': 'Test', 'model': 'SSD', 'serial': 'S1', 'usb': '1234:5678', 'size': 0, 'read_only': False, 'number': '0:0',
        'wwid': '', 'port': '1-1', 'session': '1-2'}


# ---- The partition table

def test_table_survives_a_round_trip():
  guids = {1: 'aaaaaaaa-0000-4000-8000-000000000001', 2: 'aaaaaaaa-0000-4000-8000-000000000002', 10: 'aaaaaaaa-0000-4000-8000-00000000000a'}
  size = 512110190592
  head, tail = layout.build(PARTITIONS, size, 'bbbbbbbb-0000-4000-8000-000000000001', guids)
  found = layout.parse(head)
  assert len(head) == layout.HEAD and len(tail) == layout.TAIL
  assert found['guid'] == 'bbbbbbbb-0000-4000-8000-000000000001'
  assert ({p['number']: (p['name'], p['guid'], p['start']) for p in found['partitions']}
          == {p['number']: (p['name'], guids[p['number']], p['start']) for p in PARTITIONS})
  app = next(p for p in found['partitions'] if p['number'] == 1)
  assert app['end'] == layout.grown_end(size) and (app['end'] + 1) % layout.ALIGN == 0 and app['end'] <= size // 512 - 34
  assert size // 512 - 34 - app['end'] < layout.ALIGN
  # The backup is the same table, and its header points back.
  assert tail[:layout.TABLE] == head[1024:1024 + layout.TABLE]
  own, other = struct.unpack_from('<QQ', tail, layout.TABLE + 24)
  assert (own, other) == (size // 512 - 1, 1) and struct.unpack_from('<Q', tail, layout.TABLE + 72)[0] == size // 512 - 33


@pytest.mark.parametrize('change', [
  lambda p: p[1].update(end=9000), lambda p: p[0].update(end=9000), lambda p: p[1].update(end=layout.GROW), lambda p: p[1].update(number=1),
  lambda p: p[0].update(start=8193), lambda p: p[1].update(start=34), lambda p: p.append({**p[2], 'number': 11, 'start': 9000, 'end': 9001})])
def test_impossible_layouts_are_refused(change):
  parts = [dict(p) for p in PARTITIONS]
  change(parts)
  with pytest.raises(ValueError):
    layout.validate(parts)


def test_garbage_never_parses():
  head, _ = layout.build(PARTITIONS, 1 << 34, LINUX, {1: LINUX, 2: LINUX, 10: LINUX})
  assert layout.parse(b'') is None and layout.parse(bytes(MIB)) is None and layout.parse(random.Random(1).randbytes(MIB)) is None
  for offset in (512 + 20, 1024 + 5, 512 + 40):
    damaged = bytearray(head)
    damaged[offset] ^= 1
    assert layout.parse(bytes(damaged)) is None
  assert layout.parse(head[:2000]) is None


# ---- Which disks count

def fake_disk(root, name, where, size=1 << 30, serial='S1', number='8:16'):
  usb = root / 'devices' / where
  block = usb / 'host0/target0/0:0:0:0/block' / name
  (block / 'device').mkdir(parents=True)
  (block / 'holders').mkdir()
  (root / 'block').mkdir(exist_ok=True)
  (root / 'block' / name).symlink_to(block)
  for path, value in ((block / 'size', size // 512), (block / 'ro', 0), (block / 'dev', number), (block / 'device/vendor', 'Acme'),
                      (block / 'device/model', 'Disk')):
    path.write_text(f'{value}\n')
  if '/usb' in '/' + where:
    for key, value in (('idVendor', '152d'), ('idProduct', '0583'), ('serial', serial), ('speed', '5000'), ('busnum', '1'), ('devnum', '3')):
      (usb / key).write_text(value + '\n')
  return block


def test_only_real_usb_disks_are_ever_seen(tmp_path):
  for name in ('sda', 'sdb', 'sdf'):
    fake_disk(tmp_path, name, f'platform/soc/1d84000.ufshc/{name}')
  fake_disk(tmp_path, 'sdg', 'platform/a800000.dwc3/xhci-hcd.0/usb1/1-1')
  fake_disk(tmp_path, 'nvme0n1', 'platform/x/usb1/1-2')
  assert [d['name'] for d in disk.disks(tmp_path)] == ['sdg']
  for name in ('sda', 'sdb', 'sdf', 'nvme0n1', '../sdg', 'sdg1', '', 'loop0'):
    assert disk.describe(name, tmp_path) is None
    with pytest.raises(disk.DiskError, match='not-usb'):
      disk.choose(name, '', tmp_path)
  assert disk.choose('sdg', '', tmp_path)['serial'] == 'S1'
  next(tmp_path.rglob('devnum')).unlink()  # Without it another disk could pass for this one.
  with pytest.raises(disk.DiskError, match='not-usb'):
    disk.choose('sdg', '', tmp_path)


def test_disk_in_use_or_write_protected(tmp_path):
  block = fake_disk(tmp_path, 'sdg', 'soc/usb1/1-1')
  mounts = tmp_path / 'mounts'
  mounts.write_text('/dev/sdg1 /media ext4 rw 0 0\n')
  assert disk.busy('sdg', mounts, tmp_path / 'none', tmp_path)
  mounts.write_text('/dev/sdga1 /media ext4 rw 0 0\n')
  assert not disk.busy('sdg', mounts, tmp_path / 'none', tmp_path)
  (block / 'sdg1/holders').mkdir(parents=True)
  (block / 'sdg1/holders/dm-0').mkdir()
  assert disk.busy('sdg', mounts, tmp_path / 'none', tmp_path)
  (block / 'ro').write_text('1\n')
  with pytest.raises(disk.DiskError, match='read-only'):
    disk.choose('sdg', '', tmp_path)


def test_fingerprint_changes_with_the_disk_and_its_table():
  one = disk.fingerprint(INFO, b'a')
  others = [disk.fingerprint({**INFO, **change}, b'a')
            for change in ({'serial': 'S2'}, {'size': 5}, {'wwid': 'x'}, {'session': '1-3'}, {'port': '1-2'}, {'number': '8:0'})]
  assert len({one, *others, disk.fingerprint(INFO, b'b')}) == 8


def test_plugging_in_again_asks_again(tmp_path):
  """An enclosure can give two empty SSDs the same name, the same serial number and the same contents."""
  block = fake_disk(tmp_path, 'sdg', 'soc/usb1/1-1')
  usb = block.parents[4]
  (usb / 'busnum').write_text('1\n')
  (usb / 'devnum').write_text('4\n')
  first = disk.describe('sdg', tmp_path)
  (usb / 'devnum').write_text('5\n')
  second = disk.describe('sdg', tmp_path)
  assert first['serial'] == second['serial'] and disk.fingerprint(first, b'a') != disk.fingerprint(second, b'a')
  delete = block / 'device/delete'
  delete.write_text('')
  disk.detach(first, tmp_path)
  assert delete.read_text() == ''  # Another disk took its place.
  disk.detach(second, tmp_path)
  assert delete.read_text() == '1\n'


# ---- Writing

class Image:
  """A small image with gaps, as the builder makes it."""

  def __init__(self, tmp_path, pieces=9):
    rand = random.Random(7)
    self.root_size = 24 * MIB
    self.files, rows, offset, start = {}, [], MIB, 8192 * 512
    for _ in range(pieces):
      extents, raw = [], b''
      for length in (rand.randrange(1, 40) * 4096, rand.randrange(1, 40) * 4096):
        extents.append([offset, length])
        raw += rand.randbytes(length)
        offset += length + rand.randrange(1, 9) * 4096
      packed = zstandard.ZstdCompressor(3).compress(raw)
      row = {'extents': extents, 'size': len(raw), 'sha256': hashlib.sha256(raw).hexdigest(), 'packed_size': len(packed),
             'packed_sha256': hashlib.sha256(packed).hexdigest()}
      self.files[row['packed_sha256'] + '.zst'] = packed
      rows.append({**row, 'raw': raw})
    assert offset < start + self.root_size
    self.raw = [row.pop('raw') for row in rows]
    manifest = {'format': 1, 'version': '1.0-test', 'root': 1, 'esp': 10, 'root_size': self.root_size, 'partitions': PARTITIONS, 'pieces': rows,
                'root_guid_in': {}}
    self.files['manifest.json'] = json.dumps(manifest).encode()
    self.release = {'format': 1, 'version': '1.0-test', 'manifest': hashlib.sha256(self.files['manifest.json']).hexdigest()}
    self.requests, self.fail = [], {}
    self.source = disk.Source(self.release, self.open)
    self.manifest = self.source.manifest()
    self.path = tmp_path / 'disk'
    self.path.write_bytes(random.Random(3).randbytes(48 * MIB))

  @contextlib.contextmanager
  def open(self, url):
    base, _, name = url.rpartition('/')
    assert base == 'https://github.com/leehyuk1108/carrotpilot/releases/download/jetson-image-1.0-test'
    self.requests.append(name)
    trouble = self.fail.get(name)
    if trouble:
      item = trouble.pop(0)
      if isinstance(item, Exception):
        raise item
      if item is not None:
        yield types.SimpleNamespace(read=lambda n, parts=[item]: parts.pop() if parts else b'')
        return
    parts = [self.files[name]]
    yield types.SimpleNamespace(read=lambda n: parts.pop() if parts else b'')

  def job(self, **kw):
    device = disk.Device(self.path, writable=True)
    log = []
    job = disk.Job(INFO, device, self.source, self.manifest,
                   **{'safe': lambda: True, 'link': lambda: 'wifi', 'publish': log.append, 'sleep': lambda s: None, **kw})
    job.log = log
    return job

  def content(self):
    data = self.path.read_bytes()
    return [b''.join(data[o:o + n] for o, n in row['extents']) for row in self.manifest['pieces']]


@pytest.fixture(autouse=True)
def no_firmware_files(monkeypatch):
  """test_jetson_firmware.py is about those."""
  monkeypatch.setattr(disk.firmware, 'capsules', list)


@pytest.fixture
def image(tmp_path):
  return Image(tmp_path)


def test_writes_everything_and_the_table_is_not_there_yet(image):
  job = image.job()
  job.write()
  job.verify()
  assert image.content() == image.raw
  data = image.path.read_bytes()
  assert layout.parse(data[:MIB]) is None and data[:512 * 1024] == bytes(512 * 1024) and data[-MIB:] == bytes(MIB)
  assert job.resumable()
  assert job.log[-1]['stage'] == 'verify' and job.done == job.total


def test_continues_after_an_interruption(image):
  # The disk is lost in the middle of a write.
  job, write, count = image.job(), disk.Device.write, [0]

  def lost(offset, data):
    count[0] += 1
    if count[0] > 12:
      raise disk.DiskError('lost')
    write(job.device, offset, data)

  job.device.write = lost
  with pytest.raises(disk.DiskError, match='lost'):
    job.write()
  assert layout.parse(image.path.read_bytes()[:MIB]) is None
  job.device.close()
  done = [i for i, (a, b) in enumerate(zip(image.content(), image.raw, strict=True)) if a == b]
  assert 2 <= len(done) < 9
  image.requests.clear()
  again = image.job()
  again.write()
  again.verify()
  assert image.content() == image.raw
  assert len(image.requests) == 9 - len(done)  # Only what was missing.


def test_an_unfinished_ssd_is_not_shown_as_an_empty_one(image):
  """From the erasing until the last write it has no table. The owner of a Bolt read "no partitions" as a failure."""
  release = image.source.release
  assert 'unfinished' not in disk.contents(image.path.read_bytes()[:layout.HEAD], release)
  job = image.job()
  job.write()
  job.device.close()
  head = image.path.read_bytes()[:layout.HEAD]
  assert disk.contents(head, release) == {'table': 'none', 'jetson': False, 'partitions': [], 'unfinished': True, 'resumes': True}
  for other in (None, {**release, 'version': 'another'}, {**release, 'manifest': 'f' * 64}):
    found = disk.contents(head, other)
    assert found['unfinished'] and not found['resumes']
  assert 'unfinished' not in disk.contents(b'\xeb\x76\x90EXFAT   ' + head[11:], release)  # Formatted since then, without a table
  # A table that somebody made since then is what counts.
  table, _ = layout.build(PARTITIONS, 1 << 34, LINUX, {p['number']: p['guid'] for p in PARTITIONS})
  assert 'unfinished' not in disk.contents(table[:disk.MARKER_AT] + head[disk.MARKER_AT:], release)


def test_another_image_or_a_finished_disk_starts_from_the_beginning(image):
  job = image.job()
  job.write()
  job.device.write(disk.MARKER_AT, bytes(4096))
  job.device.close()
  image.requests.clear()
  image.job().write()
  assert len(image.requests) == 9


def test_an_ssd_with_another_jetson_system_is_erased_and_made_anew(image):
  """Whatever image it has: nothing of the old tables may stay, and every block of the new image is written."""
  size = image.path.stat().st_size
  head, tail = layout.build(PARTITIONS, size, '44444444-4444-4444-4444-444444444444', {p['number']: p['guid'] for p in PARTITIONS})
  with image.path.open('r+b') as stream:
    stream.write(head)
    stream.seek(size - len(tail))
    stream.write(tail)
  assert disk.contents(image.path.read_bytes()[:layout.HEAD])['jetson']
  erased = []
  job = image.job(erased=erased.append)
  assert not job.resumable()
  job.write()
  job.verify()
  data = image.path.read_bytes()
  assert image.content() == image.raw and erased == ['44444444-4444-4444-4444-444444444444']
  assert layout.parse(data[:layout.HEAD]) is None and not any(data[-len(tail):])
  assert len(image.requests) == 1 + len(image.raw)    # the list, and every piece: nothing on the disk counted as done


def test_damaged_download_is_never_written(image):
  row = image.manifest['pieces'][4]
  name = row['packed_sha256'] + '.zst'
  good = image.files[name]
  image.fail[name] = [good[:-1], bytes([good[0] ^ 1]) + good[1:], good + b'x', OSError('gone')]
  job = image.job()
  job.write()
  job.verify()
  assert image.content() == image.raw and image.requests.count(name) >= 5


def test_no_network_ends_with_a_reason_and_keeps_the_progress(image):
  now = [0.]
  name = image.manifest['pieces'][5]['packed_sha256'] + '.zst'
  image.fail[name] = [OSError('gone')] * 10000

  def sleep(seconds):
    now[0] += seconds

  job = image.job(clock=lambda: now[0], sleep=sleep)
  with pytest.raises(disk.DiskError, match='download'):
    job.write()
  assert now[0] > disk.OFFLINE_LIMIT == 20 * 60 and job.resumable()


def test_nothing_is_erased_when_the_first_piece_never_comes(image):
  now, before = [0.], image.path.read_bytes()
  image.fail[image.manifest['pieces'][0]['packed_sha256'] + '.zst'] = [OSError('gone')] * 1000
  job = image.job(clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
  with pytest.raises(disk.DiskError, match='download'):
    job.write()
  assert image.path.read_bytes() == before


@pytest.mark.parametrize('event', ['car', 'cancel'])
def test_nothing_is_erased_when_the_owner_drives_off_during_the_first_download(image, event):
  now, before, state = [0.], image.path.read_bytes(), {'off': True}
  job = image.job(safe=lambda: state['off'], clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60))
  original = image.source.piece

  def piece(row):
    raw = original(row)
    if event == 'car':
      state['off'] = False
    else:
      job.stopping = True
    return raw

  job.source = types.SimpleNamespace(release=image.release, store=None, piece=piece, fetch=piece, lacks=lambda pieces=None: bool(pieces))
  with pytest.raises((disk.DiskError, disk.Cancelled)):
    job.write()
  assert image.path.read_bytes() == before


def test_erased_tables_and_the_marker_are_one_write(image):
  job = image.job()
  writes = []
  original = job.device.write
  job.device.write = lambda offset, data: (writes.append((offset, len(data))), original(offset, data))
  job.device.erase_tables(job.marker())
  assert writes[0] == (0, MIB) and job.resumable()


def test_waits_for_the_car_and_for_wifi(image):
  """Every trouble, before the first byte and in the middle. One wait is one step further."""
  trouble, step = [(False, 'wifi'), (True, 'mobile'), (True, 'metered'), (False, 'none'), (True, 'none'), (True, 'wifi')], [0]
  seen, written = [], []

  def sleep(_):
    seen.append(image.source.halt)
    step[0] = min(step[0] + 1, len(trouble) - 1)

  job = image.job(safe=lambda: trouble[step[0]][0], link=lambda: trouble[step[0]][1], sleep=sleep)
  store = job.store

  def counted(piece, raw):
    assert trouble[step[0]][0]  # Never while driving.
    store(piece, raw)
    written.append(1)
    if len(written) == 4:
      step[0] = 0

  job.store = counted
  job.write()
  job.verify()
  assert image.content() == image.raw and len(seen) >= 10 and any(seen) and not image.source.halt
  assert {entry['reason'] for entry in job.log if entry['state'] == 'paused'} >= {'car', 'mobile', 'metered', 'offline'}
  assert job.log[-1]['state'] == 'running' and job.log[-1]['reason'] is None


class Manager:
  """The manager's side: it stops the driving programs for a request, and starts them again as soon as the car leaves P."""

  def __init__(self, monkeypatch, tmp_path, *, parked=True, off=False, refuse=False):
    from openpilot.system.manager import parked as real
    self.real, self.parked, self.off, self.refuse, self.gate = real, parked, off, refuse, real.CompileNow()
    self.exited = True  # All programs that had to stop
    self.state, self.request = str(tmp_path / 'state.json'), str(tmp_path / 'request.json')
    monkeypatch.setattr(real, 'state_path', lambda: self.state)
    monkeypatch.setattr(real, 'compile_now_path', lambda: self.request)
    monkeypatch.setattr(real, '_drive', None)
    monkeypatch.setattr(real, '_compile_now_drive', None)
    self.loop()

  def loop(self):
    now, on = time.monotonic(), not self.off
    parked = on and self.parked
    room = self.gate.update(parked, self.real.track_drive(on, on, now), now, egpu=self.refuse)
    self.real.publish(on, on, parked, compile_now=room, job=self.gate.job, room=self.exited)

  @property
  def room(self):
    return self.real.stopped_for(self.real.read_state())


@pytest.fixture
def now():
  return [100.]


def the_car(manager, now, in_p=True, **kw):
  return disk.Car(in_p, off=lambda: manager.off, clock=lambda: now[0], **kw)


def test_in_p_the_driving_programs_stop_first(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path)
  with the_car(manager, now) as car:
    assert not car.ready() and manager.room is None   # asked, not stopped yet
    manager.loop()
    assert manager.room == 'jetson-disk' and car.ready()
  assert not Path(manager.request).exists()
  manager.loop()
  assert manager.room is None                         # back as soon as the job is over


def test_leaving_p_counts_before_the_first_request_too(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path, parked=False)
  with the_car(manager, now) as car:
    for _ in range(30):                               # opening the disk took this long, and the owner drove off
      now[0] += 1
      manager.loop()
      car.watch()
    manager.parked = True
    manager.loop()
    with pytest.raises(disk.DiskError, match='drove'):
      car.ready()
  assert not Path(manager.request).exists()


@pytest.mark.parametrize('before,goes_on', [(3, True), (21, False)])
def test_the_time_before_the_service_ran_counts_too(monkeypatch, tmp_path, now, before, goes_on):
  """start() saw P, then looked at the network and started the service. "before" seconds later this is the first look."""
  manager = Manager(monkeypatch, tmp_path)
  with the_car(manager, now, in_p_at=now[0] - before) as car:
    if goes_on:
      assert not car.ready() and manager.room is None
    else:
      with pytest.raises(disk.DiskError, match='drove'):
        car.ready()
  assert not Path(manager.request).exists()


@pytest.mark.parametrize('away,code', [(10, None), (17, 'drove')])
def test_turning_the_car_off_after_a_drive_does_not_make_it_undone(monkeypatch, tmp_path, now, away, code):
  manager = Manager(monkeypatch, tmp_path)
  car = the_car(manager, now)                          # its thread is this loop
  car.ready()
  manager.loop()
  assert car.ready()
  for second in range(away + 12):
    manager.parked, manager.off = second >= away + 11, away <= second < away + 6
    manager.loop()
    now[0] += 1
    car.watch()
  if code:
    with pytest.raises(disk.DiskError, match=code):
      car.ready()
    assert not Path(manager.request).exists()
  else:
    assert not car.ready()                             # asks again by itself
    manager.loop()
    assert car.ready()


@pytest.mark.parametrize('away,goes_on', [(8, True), (16, False), (40, False)])
@pytest.mark.parametrize('phase', [.05, .45, .95])
def test_only_a_short_time_away_from_p_goes_on_by_itself(monkeypatch, tmp_path, now, away, goes_on, phase):
  """With the hold of the real manager, its 2 Hz, and a look at the car once a second at any moment between."""
  from openpilot.system.manager.test.test_parked import D, FakeSM, P
  manager = Manager(monkeypatch, tmp_path)
  hold, ready, failed = manager.real.ParkedGate(), [], None
  with the_car(manager, now) as car:
    for half in range(2 * (away + 45)):
      t = half / 2
      manager.parked = hold.update(True, FakeSM(gear=D if 10 <= t < 10 + away else P), t)
      manager.loop()
      if half % 2 == 0 and failed is None:
        now[0] = 100 + t + phase
        car.watch()
        try:
          if car.ready():
            ready.append(t)
        except disk.DiskError as error:
          failed = error.code
          manager.real.end_request('jetson-disk')
      if failed or 10 <= t < 10 + away:
        assert t < 11 or manager.room is None
  assert ready and ready[0] < 10 and (ready[-1] > 10 + away) == goes_on and failed == (None if goes_on else 'drove')


def test_a_slow_start_in_p_is_no_reason_to_give_up(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path)
  with the_car(manager, now) as car:
    for _ in range(60):
      now[0] += 1
      manager.loop()
      car.watch()
    assert not car.ready()
    manager.loop()
    assert car.ready()


@pytest.mark.parametrize('when', ['between', 'car off'])
def test_a_compile_that_started_meanwhile_is_not_ended(monkeypatch, tmp_path, now, when):
  manager, compiles = Manager(monkeypatch, tmp_path), [False]
  monkeypatch.setattr(disk, 'compiling', lambda: compiles[0])
  with the_car(manager, now) as car:
    if when == 'between':
      ask = manager.real.request_compile_now
      monkeypatch.setattr(manager.real, 'request_compile_now', lambda **kw: (compiles.__setitem__(0, True), ask(**kw))[1])
    else:
      car.ready()
      manager.loop()
      assert car.ready()
      manager.off = True
      manager.loop()
      now[0] += 5
      assert car.ready()
      manager.off, compiles[0] = False, True
      manager.loop()
    with pytest.raises(disk.DiskError, match='compiling'):
      car.ready()
    assert not Path(manager.request).exists()
    manager.loop()
    assert manager.room is None


def test_leaving_p_ends_the_job_and_a_short_look_at_another_gear_does_not(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path)
  with the_car(manager, now) as car:
    car.ready()
    manager.loop()
    assert car.ready()
    manager.parked = False
    manager.loop()
    assert manager.room is None and not car.ready()   # the programs do not wait for the job
    now[0] += 10
    manager.parked = True
    manager.loop()
    assert not car.ready()
    manager.loop()
    assert car.ready()
    manager.parked = False
    manager.loop()
    assert not car.ready()
    now[0] += disk.LEFT_P_LIMIT + 1
    manager.parked = True                             # the next stop: not again without being asked
    manager.loop()
    with pytest.raises(disk.DiskError, match='drove'):
      car.ready()


@pytest.mark.parametrize('how', ['egpu', 'compiling'])
def test_programs_that_do_not_stop_end_the_job(monkeypatch, tmp_path, now, how):
  manager = Manager(monkeypatch, tmp_path, refuse=how == 'egpu')
  if how == 'compiling':
    assert manager.real.request_compile_now()
    manager.loop()
  with the_car(manager, now) as car, pytest.raises(disk.DiskError, match='programs'):
    for _ in range(disk.LEFT_P_LIMIT + 3):
      assert not car.ready()
      manager.loop()
      now[0] += 1
  assert manager.room == ('compile' if how == 'compiling' else None)   # and a compile keeps its room


def test_turning_the_car_off_continues_and_turning_it_on_again_only_pauses(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path)
  with the_car(manager, now) as car:
    car.ready()
    manager.loop()
    assert car.ready()
    manager.off = True
    manager.loop()
    assert car.ready() and car.in_p
    now[0] += disk.OFF_LIMIT + 1
    assert car.ready() and not car.in_p
    manager.off = False
    manager.loop()
    now[0] += 1000
    assert not car.ready() and not Path(manager.request).exists()


def test_a_job_with_the_car_off_never_stops_driving_programs(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path, off=True)
  with the_car(manager, now, in_p=False) as car:
    assert car.ready()
    manager.off = False
    manager.loop()
    now[0] += 1000
    assert not car.ready() and not Path(manager.request).exists()


def test_programs_that_were_only_asked_to_stop_still_have_their_memory(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path)
  manager.exited = False
  with the_car(manager, now) as car:
    car.ready()
    manager.loop()
    assert manager.room == 'jetson-disk' and not car.ready()
    manager.exited = True
    manager.loop()
    assert car.ready()


@pytest.mark.parametrize('away,code', [(12, None), (25, 'drove')])
def test_the_time_away_from_p_counts_during_a_long_step(monkeypatch, tmp_path, now, away, code):
  """The job itself looks at nothing for minutes: a file system check, or a network that does not answer."""
  manager = Manager(monkeypatch, tmp_path)
  car = the_car(manager, now)                          # its thread is this loop
  car.ready()
  manager.loop()
  assert car.ready()
  for second in range(away + 6):                       # 5 s in P until the manager calls it parked again
    manager.parked = second >= away + 5
    manager.loop()
    now[0] += 1
    car.watch()
  if code:
    with pytest.raises(disk.DiskError, match=code):
      car.ready()
    assert not Path(manager.request).exists()
  else:
    assert not car.ready()                             # asks again by itself
    manager.loop()
    assert car.ready()


def test_a_minute_with_the_car_off_during_a_long_step_counts_too(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path)
  car = the_car(manager, now)
  car.ready()
  manager.off = True
  for _ in range(disk.OFF_LIMIT + 5):
    manager.loop()
    now[0] += 1
    car.watch()
  manager.off = False
  manager.loop()
  assert not car.ready() and not Path(manager.request).exists()


def test_the_request_is_renewed_while_one_step_takes_long(monkeypatch, tmp_path, now):
  monkeypatch.setattr(disk, 'RENEW', .01)
  manager = Manager(monkeypatch, tmp_path)
  with the_car(manager, now) as car:
    car.ready()
    first = Path(manager.request).stat().st_mtime
    deadline = time.monotonic() + 5
    while Path(manager.request).stat().st_mtime <= first:
      assert time.monotonic() < deadline
      time.sleep(.01)
  time.sleep(.05)
  assert not Path(manager.request).exists() and not car.renewing.is_alive()


def test_a_second_service_leaves_the_request_of_the_first(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path)
  monkeypatch.setattr(disk, 'LOCK', tmp_path / 'lock')
  with disk.only_one(), the_car(manager, now) as car:
    car.ready()
    with pytest.raises(BlockingIOError):
      disk.execute('sdz', 'b' * 32, 'wifi', in_p_at=now[0], version='1')
    assert Path(manager.request).exists()


def test_a_job_in_p_says_what_it_waits_for_and_stops_its_downloads(image, now):
  answers = [False, False, True, True]

  def ready():
    if not answers:
      raise disk.DiskError('drove')
    return answers.pop(0)

  job = image.job(safe=ready, in_p=lambda: True)
  with pytest.raises(disk.DiskError, match='drove'):
    job.write()
  assert image.source.halt and all(entry['in_p'] for entry in job.log)
  assert {entry['reason'] for entry in job.log if entry['state'] == 'paused'} == {'programs'}


@pytest.mark.parametrize('call', ['pwritev', 'preadv'])
def test_leaving_p_stops_the_disk_within_a_few_megabytes(image, monkeypatch, call):
  """A piece has up to 32 MB. The rest of it waits, and it is written again from its start."""
  image.path.write_bytes(bytes(40 * MIB))
  device, ready, after, waits = disk.Device(image.path, writable=True), [True], [], []
  piece = {'extents': [(MIB, 32 * MIB)], 'size': 32 * MIB, 'sha256': hashlib.sha256(b'x' * (32 * MIB)).hexdigest()}
  source = types.SimpleNamespace(release=image.release, store=None, piece=lambda row: b'x' * row['size'], lacks=lambda *_: True)
  job = disk.Job(INFO, device, source, {'pieces': [piece]}, safe=lambda: ready[0], link=lambda: 'wifi',
                 sleep=lambda _: (waits.append(1), len(waits) < 3 or ready.__setitem__(0, True)))
  if call == 'preadv':
    device.write(MIB, b'x' * (32 * MIB))
  real, calls = getattr(os, call), []

  def counted(*args):
    after.append(1) if not ready[0] else None
    calls.append(1)
    if len(calls) == 3:
      ready[0] = False
    return real(*args)
  monkeypatch.setattr(os, call, counted)
  if call == 'pwritev':
    job.fetch_all([0])
  else:
    assert job.compare([0]) == []
  assert not after and len(waits) == 3 and len(calls) == 3 + 8
  assert device.digest(piece['extents']) == piece['sha256']
  device.close()


def test_leaving_p_before_the_last_write_leaves_the_disk_unbootable(image):
  device, state = disk.Device(image.path, writable=True), {'ready': True, 'activated': 0}
  head, tail = layout.build(PARTITIONS, device.size, LINUX, {p['number']: LINUX for p in PARTITIONS})
  device.erase_tables()

  def left(_):
    raise disk.DiskError('drove')
  job = disk.Job(INFO, device, types.SimpleNamespace(release=image.release), safe=lambda: state['ready'], sleep=left)
  same = device.same

  def checked(offset, data):
    same(offset, data)
    if offset == device.tail_offset():
      state['ready'] = False
  device.same = checked
  with pytest.raises(disk.DiskError, match='drove'):
    job.steady(lambda: device.write_tables(head, tail, lambda: state.__setitem__('activated', state['activated'] + 1)))
  assert layout.parse(device.read(0, layout.HEAD)) is None and state['activated'] == 1
  state['ready'], device.same = True, same
  job.steady(lambda: device.write_tables(head, tail))
  assert layout.parse(device.read(0, layout.HEAD))
  device.close()


def test_the_downloads_ahead_let_go_of_their_memory_when_the_programs_come_back(image, monkeypatch):
  class Raw(bytearray):
    pass
  ready, held, alive, last, released = [True], [], [], threading.Event(), []
  pieces = [{'i': i, 'size': 4096, 'extents': [(MIB + i * 4096, 4096)]} for i in range(4)]

  def piece(row):
    if row['i'] == 1 and not last.is_set():            # the slowest one, so that the two behind it are here already
      assert last.wait(5)
    raw = Raw(row['size'])
    alive.append(weakref.ref(raw))
    if row['i'] == 3:
      last.set()
    return raw

  def sleep(_):
    gc.collect()
    held.append(sum(ref() is not None for ref in alive))
    ready[0] = len(held) == 3
  device = disk.Device(image.path, writable=True)
  release = device.release
  device.release = lambda: (released.append(1), release())
  job = disk.Job(INFO, device, types.SimpleNamespace(release=image.release, store=None, piece=piece, fetch=piece, lacks=bool), {'pieces': pieces},
                 safe=lambda: ready[0], link=lambda: 'wifi', sleep=sleep, publish=None)
  fetched = job.fetched

  def after(future):
    ended, raw = fetched(future)
    if len(alive) == 4 and not held:
      ready[0] = False
    return ended, raw
  job.fetched = after
  job.write()
  assert held[-1] == 0 and len(released) >= 3 and job.done == job.total
  device.close()


def test_a_waiting_download_does_not_start_on_another_network(image):
  """Two run and the third waits for a thread. Only that thread knows when its turn comes."""
  link, asked = ['wifi'], []
  opener = image.source.opener

  @contextlib.contextmanager
  def watched(url):
    asked.append(link[0])
    with opener(url) as response:
      yield response
    if len(asked) == 2:
      link[0] = 'mobile'
  image.source.opener = watched
  job = image.job(link=lambda: link[0], sleep=lambda _: link.__setitem__(0, 'wifi'))
  job.fetch_all(range(len(image.manifest['pieces'])))
  assert set(asked) == {'wifi'} and 'mobile' in {entry['reason'] for entry in job.log if entry['state'] == 'paused'}


def test_the_memory_goes_before_the_slow_look_at_the_network(image):
  parked, held, order = [True], [1], []

  def link():
    order.append(('link', list(held)))
    return 'wifi'
  job = image.job(safe=lambda: parked[0], link=link, sleep=lambda _: parked.__setitem__(0, True))
  parked[0] = False
  job.gate(online=True, shed=held.clear)
  assert order == [('link', [])]


def test_leaving_p_during_the_slow_look_at_the_network(image):
  """That can take 20 s, and the driving programs are back after half a second."""
  parked, held, looking, let_go, seen = [True], [1], threading.Event(), threading.Event(), []

  def link():
    looking.set()
    assert let_go.wait(10)
    return 'wifi'

  def ready():
    if looking.is_set() and not seen:
      parked[0] = False                                # while link() still waits
    return parked[0]

  def sleep(_):
    seen.append((list(held), job.source.halt, let_go.is_set()))
    let_go.set()
    parked[0] = True
  job = image.job(safe=ready, in_p=lambda: True, link=link, sleep=sleep)
  job.gate(online=True, shed=held.clear)
  assert seen == [([], True, False)] and not job.source.halt


def test_a_look_at_the_network_that_fails_says_so(image):
  def link():
    raise disk.DiskError('commands')
  with pytest.raises(disk.DiskError, match='commands'):
    image.job(link=link).gate(online=True)


def test_the_first_piece_is_fetched_again_before_anything_is_erased(image):
  """The car leaves P right before the old partition table goes, and the network goes with it."""
  before, parked, link = image.path.read_bytes(), [True], ['wifi']
  now = [0.]
  job = image.job(safe=lambda: parked[0], link=lambda: link[0], clock=lambda: now[0],
                  sleep=lambda s: (parked.__setitem__(0, True), now.__setitem__(0, now[0] + 60)))
  erase = job.device.erase_tables

  def leaving(marker):
    if link[0] == 'wifi':
      parked[0], link[0] = False, 'none'
    job.still()
    erase(marker)
  job.device.erase_tables = leaving
  with pytest.raises(disk.DiskError, match='waited: offline'):
    job.write()
  assert image.path.read_bytes() == before


@pytest.mark.parametrize('written', [0, 4096])
def test_the_driving_programs_that_come_back_are_waited_for_and_not_taken_for_too_little_memory(image, monkeypatch, written):
  """They need the memory, and they end again. With a part of the old table gone nobody may say that nothing was erased."""
  parked, left, looks, put = [True], [800], [], disk.os.pwritev
  now = [0.]

  def sleep(seconds):
    now[0] += seconds
    parked[0], left[0] = True, 800
  job = image.job(safe=lambda: parked[0], clock=lambda: now[0], sleep=sleep)
  erase, begun = job.device.erase_tables, []

  def enough():
    looks.append(left[0])
    if left[0] < 400:
      raise disk.DiskError('memory')

  def pwritev(fd, views, offset):
    if begun and written:
      return put(fd, views, offset)
    begun.append(1)
    parked[0], left[0] = False, 96
    return put(fd, [views[0][:written]], offset)

  def leaving(marker):
    if not begun and not written:
      begun.append(1)
      parked[0], left[0] = False, 96
      raise disk.Left
    erase(marker)
  job.enough, job.device.erase_tables = enough, leaving
  if written:
    monkeypatch.setattr(disk.os, 'pwritev', pwritev)
  job.write()
  job.verify()
  assert min(looks) == 800 and begun and now[0] > 0


def test_the_memory_is_looked_at_again_when_the_first_piece_is_asked_for(image):
  before, left = image.path.read_bytes(), [800]

  def link():
    left[0] = 96  # Something else took it meanwhile.
    return 'wifi'
  job = image.job(link=link)

  def enough():
    if left[0] < 400:
      raise disk.DiskError('memory')
  job.enough = enough
  job.source.unpack = lambda *_: pytest.fail('that needs memory')
  with pytest.raises(disk.DiskError, match='memory'):
    job.write()
  assert image.path.read_bytes() == before


def test_a_long_check_ends_with_the_job():
  started = time.monotonic()
  assert disk.looked_at([sys.executable, '-c', 'raise SystemExit(4)'], lambda: None) == 4

  def gate():
    raise disk.DiskError('drove')
  with pytest.raises(disk.DiskError, match='drove'):
    disk.looked_at([sys.executable, '-c', 'import time; time.sleep(60)'], gate)
  with pytest.raises(disk.DiskError, match='unreliable'):
    disk.looked_at([sys.executable, '-c', 'import time; time.sleep(60)'], lambda: None, limit=0)
  assert time.monotonic() - started < 20


def test_the_long_check_does_not_run_on_beside_the_driving_programs(tmp_path):
  parked, log = [False], tmp_path / 'starts'
  script = f"import pathlib, sys, time; p = pathlib.Path({str(log)!r}); again = p.exists(); p.touch(); time.sleep(0 if again else 60)"
  image = Image(tmp_path)
  job = image.job(safe=lambda: parked[0], sleep=lambda _: parked.__setitem__(0, True))
  started, calls = time.monotonic(), []

  def check():
    calls.append(parked[0])
    if len(calls) == 1:
      parked[0] = True

      def still():
        if log.exists():
          parked[0] = False
        job.still()
      return disk.looked_at([sys.executable, '-c', script], still)
    return disk.looked_at([sys.executable, '-c', script], job.still)
  assert job.steady(check) == 0 and len(calls) == 2 and time.monotonic() - started < 20


def test_the_page_gets_every_disk_with_what_it_holds(monkeypatch, tmp_path, image):
  """The real look(), with files in the place of the disks."""
  job = image.job()
  job.write()
  job.device.write_tables(*layout.build(image.manifest['partitions'], job.device.size, str(uuid.uuid4()),
                                        {row['number']: str(uuid.uuid4()) for row in image.manifest['partitions']}))
  job.device.close()
  (tmp_path / 'empty').write_bytes(bytes(16 << 20))
  paths, real = {'/dev/sda': tmp_path / 'empty', '/dev/sdb': image.path}, disk.Device
  monkeypatch.setattr(disk, 'disks', lambda sys_root: [{**INFO, 'name': name, 'speed': '5000', 'read_only': False} for name in ('sda', 'sdb')])
  monkeypatch.setattr(disk, 'Device', lambda path, writable: real(paths[path], writable=writable))
  monkeypatch.setattr(disk, 'busy', lambda name, sys_root: False)
  monkeypatch.setattr(disk, 'load_release', lambda: image.release)
  empty, jetson = disk.look()
  assert (empty['name'], jetson['name']) == ('sda', 'sdb') and 'error' not in empty and 'error' not in jetson
  assert empty['contents']['jetson'] is False and empty['contents']['firmware'] is None and empty['token']
  assert jetson['contents']['jetson'] is True and jetson['contents']['firmware'] is None and jetson['contents']['partitions']


@pytest.fixture
def starting(monkeypatch, tmp_path):
  """start() with one good disk. What it hands to the service ends up in .ran."""
  found = types.SimpleNamespace(ran=[], off=True, parked=False, link='wifi', stopped=None)
  from openpilot.system.manager import parked
  monkeypatch.setattr(disk, 'STATUS', tmp_path / 'status.json')
  monkeypatch.setattr(disk, 'load_release', lambda: {'version': '1', 'manifest': 'a' * 64})
  monkeypatch.setattr(disk, 'running', lambda: False)
  monkeypatch.setattr(disk, 'car_off', lambda: found.off)
  monkeypatch.setattr(disk, 'car_parked', lambda: found.parked)
  monkeypatch.setattr(disk, 'network', lambda: found.link)
  monkeypatch.setattr(disk, 'choose', lambda name, token: INFO)
  monkeypatch.setattr(disk, 'look', lambda: [{'name': 'sdz', 'token': 'b' * 32}])
  monkeypatch.setattr(disk.comma_job, 'start', lambda unit, *args, **_: found.ran.append(args[args.index('run') + 1:]))
  monkeypatch.setattr(parked, 'read_state', lambda *args, **_: {'compile_now': bool(found.stopped), 'job': found.stopped})
  found.start = lambda **body: disk.start({'disk': 'sdz', 'token': 'b' * 32, 'version': '1', **body})
  return found


def test_nothing_starts_while_the_comma_restarts(starting, monkeypatch):
  monkeypatch.setattr(disk, 'leaving', lambda: True)
  with pytest.raises(disk.DiskError, match='leaving'):
    starting.start()
  assert not starting.ran and not disk.STATUS.exists()


def test_starting_in_p_needs_the_owners_yes(starting):
  starting.off = False
  for body in ({'in_p': True}, {}):          # not in P
    with pytest.raises(disk.DiskError, match='car'):
      starting.start(**body)
  starting.parked = True
  with pytest.raises(disk.DiskError, match='car'):
    starting.start()                         # in P, but the page showed a car that is off
  starting.stopped = 'compile'
  with pytest.raises(disk.DiskError, match='compiling'):
    starting.start(in_p=True)
  assert not starting.ran
  starting.stopped = None
  starting.start(in_p=True)
  starting.off = True
  starting.start(in_p=True)                  # turned off meanwhile: nothing has to stop
  (_, _, data, at, version), last = starting.ran
  assert data == 'wifi' and 0 <= time.monotonic() - float(at) < 5 and version == '1' and last[2:] == ('wifi', 'off', '1')


def test_the_time_in_p_is_from_before_the_look_at_the_network(starting, monkeypatch):
  starting.off, starting.parked, clock = False, True, [50.]

  def network():
    clock[0] += 15
    return 'wifi'
  monkeypatch.setattr(disk, 'network', network)
  monkeypatch.setattr(disk, 'time', types.SimpleNamespace(monotonic=lambda: clock[0], time=lambda: 0., sleep=time.sleep))
  starting.start(in_p=True)
  assert float(starting.ran[0][3]) == 50.


@pytest.mark.parametrize('body', [{'version': '0'}, {'version': None}])
def test_a_yes_for_another_version_starts_nothing(starting, body):
  """The popup said how much is left to download, of a version that was replaced while it was open."""
  with pytest.raises(disk.DiskError, match='version'):
    starting.start(**body)
  assert not starting.ran


@pytest.mark.parametrize('release', [None, {'version': '2', 'manifest': 'c' * 64}])
def test_an_update_before_the_service_runs_starts_nothing(starting, monkeypatch, tmp_path, release):
  """Through the command line that start() really hands over."""
  starting.start()
  monkeypatch.setattr(disk, 'LOCK', tmp_path / 'lock')
  monkeypatch.setattr(disk, 'load_release', lambda: release)
  monkeypatch.setattr(disk, 'choose', lambda *_: pytest.fail('no disk is touched'))
  monkeypatch.setattr(disk.os, 'geteuid', lambda: 0)
  monkeypatch.setattr(disk.sys, 'argv', ['jetson_disk.py', 'run', *starting.ran[0]])
  with pytest.raises(SystemExit):
    disk.main()
  status = json.loads(disk.STATUS.read_text())
  assert status['state'] == 'error' and status['code'] == 'version'


def test_a_compile_that_began_after_the_click_is_not_ended_either(monkeypatch, tmp_path, now):
  manager = Manager(monkeypatch, tmp_path)
  monkeypatch.setattr(disk, 'compiling', lambda: True)
  with the_car(manager, now) as car, pytest.raises(disk.DiskError, match='compiling'):
    car.ready()
  assert not Path(manager.request).exists()


def test_a_running_compile_is_not_ended_for_the_ssd(starting, monkeypatch, tmp_path):
  from openpilot.selfdrive.modeld import internal_model as model
  monkeypatch.setenv('CARROT_INTERNAL_MODEL_DIR', str(tmp_path / 'models'))
  starting.off, starting.parked = False, True
  now = time.time()  # noqa: TID251 - what the compiler writes
  model.write_json(model.status_path(), {'phase': 'compiling', 'updated_at': now - 900})
  with pytest.raises(disk.DiskError, match='compiling'):
    starting.start(in_p=True)                # an ordinary one, with the driving programs up
  assert not starting.ran
  model.write_json(model.status_path(), {'phase': 'ready', 'updated_at': now})
  starting.start(in_p=True)
  model.write_json(model.status_path(), {'phase': 'compiling', 'updated_at': now - 90000})  # left from another day
  starting.start(in_p=True)
  assert len(starting.ran) == 2


def test_lte_needs_the_owners_yes(starting):
  starting.link = 'mobile'
  for body in ({}, {'metered': True}, {'mobile': 'yes'}):
    with pytest.raises(disk.DiskError, match='mobile'):
      starting.start(**body)
  starting.start(mobile=True)
  starting.link = 'none'
  with pytest.raises(disk.DiskError, match='offline'):
    starting.start(mobile=True)
  starting.link = 'metered'
  with pytest.raises(disk.DiskError, match='metered'):
    starting.start()                         # it was another Wi-Fi when the page asked
  starting.start(metered=True)
  assert [args[2:] for args in starting.ran] == [('mobile', 'off', '1'), ('metered', 'off', '1')]


@pytest.mark.parametrize('data,refused', [('wifi', {'metered', 'mobile'}), ('metered', {'mobile'}), ('mobile', set())])
def test_only_the_agreed_networks_are_used(image, data, refused):
  links, at = ['wifi', 'metered', 'mobile', 'wifi'], [0]
  job = image.job(link=lambda: links[at[0]], data=data, sleep=lambda s: at.__setitem__(0, at[0] + 1))
  for index, link in enumerate(links):
    at[0] = index
    job.gate(online=True)
    assert links[at[0]] not in refused and (at[0] == index) == (link not in refused)


def test_a_download_that_ends_after_driving_off_waits_for_the_disk(image, monkeypatch):
  off, results = [True], []

  class Pool:
    """Downloads that end in order, and the owner drives off while this one is awaited."""

    def __init__(self, *_):
      pass

    def __exit__(self, *_):
      pass

    def __enter__(self):
      return self

    def submit(self, call, *args):
      def result(timeout):
        results.append(1)
        off[0] = len(results) % 2 == 0
        return call(*args)
      return types.SimpleNamespace(result=result, done=lambda: True, cancel=lambda: None)

  monkeypatch.setattr(disk, 'ThreadPoolExecutor', Pool)
  job = image.job(safe=lambda: off[0], sleep=lambda s: off.__setitem__(0, True))
  write = os.pwritev
  monkeypatch.setattr(os, 'pwritev', lambda *args: write(*args) if off[0] else pytest.fail('Written while driving'))
  job.write()
  assert image.content() == image.raw and len(results) > 9


@pytest.mark.parametrize('reason', ['car', 'mobile'])
@pytest.mark.parametrize('first', [True, False])
def test_a_long_drive_is_not_the_servers_fault(image, reason, first):
  """The download that was running is asked for again right after the wait, however long that was."""
  now, away, stopped = [0.], [False], []
  name = image.manifest['pieces'][0 if first else 4]['packed_sha256'] + '.zst'
  opener = image.source.opener

  @contextlib.contextmanager
  def slow(url):
    with opener(url) as response:
      if url.endswith(name) and not stopped:
        away[0] = True

        def read(n):
          for _ in range(1000):
            if image.source.halt:
              stopped.append(1)
              return b'x'
            time.sleep(.01)
          pytest.fail('It went on')
        yield types.SimpleNamespace(read=read)
      else:
        yield response

  def sleep(seconds):
    now[0] += 60
    while not stopped:  # The download thread needs a moment of real time.
      time.sleep(.005)
    if now[0] > 3000:
      away[0] = False

  image.source.opener = slow
  job = image.job(safe=lambda: not (away[0] and reason == 'car'), link=lambda: 'mobile' if away[0] and reason == 'mobile' else 'wifi',
                  clock=lambda: now[0], sleep=sleep)
  job.write()
  assert stopped == [1] and now[0] < 3200 and image.content() == image.raw


@pytest.mark.parametrize('event', ['car', 'cancel'])
def test_the_last_look_is_right_before_the_first_write(image, event):
  now, before, off = [0.], image.path.read_bytes(), [True]
  job = image.job(safe=lambda: off[0], clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 600))
  read = job.device.read

  def slow(offset, length):
    if (offset, length) == (0, layout.HEAD):  # Reading the old table takes a while on a slow bridge.
      off[0], job.stopping = event != 'car', event == 'cancel'
    return read(offset, length)

  job.device.read = slow
  with pytest.raises((disk.DiskError, disk.Cancelled)):
    job.write()
  assert image.path.read_bytes() == before and image.source.halt


@pytest.mark.parametrize('wait', [60, 1500, 3300])
def test_a_drive_between_a_download_and_its_write_costs_no_patience(image, wait):
  """Back home the first request may fail while the network comes up."""
  now, off, failures = [0.], [True], []

  def sleep(seconds):
    now[0] += wait / 5
    off[0] = now[0] > wait
    time.sleep(.02)  # The download threads need a moment of real time.

  job = image.job(safe=lambda: off[0], clock=lambda: now[0], sleep=sleep)
  opener, store, stored = image.source.opener, job.store, []
  names = [row['packed_sha256'] + '.zst' for row in image.manifest['pieces']]
  late = set(names[4:]) - set(names[:4])  # The car starts when the fourth has arrived.

  def leave(piece, raw):
    if len(stored) == 3 and not failures:
      off[0] = False
      failures.append(1)
    store(piece, raw)
    stored.append(1)

  @contextlib.contextmanager
  def flaky(url):
    if len(failures) == 1 and now[0] > wait:
      failures.append(1)
      raise OSError('no route')
    with opener(url) as response:
      if not failures and url.rsplit('/', 1)[1] in late:

        def read(n):  # Still on the way when the car starts.
          for _ in range(1000):
            if image.source.halt:
              return b'x'
            time.sleep(.005)
          pytest.fail('It went on')
        yield types.SimpleNamespace(read=read)
      else:
        yield response

  job.store, image.source.opener = leave, flaky
  job.write()
  assert len(failures) == 2 and image.content() == image.raw


def test_the_wait_after_a_failure_also_stops_the_other_download(image):
  """One download failed, the other still runs, and the network turns into mobile data meanwhile."""
  link, halted, stuck, failed, waits = ['wifi'], [], threading.Event(), [], []
  pieces = image.manifest['pieces']
  opener = image.source.opener

  @contextlib.contextmanager
  def mixed(url):
    if pieces[2]['packed_sha256'] in url and not failed:
      assert stuck.wait(5)
      failed.append(1)
      raise OSError('reset')
    with opener(url) as response:
      if pieces[3]['packed_sha256'] in url and not stuck.is_set():
        stuck.set()

        def read(n):
          for _ in range(1000):
            if image.source.halt:
              halted.append(link[0])
              return b'x'
            time.sleep(.005)
          pytest.fail('It went on')
        yield types.SimpleNamespace(read=read)
      else:
        yield response

  def sleep(seconds):
    waits.append(image.source.halt)
    link[0] = 'wifi' if halted else 'mobile'
    time.sleep(.01)

  image.source.opener = mixed
  job = image.job(link=lambda: link[0], sleep=sleep)
  job.write()
  assert halted == ['mobile'] and failed and waits[:2] == [False, True] and image.content() == image.raw


def test_a_running_download_stops_with_the_permission(image):
  reads = []

  def read(n):
    reads.append(n)
    image.source.halt = len(reads) == 2
    return b'x' * 100

  image.source.opener = lambda url: contextlib.nullcontext(types.SimpleNamespace(read=read))
  with pytest.raises(OSError, match='Paused'):
    image.source.piece(image.manifest['pieces'][0])
  assert len(reads) == 2
  with pytest.raises(disk.Paused):  # Still not allowed: no connection at all.
    image.source.manifest()
  assert len(reads) == 2


def test_the_list_of_pieces_waits_for_the_network_too(image, monkeypatch):
  now = [0.]
  image.fail['manifest.json'] = [OSError('gone'), OSError('gone')]
  job = image.job(clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s))
  job.manifest = None
  with pytest.raises(disk.DiskError, match='small'):
    job.prepare()
  monkeypatch.setattr(disk, 'smallest_disk', lambda manifest: job.device.size)
  job.prepare()
  assert job.manifest == image.manifest and job.log[0]['stage'] == 'check'  # The page knows this process from its first moment.
  image.fail['manifest.json'] = [OSError('gone')] * 1000
  with pytest.raises(disk.DiskError, match='download'):
    job.prepare()


def test_tables_are_read_back(image):
  """A bridge that only says that it wrote."""
  guids = {1: LINUX, 2: LINUX, 10: LINUX}
  for ignored in ('head', 'tail'):
    for action in ('erase', 'write'):
      image.path.write_bytes(b'\xff' * (48 * MIB))
      device = disk.Device(image.path, writable=True)
      original = device.write
      device.write = lambda offset, data, original=original, ignored=ignored: None if (offset == 0) == (ignored == 'head') else original(offset, data)
      with pytest.raises(disk.DiskError, match='unreliable'):
        if action == 'erase':
          device.erase_tables()
        else:
          device.write_tables(*layout.build(PARTITIONS, device.size, LINUX, guids))
      device.close()
      if (action, ignored) == ('write', 'tail'):  # Without its backup the primary never appears.
        assert layout.parse(image.path.read_bytes()[:MIB]) is None


def test_mobile_data_is_never_used_without_being_asked(image):
  now, before = [0.], image.path.read_bytes()
  job = image.job(link=lambda: 'mobile', clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60))
  image.requests.clear()
  with pytest.raises(disk.DiskError, match='waited: mobile'):
    job.write()
  assert not image.requests and image.path.read_bytes() == before


def test_cancel(image):
  job = image.job()
  original = job.store

  def store(piece, raw):
    original(piece, raw)
    job.stopping = True

  job.store = store
  with pytest.raises(disk.Cancelled):
    job.write()
  assert layout.parse(image.path.read_bytes()[:MIB]) is None and job.resumable()


def damage(image, index):
  offset = image.manifest['pieces'][index]['extents'][0][0]
  with image.path.open('r+b') as stream:
    stream.seek(offset)
    byte = stream.read(1)
    stream.seek(offset)
    stream.write(bytes([byte[0] ^ 255]))


def test_a_wrong_piece_is_written_once_more(image):
  job = image.job()
  job.write()
  damage(image, 3)
  job.verify()
  assert image.content() == image.raw


def test_a_disk_that_does_not_keep_its_data_is_refused(image):
  job = image.job()
  job.write()
  store = job.store

  def forgetful(piece, raw):
    store(piece, raw)
    job.device.flush()
    damage(image, 3)

  damage(image, 3)
  job.store = forgetful
  with pytest.raises(disk.DiskError, match='unreliable'):
    job.verify()


@pytest.mark.parametrize('change', [
  lambda m: m['pieces'][0]['extents'][0].__setitem__(0, 0), lambda m: m['pieces'][0]['extents'][0].__setitem__(0, 1 << 40),
  lambda m: m['pieces'][1]['extents'][0].__setitem__(0, MIB), lambda m: m['pieces'][0]['extents'][0].__setitem__(1, 100),
  lambda m: m.update(version='2.0-test'), lambda m: m.update(root=2), lambda m: m['pieces'][0].update(size=5)])
def test_manifest_must_stay_inside_the_image(image, change):
  value = json.loads(image.files['manifest.json'])
  change(value)
  data = json.dumps(value).encode()
  with pytest.raises((disk.DiskError, ValueError)):
    disk.check_manifest(data, {**image.release, 'manifest': hashlib.sha256(data).hexdigest()})
  with pytest.raises(disk.DiskError, match='image'):
    disk.check_manifest(data, image.release)


def test_tables_reach_the_very_end_of_the_disk(image):
  guids = {1: LINUX, 2: LINUX, 10: LINUX}
  for extra in (0, 512, 4096, 5 * 512):  # USB bridges report odd sizes.
    image.path.write_bytes(b'\xff' * (48 * MIB + extra))
    device = disk.Device(image.path, writable=True)
    device.erase_tables()
    device.write_tables(*layout.build(PARTITIONS, device.size, LINUX, guids))
    device.close()
    data = image.path.read_bytes()
    assert layout.parse(data[:MIB])['partitions'][0]['end'] == layout.grown_end(len(data))
    assert data[-512:-504] == b'EFI PART'
    assert data[MIB:MIB + 4096] == b'\xff' * 4096


# ---- Identity

class Mounted:
  def __init__(self, root):
    self.root = root

  @contextlib.contextmanager
  def __call__(self, device, path, offset, size, steady, still):
    assert (offset, size) == (8192 * 512, 24 * MIB)
    yield self.root
    steady(still)


@pytest.fixture
def prepared(image, tmp_path, monkeypatch):
  root, state = tmp_path / 'root', tmp_path / 'state'
  (root / 'boot/extlinux').mkdir(parents=True)
  (root / 'etc').mkdir()
  (root / 'opt/hl-jetson-usb').mkdir(parents=True)
  (root / 'boot/extlinux/extlinux.conf').write_text('root=PARTUUID=' + PARTITIONS[0]['guid'] + '\n')
  (root / 'etc/fstab').write_text(f'PARTUUID={PARTITIONS[0]["guid"]} /\nPARTUUID={PARTITIONS[2]["guid"]} /boot/efi\n')
  image.manifest['root_guid_in'] = {'boot/extlinux/extlinux.conf': 1, 'etc/fstab': 1}
  monkeypatch.setattr(disk, 'mounted', Mounted(root))
  monkeypatch.setattr(disk, 'WORK', tmp_path / 'work')
  monkeypatch.setattr(disk, 'as_comma', contextlib.nullcontext)
  for name in ('register', 'activate', 'sweep', 'forget', 'abandon'):
    monkeypatch.setattr(getattr(disk, name), '__defaults__', (contextlib.nullcontext,))
  monkeypatch.setattr(disk.os, 'chown', lambda *_: None)
  return types.SimpleNamespace(image=image, root=root, state=state)


def test_finished_disk_is_paired_with_this_comma(prepared):
  image, root, state = prepared.image, prepared.root, prepared.state
  job = image.job()
  job.write()
  job.verify()
  name = disk.finish(job, 'x', state)
  table = layout.parse(image.path.read_bytes()[:MIB])
  guids = {p['number']: p['guid'] for p in table['partitions']}
  assert not {p['guid'] for p in PARTITIONS} & set(guids.values())
  assert guids[1] in (root / 'boot/extlinux/extlinux.conf').read_text()
  fstab = (root / 'etc/fstab').read_text()
  assert guids[1] in fstab and guids[10] in fstab
  machine = root / 'etc/machine-id'
  assert re.fullmatch('[0-9a-f]{32}\n', machine.read_text()) and machine.stat().st_mode & 0o777 == 0o444
  folder = root / 'opt/hl-jetson-usb'
  assert (folder / 'host_key').stat().st_mode & 0o777 == 0o600 and 'PRIVATE KEY' in (folder / 'host_key').read_text()
  config = json.loads((state / 'v3' / name / 'config.json').read_text())
  assert v3_usb.identity(config, name) == ('jetlink', config['host'])
  derived = manage_jetson.run(['ssh-keygen', '-y', '-P', '', '-f', str(folder / 'host_key')])
  assert manage_jetson.public_key(derived) == config['host']
  allowed = (folder / 'authorized_keys').read_text()
  assert allowed.startswith('restrict,pty,from="192.168.60.1,192.168.55.100" ssh-ed25519 ')
  assert manage_jetson.public_key((state / 'v3' / name / 'id_ed25519.pub').read_text()) in allowed
  assert v3_usb.enrolled(state) and v3_usb.names(state) == ('nx', 'nano', name) and v3_usb.net.sharing_boards(state) == [name]
  assert not any('host_key' in str(p) for p in (state / 'v3').rglob('*'))


def fresh_root(prepared):
  for path in [*(prepared.root / 'opt/hl-jetson-usb').iterdir(), prepared.root / 'etc/machine-id']:
    path.unlink(missing_ok=True)
  for path in ('boot/extlinux/extlinux.conf', 'etc/fstab'):
    (prepared.root / path).write_text(f'{PARTITIONS[0]["guid"]}\n{PARTITIONS[2]["guid"] if "fstab" in path else ""}')


def test_only_the_erased_disk_loses_its_pairing(prepared):
  """Two SSDs in one enclosure have the same name and serial number. Both must keep working."""
  image, state = prepared.image, prepared.state
  manual = v3_usb.directory(state, 'nx')
  manual.mkdir(parents=True)
  (manual / 'config.json').write_text('{}')
  names, contents, blank = [], {}, image.path.read_bytes()
  for which in ('first', 'second', 'first'):
    image.path.write_bytes(contents.get(which, blank))
    fresh_root(prepared)
    job = image.job(erased=lambda table: disk.forget(state, INFO, table))
    job.write()
    names.append(disk.finish(job, 'x', state))
    job.device.close()
    contents[which] = image.path.read_bytes()
  # The first disk was made again: its old keys are the last ones to be tried.
  assert v3_usb.names(state) == ('nx', 'nano', names[2], names[1], names[0])
  assert (manual / 'config.json').read_text() == '{}'
  # A copy on another SSD has the same table. Erasing the copy leaves the first one alone.
  table = layout.parse(contents['first'][:MIB])['guid']
  disk.forget(state, {**INFO, 'size': 1 << 40}, table)
  assert v3_usb.names(state)[2] == names[2]
  # A copy that even has the same size, in the same enclosure, cannot be told apart. The keys only move to the end.
  disk.forget(state, {**INFO, 'serial': 'another enclosure'}, table)
  assert v3_usb.names(state)[2] == names[1] and names[2] in v3_usb.names(state)[3:] and (v3_usb.directory(state, names[2]) / 'config.json').is_file()


@pytest.mark.parametrize('trouble', ['json', 'read', 'everything'])
def test_an_unreadable_registration_does_not_stop_a_new_disk(prepared, monkeypatch, trouble):
  """It belongs to another SSD, and this one is erased already."""
  from tools.jetlink import v3_usb  # noqa: TID251
  image, state = prepared.image, prepared.state
  first = image.job()
  first.write()
  disk.finish(first, 'x', state)
  first.device.close()
  before = layout.parse(image.path.read_bytes()[:MIB])
  folders = {name: v3_usb.directory(state, name) for name in ('disk-00000001', 'disk-00000002', 'disk-00000003')}
  for name, folder in folders.items():
    folder.mkdir(parents=True)
    (folder / 'config.json').write_text('{}')
    (folder / 'disk.json').write_text(json.dumps({'size': INFO['size'], 'table': before['guid'] if name == 'disk-00000002' else 'another'}))
  if trouble == 'json':
    for name in ('disk-00000001', 'disk-00000003'):
      (folders[name] / 'disk.json').write_text('{')
  read = Path.read_text

  def broken(self, *a, **k):
    if self.name == 'disk.json' and (trouble == 'everything' or trouble == 'read' and self.parent.name != 'disk-00000002'):
      raise OSError(5, 'I/O error')
    return read(self, *a, **k)
  monkeypatch.setattr(Path, 'read_text', broken)
  if trouble == 'everything':
    monkeypatch.setattr(v3_usb, 'names', lambda state: broken(state / 'disk.json'))
  job = image.job(erased=lambda table: disk.forget(state, INFO, table))
  job.write()
  job.verify()
  erased = [name for name, folder in folders.items() if (folder / v3_usb.ERASED).exists()]
  assert image.content() == image.raw and erased == ([] if trouble == 'everything' else ['disk-00000002'])
  assert all((folder / 'disk.json').exists() for folder in folders.values())


def test_registrations_of_erased_disks_do_not_pile_up(prepared):
  """The four that were erased last stay, in that order. A copy of one of them counts as erased again."""
  state, now = prepared.state, [1e9]
  names = {letter: f'disk-{index:08x}' for index, letter in enumerate('ABCDEFG')}
  for letter, name in names.items():
    disk.register(state, name, manage_jetson.init_key(prepared.root / letter), INFO, f'table-{letter}', '1')
  for letter in 'ABCDAEF':
    disk.forget(state, INFO, f'table-{letter}')
    for path in (state / 'v3').glob('disk-*/' + v3_usb.ERASED):
      if path.stat().st_mtime > 1.1e9:  # Now has a coarse clock.
        now[0] += 1
        os.utime(path, (now[0], now[0]))
  assert v3_usb.names(state)[2:] == tuple(names[letter] for letter in 'GFEAD')


@pytest.mark.parametrize('how', ['lost', 'cancel', 'car'])
def test_nothing_starts_after_a_problem_right_before_the_table(prepared, how):
  image, state = prepared.image, prepared.state
  off, now = [True], [0.]
  job = image.job(safe=lambda: off[0], clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 600))
  job.write()
  real, before = job.device.read, None

  def read(offset, length):
    nonlocal before
    if offset < 40 * MIB:
      return real(offset, length)
    before = image.path.read_bytes()
    if how == 'lost':
      raise disk.DiskError('lost')
    off[0], job.stopping = how != 'car', how == 'cancel'
    return real(offset, length)

  job.device.read = read
  with pytest.raises((disk.DiskError, disk.Cancelled)):
    disk.finish(job, 'x', state)
  assert v3_usb.names(state) == v3_usb.BOARDS and image.path.read_bytes() == before and layout.parse(before[:MIB]) is None


@pytest.mark.parametrize('broken', ['read', 'different'])
def test_a_disk_that_may_boot_stays_paired(prepared, broken):
  image, state = prepared.image, prepared.state
  job = image.job()
  job.write()
  original, written = job.device.write, []

  def write(offset, data):
    original(offset, data)
    if offset == 0:
      written.append(1)
      if broken == 'read':
        job.device.read = lambda *_: (_ for _ in ()).throw(disk.DiskError('lost'))
      else:
        job.device.read = lambda offset, length: b'\0' * length

  job.device.write = write
  with pytest.raises(disk.DiskError, match='lost' if broken == 'read' else 'unreliable'):
    disk.finish(job, 'x', state)
  assert written and layout.parse(image.path.read_bytes()[:MIB]) and v3_usb.enrolled(state)


def test_a_power_cut_before_the_table_leaves_no_registration(prepared, monkeypatch):
  """Nothing cleans up then. The next attempt does."""
  image, state = prepared.image, prepared.state
  job = image.job()
  job.write()
  monkeypatch.setattr(disk, 'personalize', lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
  real = disk.abandon
  monkeypatch.setattr(disk, 'abandon', lambda *_: None)
  with pytest.raises(KeyboardInterrupt):
    disk.finish(job, 'x', state)
  left = v3_usb.names(state)[-1]
  assert left.startswith('disk-') and not v3_usb.enrolled(state)
  monkeypatch.setattr(disk, 'abandon', real)
  disk.sweep(state)
  assert v3_usb.names(state) == v3_usb.BOARDS


@pytest.mark.parametrize('when', ['first', 'mounted'])
def test_driving_off_before_the_setup_changes_nothing(prepared, monkeypatch, when):
  image, state = prepared.image, prepared.state
  now, off = [0.], [True]
  job = image.job(safe=lambda: off[0], clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 600))
  job.write()
  before = {p: p.read_bytes() for p in prepared.root.rglob('*') if p.is_file()}
  mount = disk.mounted

  @contextlib.contextmanager
  def slow(*args):
    with mount(*args) as root:
      off[0] = when == 'first'
      yield root
      off[0] = False

  off[0] = when != 'first'
  monkeypatch.setattr(disk, 'mounted', slow)
  with pytest.raises(disk.DiskError, match='waited'):
    disk.finish(job, 'x', state)
  assert before == {p: p.read_bytes() for p in prepared.root.rglob('*') if p.is_file()} and not v3_usb.enrolled(state)
  assert layout.parse(image.path.read_bytes()[:MIB]) is None


def test_leaving_p_during_the_setup_stops_before_the_next_file(prepared, monkeypatch):
  image, parked, late = prepared.image, [True], []
  job = image.job(safe=lambda: parked[0], sleep=lambda _: parked.__setitem__(0, True))
  job.write()
  put = disk.put

  def leaving(path, *args):
    if not parked[0]:
      late.append(path.name)
    put(path, *args)
    parked[0] = False
  monkeypatch.setattr(disk, 'put', leaving)
  disk.finish(job, 'x', prepared.state)
  assert not late and layout.parse(image.path.read_bytes()[:MIB])


def test_leaving_p_while_a_file_is_read_does_not_change_it(prepared, monkeypatch):
  image, parked, late = prepared.image, [True], []
  job = image.job(safe=lambda: parked[0], sleep=lambda _: parked.__setitem__(0, True))
  job.write()
  read, put = Path.read_text, disk.put

  def leaving(path, *args, **kw):
    if path.name in ('extlinux.conf', 'fstab') and prepared.root in path.parents:
      parked[0] = False
    return read(path, *args, **kw)

  def written(path, *args):
    if not parked[0]:
      late.append(path.name)
    put(path, *args)
  monkeypatch.setattr(Path, 'read_text', leaving)
  monkeypatch.setattr(disk, 'put', written)
  disk.finish(job, 'x', prepared.state)
  assert not late and layout.parse(image.path.read_bytes()[:MIB])


def test_leaving_p_during_the_pairing_waits_with_the_mount(image, monkeypatch, tmp_path):
  parked, ran = [True], []
  job = image.job(safe=lambda: parked[0], sleep=lambda _: parked.__setitem__(0, True))
  loop = tmp_path / 'loop'
  loop.write_bytes(job.device.read(8192 * 512, disk.PAGE))

  def run(*args, **_):
    ran.append((args[0], parked[0]))
    if args[0] == 'losetup':
      parked[0] = False
    return str(loop)
  monkeypatch.setattr(disk, 'WORK', tmp_path / 'work')
  monkeypatch.setattr(disk, 'run', run)
  monkeypatch.setattr(disk, 'looked_at', lambda *_: 0)
  monkeypatch.setattr(disk.subprocess, 'run', lambda *args, **_: None)
  with disk.mounted(job.device, str(image.path), 8192 * 512, 1 << 20, job.steady, job.still):
    pass
  assert ran == [('losetup', True), ('mount', True), ('umount', True)]


def test_a_failed_setup_leaves_no_table_and_no_pairing(prepared, monkeypatch):
  image, state = prepared.image, prepared.state
  job = image.job()
  job.write()
  (prepared.root / 'etc/fstab').write_text('nothing here\n')
  with pytest.raises(disk.DiskError, match='image'):
    disk.finish(job, 'x', state)
  assert layout.parse(image.path.read_bytes()[:MIB]) is None and v3_usb.names(state) == v3_usb.BOARDS
  assert not v3_usb.enrolled(state)


def test_release_file_is_checked(tmp_path):
  path = tmp_path / 'image.json'
  assert disk.load_release(path) is None
  for value in ({}, {'format': 2}, {'format': 1, 'version': '../x', 'manifest': 'a' * 64}, {'format': 1, 'version': '1.0-1', 'manifest': 'zz'}):
    path.write_text(json.dumps(value))
    assert disk.load_release(path) is None
  path.write_text(json.dumps({'format': 1, 'version': '1.0-1', 'manifest': 'a' * 64}))
  assert disk.load_release(path)['version'] == '1.0-1'


@pytest.mark.parametrize('kind,metered,expected', [
  ('wifi', 'no', 'wifi'), ('ethernet', 'no (guessed)', 'wifi'), ('gsm', 'no', 'mobile'), ('wifi', 'yes (guessed)', 'metered'), ('ppp', '', 'mobile')])
def test_network_kind(kind, metered, expected):
  def command(*args, **_):
    return json.dumps([{'dev': 'x0'}]) if args[0] == 'ip' else kind if 'GENERAL.TYPE' in args else metered
  assert disk.network(command) == expected


def test_network_missing():
  def command(*args, **_):
    raise RuntimeError
  assert disk.network(command) == 'none'


@pytest.fixture
def service(prepared, monkeypatch, tmp_path):
  """execute() itself, on a file instead of a disk."""
  found = prepared.image
  Manager(monkeypatch, tmp_path)
  monkeypatch.setattr(disk, 'STATE', prepared.state)
  monkeypatch.setattr(disk, 'STATUS', tmp_path / 'status.json')
  monkeypatch.setattr(disk, 'LOCK', tmp_path / 'lock')
  monkeypatch.setattr(disk, 'load_release', lambda: found.source.release)
  monkeypatch.setattr(disk, 'source_for', lambda release: found.source)
  number = found.path.stat().st_rdev
  info = {**INFO, 'number': f'{disk.os.major(number)}:{disk.os.minor(number)}'}
  monkeypatch.setattr(disk, 'choose', lambda name, token: info)
  monkeypatch.setattr(disk, 'describe', lambda name: info)
  monkeypatch.setattr(disk, 'fingerprint', lambda *_: 'b' * 32)
  monkeypatch.setattr(disk, 'detach', lambda *_: None)
  monkeypatch.setattr(disk, 'smallest_disk', lambda manifest: 0)
  monkeypatch.setattr(disk.comma_job, 'available', lambda: 2 << 30)
  for name in ('remember', 'room'):
    monkeypatch.setattr(getattr(disk, name), '__defaults__', (contextlib.nullcontext,))

  class Device(disk.Device):
    def __init__(self, path, **kw):
      super().__init__(found.path, **kw)
  monkeypatch.setattr(disk, 'Device', Device)

  class Job(disk.Job):
    def __init__(self, *args, **kw):
      super().__init__(*args, link=lambda: 'wifi', sleep=lambda s: pytest.fail('nothing to wait for'), **kw)
  monkeypatch.setattr(disk, 'Job', Job)
  car = disk.Car
  monkeypatch.setattr(disk, 'Car', lambda in_p, **kw: car(in_p, off=lambda: True, **kw))
  monkeypatch.setattr(disk.signal, 'signal', lambda *_: None)
  found.last = prepared.state / disk.LAST
  found.go = lambda: disk.execute('sdz', 'b' * 32, 'wifi', version=found.source.release['version'])
  return found


def ends(monkeypatch, name, error):
  """The job really runs until this step of it."""
  def step(job, *_):
    raise error
  monkeypatch.setattr(disk.Job, name, step)


def kept(service):
  return json.loads(service.last.read_text()) if service.last.exists() else None


def test_a_job_that_a_power_cut_ended_is_still_known_afterwards(service, monkeypatch):
  seen, verify = [], disk.Job.verify
  monkeypatch.setattr(disk.Job, 'verify', lambda job: (seen.append(kept(service)), verify(job)))
  monkeypatch.setattr(disk, 'finish', lambda *_, **__: 'disk-1')
  service.go()
  assert seen[0]['state'] == 'running' and seen[0]['disk'] == {k: INFO[k] for k in ('vendor', 'model', 'size')} and seen[0]['at'] > 1e9
  assert kept(service) is None and json.loads(disk.STATUS.read_text())['state'] == 'done'  # Nothing to tell any more


def test_the_reason_of_a_failed_job_is_kept_and_only_the_owners_stop_removes_it(service, monkeypatch):
  ends(monkeypatch, 'fetch_all', disk.DiskError('lost'))
  with pytest.raises(SystemExit):
    service.go()
  assert kept(service)['state'] == 'error' and kept(service)['code'] == json.loads(disk.STATUS.read_text())['code'] == 'lost'
  ends(monkeypatch, 'fetch_all', disk.Cancelled())
  service.go()   # systemd stops it like this when the comma turns off, too
  assert kept(service)['state'] == 'running'
  monkeypatch.setattr(disk, 'running', lambda: True)
  monkeypatch.setattr(disk, 'run', lambda *_, **__: None)
  disk.cancel()
  assert kept(service) is None


def test_stopping_before_the_erasing_keeps_what_another_job_left(service, monkeypatch):
  service.last.parent.mkdir(exist_ok=True)
  service.last.write_text('{"code": "lost", "pid": 1}')
  ends(monkeypatch, 'answer', disk.Cancelled())
  service.go()
  monkeypatch.setattr(disk, 'run', lambda *_, **__: None)
  disk.cancel()
  assert json.loads(disk.STATUS.read_text())['state'] == 'cancelled' and kept(service)['code'] == 'lost'
  service.last.write_text('{')
  disk.cancel()


@pytest.mark.parametrize('written', [False, True])
def test_a_stop_around_the_first_write_is_kept_only_when_something_was_written(service, monkeypatch, written):
  service.last.parent.mkdir(exist_ok=True)
  service.last.write_text('{"code": "lost"}')
  write, calls = disk.Device.write, []

  def left(device, offset, data):
    if calls:
      raise disk.Cancelled
    calls.append(offset)
    if written:
      write(device, offset, data)
    raise disk.Left
  monkeypatch.setattr(disk.Device, 'write', left)
  gate = disk.Job.gate

  def stop(job, *args, **kw):
    if calls:
      raise disk.Cancelled
    return gate(job, *args, **kw)
  monkeypatch.setattr(disk.Job, 'gate', stop)
  service.go()
  assert calls == [0] and kept(service).get('state') == ('running' if written else None)
  assert disk.contents(service.path.read_bytes()[:layout.HEAD]).get('unfinished', False) is written


def test_nothing_is_erased_once_the_comma_is_about_to_restart(service, monkeypatch, tmp_path):
  assert not disk.leaving(tmp_path / 'none')
  (tmp_path / 'params').mkdir()
  for name in ('DoReboot', 'DoShutdown', 'DoUninstall'):
    for value, expected in ((b'0', False), (b'', False), (b'1', True)):
      (tmp_path / 'params' / name).write_bytes(value)
      assert disk.leaving(tmp_path / 'params') is expected
    (tmp_path / 'params' / name).unlink()
  before, asked, room = service.path.read_bytes(), [], disk.room
  monkeypatch.setattr(disk, 'room', lambda state: (room(state), asked.append(1)))
  monkeypatch.setattr(disk, 'leaving', lambda: bool(asked))  # Only then: the last look comes after everything that takes time.
  with pytest.raises(SystemExit):
    service.go()
  assert json.loads(disk.STATUS.read_text())['code'] == 'leaving' and service.path.read_bytes() == before
  assert kept(service) is None


@pytest.mark.parametrize('left, limit, code', [(None, 128 << 20, 'memory'), (100 << 20, None, 'memory'), (2 << 30, 1 << 30, None), (None, None, 'memory')])
def test_without_enough_memory_nothing_is_erased(service, monkeypatch, left, limit, code):
  before = service.path.read_bytes()
  monkeypatch.setattr(disk.comma_job, 'available', lambda: left)
  monkeypatch.setattr(disk.comma_job, 'limit', lambda: limit)
  with pytest.raises(SystemExit) if code else contextlib.nullcontext():
    service.go()
  assert json.loads(disk.STATUS.read_text()).get('code') == code
  if code:
    assert service.path.read_bytes() == before and kept(service) is None
    shown = job_log.read(disk.STATE, json.loads(disk.STATUS.read_text())['log'])['lines'][-1]
    assert shown['detail'] == ('limit 128 MB' if limit else 'left 100 MB' if left else 'left unknown')


def test_the_memory_is_looked_at_again_right_before_the_erasing(service, monkeypatch):
  before, left = service.path.read_bytes(), [800 << 20]
  monkeypatch.setattr(disk.comma_job, 'available', lambda: left[0])
  monkeypatch.setattr(disk, 'room', lambda *_: left.__setitem__(0, 96 << 20))  # Something else took it after the first piece had come.
  with pytest.raises(SystemExit):
    service.go()
  assert json.loads(disk.STATUS.read_text())['code'] == 'memory' and service.path.read_bytes() == before and kept(service) is None


def test_the_memory_is_looked_at_before_the_first_piece_is_unpacked(service, monkeypatch):
  monkeypatch.setattr(disk.comma_job, 'available', lambda: 12 << 20)
  monkeypatch.setattr(disk.Source, 'unpack', staticmethod(lambda *_: pytest.fail('that needs memory')))
  with pytest.raises(SystemExit):
    service.go()
  assert json.loads(disk.STATUS.read_text())['code'] == 'memory'


@pytest.mark.parametrize('step, code', [('prepare', 'memory'), ('verify', 'unexpected')])
def test_no_memory_for_a_piece_says_so_while_the_old_system_is_there(service, monkeypatch, step, code):
  ends(monkeypatch, step, MemoryError())
  with pytest.raises(SystemExit):
    service.go()
  assert json.loads(disk.STATUS.read_text())['code'] == code and (kept(service) is None) == (step == 'prepare')


def story(service):
  value = json.loads(disk.STATUS.read_text())
  lines = job_log.read(disk.STATE, value['log'])['lines']
  return [(line['event'], line.get('stage') or line.get('reason') or line.get('code') or line.get('why')) for line in lines]


def test_the_log_of_a_job_tells_every_step(service, monkeypatch):
  service.go()
  assert story(service) == [('start', None), ('stage', 'check'), ('erased', None), ('stage', 'write'), ('stage', 'verify'), ('stage', 'setup'),
                            ('stage', 'finish'), ('done', None)]


def test_the_log_of_a_failed_job_says_where_and_why(service, monkeypatch):
  put, calls = disk.os.pwritev, []

  def pwritev(*args):
    calls.append(args[2])
    if len(calls) > 3:
      raise OSError(5, 'Input/output error')
    return put(*args)
  monkeypatch.setattr(disk.os, 'pwritev', pwritev)
  with pytest.raises(SystemExit):
    service.go()
  name = json.loads(disk.STATUS.read_text())['log']
  assert kept(service)['log'] == name  # Also after a restart of the comma
  first, *_, last = job_log.read(disk.STATE, name)['lines']
  assert first['event'] == 'start'
  assert first['disk']['size'] == INFO['size'] and INFO['serial'] not in json.dumps(first) and INFO['model'] not in json.dumps(first)
  assert (last['event'], last['code'], last['stage'], last['detail']) == ('error', 'lost', 'write', 'OSError 5 Input/output error')
  assert re.fullmatch(r'jetson_disk\.py:\d+ _transfer < jetson_disk\.py:\d+ \w+ < jetson_disk\.py:\d+ \w+', last['where'])


@pytest.mark.parametrize('error', [ValueError('https://demo.example/?sig=DEMO'), disk.DiskError('download', OSError('https://demo.example/?sig=DEMO')),
                                   RuntimeError('mount failed: DEMO')])
def test_the_log_has_no_words_of_others(service, monkeypatch, error):
  ends(monkeypatch, 'fetch_all', error)
  with pytest.raises(SystemExit):
    service.go()
  name = json.loads(disk.STATUS.read_text())['log']
  assert 'DEMO' not in (disk.STATE / job_log.FOLDER / name).read_text() and job_log.read(disk.STATE, name)['lines'][-1]['event'] == 'error'


def test_an_address_of_the_server_is_kept_nowhere(service, monkeypatch):
  def piece(_):
    raise disk.http.client.BadStatusLine('https://demo.example/?sig=DEMO')
  monkeypatch.setattr(service.source, 'piece', piece)
  monkeypatch.setattr(disk, 'OFFLINE_LIMIT', -1)
  with pytest.raises(SystemExit):
    service.go()
  assert kept(service)['code'] == 'download' and kept(service)['detail'] == 'BadStatusLine' and 'DEMO' not in disk.STATUS.read_text()


@pytest.mark.parametrize('how', ['done', 'error', 'cancelled'])
def test_a_log_that_hangs_or_fails_changes_nothing_for_the_job(service, monkeypatch, how):
  """Everything that has to be known afterwards is on the disk and on the page before the last lines of the log."""
  monkeypatch.setattr(job_log, 'PATIENCE', 0)
  release, sync, seen = threading.Event(), job_log.Log.sync, []

  def hanging(log):
    release.wait(20)
    sync(log)
    raise OSError(5, 'close')
  monkeypatch.setattr(job_log.Log, 'sync', hanging)
  monkeypatch.setattr(job_log.Log, '__exit__', lambda log, *_: seen.append((json.loads(disk.STATUS.read_text())['state'], (kept(service) or {}).get('state'))))
  begun = disk.Job.begin
  monkeypatch.setattr(disk.Job, 'begin', lambda job, stage, total=0: (stage == 'write' and seen.append(kept(service)['state']), begun(job, stage, total)))
  if how != 'done':
    ends(monkeypatch, 'verify', OSError(5, 'x') if how == 'error' else disk.Cancelled())
  with pytest.raises(SystemExit) if how == 'error' else contextlib.nullcontext():
    service.go()
  release.set()
  assert seen == ['running', {'done': ('done', None), 'error': ('error', 'error'), 'cancelled': ('cancelled', 'running')}[how]]


def test_an_erased_ssd_is_known_before_the_log_hears_of_it(service, monkeypatch):
  add, seen = job_log.Log.add, []
  monkeypatch.setattr(job_log.Log, 'add', lambda log, event, **values: (seen.append((event, (kept(service) or {}).get('state'))), add(log, event, **values)))
  ends(monkeypatch, 'verify', OSError(5, 'x'))
  with pytest.raises(SystemExit):
    service.go()
  assert ('erased', 'running') in seen and seen[-1] == ('error', 'error')


@pytest.mark.parametrize('words,why', [('AutomaticShutdown low_voltage 2026-12-25 03:00:00', 'low_voltage'), ('DoReboot 2026-12-25', 'DoReboot'),
                                       ('', None), (None, None)])
def test_the_log_says_why_the_comma_ended_the_job(service, monkeypatch, tmp_path, words, why):
  if words is not None:
    (tmp_path / 'LastManagerExitReason').write_text(words)
  monkeypatch.setattr(disk.why, '__defaults__', (tmp_path,))
  ends(monkeypatch, 'fetch_all', disk.Cancelled())
  service.go()
  assert story(service)[-1] == ('stopped', why)


def test_waits_and_downloads_are_in_the_log(image):
  lines, reasons = [], ['car', 'car', 'offline', None]
  job = image.job(story=types.SimpleNamespace(add=lambda event, **values: lines.append((event, *values.values()))))
  job.car = lambda: reasons.pop(0) if reasons else None
  job.gate()
  for error in (OSError('one'), OSError('two'), ValueError('three'), None, None, ValueError('three'), None):
    job.failed(error)
  assert [line if line[0] != 'go' else 'go' for line in lines] == [('wait', 'car'), ('wait', 'offline'), 'go', ('retry', 'OSError'), ('retry', 'ValueError'),
                                                                  'go', ('retry', 'ValueError'), 'go']


def test_a_download_that_works_again_and_fails_again_is_told_twice(image):
  lines, job = [], image.job(story=types.SimpleNamespace(add=lambda event, **values: lines.append(event)))
  get, asked = image.source.fetch, []

  def fetch(piece):
    asked.append(piece['sha256'])
    if asked.count(piece['sha256']) == 1:
      raise OSError('no')
    return get(piece)
  image.source.fetch = fetch
  job.manifest = image.manifest
  for index in range(2):
    job.fetch_all([index])
  assert lines == ['retry', 'go'] * 2 and job.position()['done'] == sum(piece['size'] for piece in image.manifest['pieces'][:2])


def test_the_last_look_waits_for_a_request_that_is_on_its_way(tmp_path):
  from openpilot.system.hardware.automatic_shutdown import restart_lock
  taken = threading.Event()

  def update():
    with restart_lock(tmp_path):
      taken.set()
      time.sleep(0.2)
      (tmp_path / 'DoReboot').write_bytes(b'1')
  thread = threading.Thread(target=update)
  thread.start()
  assert taken.wait(5) and disk.leaving(tmp_path)
  thread.join()


def test_a_wait_before_the_first_write_asks_everything_again(service, monkeypatch):
  """Also with the marker of an earlier job, which can be next to tables that are whole."""
  with service.path.open('r+b') as stream:
    stream.seek(disk.MARKER_AT)
    stream.write(disk.attempt(service.source.release))
  before, tries = service.path.read_bytes(), []

  def erase_tables(*_):
    tries.append(1)
    raise disk.Left
  monkeypatch.setattr(disk.Device, 'erase_tables', erase_tables)
  monkeypatch.setattr(disk, 'leaving', lambda: bool(tries))
  with pytest.raises(SystemExit):
    service.go()
  assert tries == [1] and json.loads(disk.STATUS.read_text())['code'] == 'leaving' and service.path.read_bytes() == before


@pytest.mark.parametrize('how', ['small', 'download', 'storage'])
def test_a_job_that_erased_nothing_leaves_the_reason_of_the_ssd_that_waits(service, monkeypatch, how):
  service.last.parent.mkdir(exist_ok=True)
  service.last.write_text('{"code": "lost"}')
  monkeypatch.setattr(disk.Device, 'erase_tables', lambda *_: pytest.fail('nothing is erased'))
  if how == 'small':
    monkeypatch.setattr(disk, 'smallest_disk', lambda manifest: 1 << 60)
  elif how == 'download':
    ends(monkeypatch, 'answer', disk.DiskError('download'))
  else:
    monkeypatch.setattr(disk, 'room', lambda *_: (_ for _ in ()).throw(disk.DiskError('storage')))
  with pytest.raises(SystemExit):
    service.go()
  assert json.loads(disk.STATUS.read_text())['code'] == how and kept(service) == {'code': 'lost'}


@pytest.mark.parametrize('writes', [0, 1])
def test_an_ssd_that_failed_in_the_middle_of_the_erasing_is_kept_too(service, monkeypatch, writes):
  service.last.parent.mkdir(exist_ok=True)
  service.last.write_text('{"code": "drove"}')
  put, calls = disk.os.pwritev, []

  def pwritev(*args):
    calls.append(args[2])
    if len(calls) > writes:
      raise OSError(5, 'gone')
    return put(*args)
  monkeypatch.setattr(disk.os, 'pwritev', pwritev)
  with pytest.raises(SystemExit):
    service.go()
  assert kept(service)['code'] == ('lost' if writes else 'drove')


def test_an_ssd_that_is_partly_erased_is_never_called_untouched(service, monkeypatch):
  """4 KiB of the first write arrive, the job has to wait, and after that the comma has no room left."""
  put, erase, before, calls, rooms = disk.os.pwritev, disk.Device.erase_tables, service.path.read_bytes(), [], []

  def pwritev(fd, views, offset):
    calls.append(offset)
    return put(fd, [views[0][:4096]], offset)

  def erase_tables(device, marker):
    device.check = still
    erase(device, marker)

  def still():
    if calls:
      raise disk.Left

  def room(*_):
    rooms.append(1)
    if len(rooms) > 1:
      raise disk.DiskError('storage')
  monkeypatch.setattr(disk, 'room', room)
  monkeypatch.setattr(disk.os, 'pwritev', pwritev)
  monkeypatch.setattr(disk.Device, 'erase_tables', erase_tables)
  with pytest.raises(SystemExit):
    service.go()
  after = service.path.read_bytes()
  assert len(calls) == 1 and after[4096:] == before[4096:] and after != before
  assert json.loads(disk.STATUS.read_text())['code'] == kept(service)['code'] == 'storage-late'


@pytest.mark.parametrize('marked', [False, True])
@pytest.mark.parametrize('written', [False, True])
def test_the_wait_in_the_middle_of_the_erasing_is_kept_before_it_begins(service, monkeypatch, marked, written):
  """The power can go in it. An SSD that was not finished before says nothing about this job."""
  if marked:
    with service.path.open('r+b') as stream:
      stream.seek(disk.MARKER_AT)
      stream.write(disk.attempt(service.source.release))
  service.last.parent.mkdir(exist_ok=True)
  service.last.write_text('{"code": "lost"}')
  put, gate, calls, seen = disk.os.pwritev, disk.Job.gate, [], []

  def pwritev(*args):
    calls.append(args[2])
    return put(*args)

  def erase_tables(device, marker):
    device.check = still
    erase(device, marker)

  def still():
    if len(calls) == written:
      seen.append(None)
      raise disk.Left

  def wait(job, *args, **kw):
    if seen:
      seen.append(kept(service))
      raise disk.DiskError('waited')
    return gate(job, *args, **kw)
  erase = disk.Device.erase_tables
  monkeypatch.setattr(disk.os, 'pwritev', pwritev)
  monkeypatch.setattr(disk.Device, 'erase_tables', erase_tables)
  monkeypatch.setattr(disk.Job, 'gate', wait)
  with pytest.raises(SystemExit):
    service.go()
  assert len(calls) == written
  assert seen[-1].get('state') == ('running' if written else None)
  assert kept(service)['code'] == ('waited' if written else 'lost')


def test_the_last_report_does_not_depend_on_the_one_in_memory(service, monkeypatch):
  report = disk.save_status

  def full(value):
    if value['state'] in ('error', 'done'):
      raise OSError(28, 'full')
    report(value)
  monkeypatch.setattr(disk, 'save_status', full)
  fetch_all = disk.Job.fetch_all
  ends(monkeypatch, 'fetch_all', disk.DiskError('lost'))
  with pytest.raises(OSError):
    service.go()
  assert kept(service)['code'] == 'lost'
  monkeypatch.setattr(disk.Job, 'fetch_all', fetch_all)
  monkeypatch.setattr(disk, 'finish', lambda *_, **__: 'disk-1')
  with pytest.raises(OSError):
    service.go()
  assert kept(service) is None  # That SSD is whole.


def test_the_service_takes_the_report_over_before_it_looks_at_the_disk(service, monkeypatch):
  """What keeps the comma on asks whether the process of the report lives. The starter's does not."""
  disk.STATUS.write_text(json.dumps({'state': 'running', 'stage': 'check', 'pid': 1, 'updated': 0., 'version': '1'}))

  def look(*_):
    value = json.loads(disk.STATUS.read_text())
    assert value['pid'] == disk.os.getpid() and value['updated'] > 0 and value['stage'] == 'check'
    raise disk.DiskError('not-usb')
  monkeypatch.setattr(disk, 'choose', look)
  with pytest.raises(SystemExit):
    service.go()
  assert json.loads(disk.STATUS.read_text())['code'] == 'not-usb'
  for value in ('{"state": "error"}', '[]', '{'):
    disk.STATUS.write_text(value)
    disk.take_over()
    assert disk.STATUS.read_text() == value


def test_a_full_or_read_only_data_partition_does_not_stop_a_job(service, monkeypatch, tmp_path):
  (tmp_path / 'file').write_text('')
  monkeypatch.setattr(disk, 'STATE', tmp_path / 'file' / 'state')
  disk.remember({'state': 'running'})
  disk.remember(None)


def test_status_words_exist_for_every_code():
  text = Path(disk.__file__).read_text()
  import re
  codes = set(re.findall(r"DiskError\('([a-z-]+)'", text)) | {'unexpected', 'stopped', 'busy', 'open'}
  page = (Path(disk.__file__).parents[2] / 'openpilot/selfdrive/carrot/web/js/translations/ko.js').read_text()
  missing = [code for code in codes if f'jetson_disk_error_{code.replace("-", "_")}' not in page]
  assert not missing
