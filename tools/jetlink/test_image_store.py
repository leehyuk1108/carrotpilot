"""The image that is downloaded ahead of time, and an SSD that is made from it without a network."""
import ast
import contextlib
import errno
import gc
import io
import json
from pathlib import Path
import threading
import types
import weakref

import pytest

from tools.jetlink import image_download, image_store, jetson_disk as disk  # noqa: TID251 - top-level JetLink tools
from tools.jetlink.test_jetson_disk import Image, no_firmware_files  # noqa: F401, TID251

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def image(tmp_path):
  return Image(tmp_path)


@pytest.fixture
def store(tmp_path):
  return image_store.Store(tmp_path / 'store')


class World:
  """Time only passes in sleep()."""

  def __init__(self, image, store, **kw):
    self.now, self.link, self.moving, self.job, self.log, self.naps, self.on_sleep = 0., 'mobile', False, False, [], [], None
    self.room, self.whole = 1 << 40, 1 << 40
    self.download = image_download.Download(image.release, image.source, store, publish=self.log.append, link=lambda: self.link,
                                            driving=lambda: self.moving, busy=lambda: self.job,
                                            space=lambda path: types.SimpleNamespace(free=self.room, total=self.whole),
                                            clock=lambda: self.now, sleep=self.sleep, **kw)

  def sleep(self, seconds):
    self.now += seconds
    self.naps.append(seconds)
    assert self.now < 1e6
    if self.on_sleep:
      self.on_sleep()


def test_downloads_everything_once_and_says_so(image, store):
  store.ask(image.release)
  assert image_store.report(image.release, store, now=0)['state'] == 'running'   # asked, the manager has not started it yet
  world = World(image, store)
  image.requests.clear()
  world.download.run()
  assert len(image.requests) == len(set(image.requests)) == len(image.files)
  assert store.complete(image.release) and not store.wanted()
  total = sum(p['packed_size'] for p in image.manifest['pieces'])
  assert image_store.report(image.release, store)['state'] == 'done' and store.size(image.release) == total
  assert world.log[-1]['done'] == world.log[-1]['total'] == total
  assert not [p for p in store.folder.iterdir() if p.suffix in ('.part', '.tmp')]


def test_a_power_cut_costs_one_piece(image, store):
  store.ask(image.release)
  world, names = World(image, store), [p['packed_sha256'] + '.zst' for p in image.manifest['pieces']]
  image.fail[names[4]] = [RuntimeError('power')]
  with pytest.raises(RuntimeError):
    world.download.run()

  def ended():
    yield b'half'
    raise KeyboardInterrupt                                                       # the manager
  with pytest.raises(KeyboardInterrupt):
    store.save(image.manifest['pieces'][4], ended())
  assert not list(store.folder.glob('*.part'))
  (store.folder / (names[5][:-4] + '.part')).write_bytes(b'half')
  (store.folder / ('0' * 64 + '.zst')).write_bytes(b'only in an older image')
  assert store.wanted() and image_store.report(image.release, store, now=1e9)['done'] > 0
  image.requests.clear()
  World(image, store).download.run()
  assert image.requests == names[4:] and store.complete(image.release)            # not even the list again
  assert {p.name for p in store.folder.iterdir()} == {*names, 'manifest.json', 'complete.json'}


@pytest.mark.parametrize('trouble', [OSError('reset'), b'short', None])
def test_trouble_is_waited_out(image, store, trouble):
  store.ask(image.release)
  name = image.manifest['pieces'][2]['packed_sha256'] + '.zst'
  image.fail[name] = [b'\0' * len(image.files[name]) if trouble is None else trouble] * 3
  world = World(image, store)
  world.link = 'none' if isinstance(trouble, OSError) else 'mobile'
  world.download.run()
  assert store.complete(image.release) and image.requests.count(name) == 4
  assert {entry['reason'] for entry in world.log if entry['state'] == 'paused'} == {'offline' if world.link == 'none' else 'server'}


def test_bytes_of_a_wrong_piece_do_not_count(image, store):
  """What is left is what the owner is asked about before the SSD job uses LTE."""
  store.ask(image.release)
  name = image.manifest['pieces'][0]['packed_sha256'] + '.zst'
  image.fail[name] = [b'\0' * len(image.files[name])] * 4
  world, waits = World(image, store), []
  world.on_sleep = lambda: waits.append(world.log[-1]) if world.download.reason else None
  world.download.run()
  assert len(waits) > 4 and {(entry['reason'], entry['done']) for entry in waits} == {('server', 0)}
  assert world.log[-1]['done'] == world.log[-1]['total']


def test_waits_for_space_and_for_a_running_ssd_job(image, store):
  store.ask(image.release)
  world = World(image, store)
  world.room, world.job = 0, True
  steps = [lambda: setattr(world, 'job', False), lambda: setattr(world, 'room', 1 << 40)]

  def later():
    if steps and len(world.naps) % 40 == 0:
      steps.pop(0)()
  world.on_sleep = later
  image.requests.clear()
  world.download.run()
  assert {entry['reason'] for entry in world.log if entry['state'] == 'paused'} == {'disk', 'space'} and store.complete(image.release)


def test_a_piece_that_went_bad_on_the_comma_is_fetched_again(image, store):
  store.ask(image.release)
  World(image, store).download.run()
  piece = image.manifest['pieces'][3]
  store.path(piece).write_bytes(b'\0' * piece['packed_size'])
  (store.folder / 'complete.json').unlink()
  store.ask(image.release)
  image.requests.clear()
  World(image, store).download.run()
  assert image.requests == [piece['packed_sha256'] + '.zst'] and store.complete(image.release)


def test_a_drive_limits_the_rate_and_never_below_a_slow_network(image, store, monkeypatch):
  store.ask(image.release)
  monkeypatch.setattr(image_download, 'DRIVING_RATE', 1e6)
  total = sum(p['packed_size'] for p in image.manifest['pieces'])
  parked, moving = World(image, store), World(image, store)
  moving.moving = True
  for world in (parked, moving):
    world.download.store = image_store.Store(store.folder.with_name(f'store-{world.moving}'))
    world.download.store.ask(image.release)
    world.download.request = world.download.store.request()
    world.download.run()
  reading = total / 1e8                                                           # looking at every piece once more
  assert parked.now == pytest.approx(reading, abs=.1) and moving.now == pytest.approx(reading + total / 1e6, abs=1.1)
  slow = World(image, store)
  slow.moving = slow.download.slow = True
  slow.naps.clear()
  for _ in range(20):
    slow.now += 1
    slow.download.pace(100_000)                                                   # 0.1 MB/s: nothing to wait for
  assert not slow.naps


def test_stop_keeps_what_is_here_and_delete_does_not(image, store):
  store.ask(image.release)
  world = World(image, store)
  calls = []

  def driving():
    calls.append(1)
    store.cancel()
    return False
  world.download.manifest()
  store.save(image.manifest['pieces'][0], image.source.blocks(image.manifest['pieces'][0]['packed_sha256'] + '.zst', 1 << 30))
  world.download.driving = driving
  with pytest.raises(image_download.Stopped):
    world.download.run()
  store.tidy()
  assert calls and image_store.report(image.release, store) == {
    'state': 'none', 'version': '1.0-test', 'done': store.used(), 'total': None, 'stored': sum(p['packed_size'] for p in image.manifest['pieces'][:2]),
    'firmware': 0}
  (store.folder / 'something-else').write_text('not ours')
  store.delete()
  assert [p.name for p in store.folder.iterdir()] == ['something-else'] and store.size(image.release) == 0
  image_store.Store(store.folder / 'missing').delete()


def test_another_version_is_not_complete(image, store):
  store.ask(image.release)
  World(image, store).download.run()
  other = {**image.release, 'version': '1.1-test', 'manifest': 'c' * 64}
  assert not store.complete(other) and store.manifest(other) is None
  report = image_store.report(other, store)
  assert report['state'] == 'none' and report['done'] == 0 and report['stored'] == store.used() > 0   # and it can be deleted
  assert image_store.report(None, store) is None


def test_a_yes_is_for_one_version(image, store, monkeypatch):
  old = {**image.release, 'version': '0.9-test', 'manifest': 'd' * 64}
  store.ask(old)
  assert store.wanted() and store.wanted(old) and not store.wanted(image.release)
  assert image_store.report(image.release, store)['state'] == 'none'
  monkeypatch.setattr(image_download, 'low_priority', lambda: None)
  monkeypatch.setattr(image_store, 'FOLDER', store.folder)
  monkeypatch.setattr(disk, 'load_release', lambda: image.release)
  monkeypatch.setattr(disk, 'source_for', lambda _: pytest.fail('nobody agreed to this download'))

  def sleep(_):
    raise KeyboardInterrupt
  monkeypatch.setattr(image_download.time, 'sleep', sleep)
  with pytest.raises(KeyboardInterrupt):
    image_download.daemon()
  assert not store.wanted()


def test_delete_takes_only_our_files(image, store):
  store.ask(image.release)
  ours = ['a' * 64 + '.part', 'a' * 64 + '.disk.part', 'a' * 64 + '.zst', 'manifest.json.part', 'request.json.12.tmp', 'complete.json.7.tmp']
  others = ['note.tmp', 'not-ours.part', 'other', 'a.zst']
  for name in [*ours, *others]:
    (store.folder / name).write_text('x')
  store.delete()
  assert {path.name for path in store.folder.iterdir()} == set(others)


def test_the_last_look_waits_for_an_ssd_job(image, store):
  store.ask(image.release)
  world, right, read = World(image, store), store.right, []

  def reading(piece, pause):
    read.append(world.job)
    world.job = len(read) == 2                                                    # an SSD job starts now
    return right(piece, pause)
  store.right = reading
  world.on_sleep = lambda: setattr(world, 'job', world.job and len([n for n in world.naps if n == 1]) < 15)
  world.download.run()
  assert not any(read) and 'disk' in {entry['reason'] for entry in world.log} and store.complete(image.release)


def test_complete_means_that_every_piece_is_here(image, store):
  store.ask(image.release)
  World(image, store).download.run()
  store.path(image.manifest['pieces'][3]).write_bytes(b'cut')
  report = image_store.report(image.release, store)
  assert report['state'] == 'none' and 0 < report['done'] < sum(p['packed_size'] for p in image.manifest['pieces'])


def test_starting_to_drive_slows_the_piece_that_is_already_coming(image, store):
  store.ask(image.release)
  world = World(image, store)

  def stream(*_):
    for number in range(128):
      world.now += .01
      world.moving = number > 0
      yield bytes(1 << 18)
  image.source.blocks = stream
  assert sum(map(len, world.download.blocks(image.manifest['pieces'][0]))) == 32 << 20
  assert world.now > 6                                                            # not at 25 MB/s to its end


@pytest.mark.parametrize('total,free', [(64 << 30, 5 << 30), (20 << 30, 3 << 30)])
def test_never_so_full_that_openpilot_does_not_engage(image, store, total, free):
  store.ask(image.release)
  world = World(image, store)
  world.room, world.whole = free, total                                           # below 8 % or 3 GB
  assert world.download.full(1)
  world.room = 7 << 30
  assert not world.download.full(1) and world.download.full(5 << 30)


def test_the_report_of_a_download_that_died_is_not_believed(image, store, tmp_path):
  store.ask(image.release)
  status = tmp_path / 'status.json'
  live = {'state': 'paused', 'reason': 'offline', 'version': '1.0-test', 'done': 5, 'total': 9, 'rate': None, 'updated': 100., 'pid': 1,
          'request': store.request()['id']}
  status.write_text(json.dumps(live))
  assert image_store.report(image.release, store, status, now=110)['reason'] == 'offline'
  for now in (100 + image_store.STALE + 1, 5):                                    # gone, or from before a restart
    assert image_store.report(image.release, store, status, now=now)['state'] == 'running'
  store.delete()                                                                  # and asked for again: all of it is left to download
  store.ask(image.release)
  report = image_store.report(image.release, store, status, now=110)
  assert report['state'] == 'running' and report['done'] == 0 and report['reason'] is None


@pytest.mark.parametrize('same', [True, False])
def test_another_yes_during_a_download_is_kept(image, store, same):
  """For a new version, or for this one after a stop."""
  new = image.release if same else {**image.release, 'version': '1.1-test', 'manifest': 'e' * 64}
  store.ask(image.release)
  world, blocks = World(image, store), image.source.blocks

  def updated(path, limit):
    if path.endswith('.zst') and store.wanted(image.release):
      store.cancel()
      store.ask(new)
    yield from blocks(path, limit)
  image.source.blocks = updated
  with pytest.raises(image_download.Stopped):
    world.download.run()
  assert store.wanted(new) and image_store.report(new, store)['state'] == 'running'


def test_a_finished_download_leaves_the_request_for_another_version(image, store):
  new = {**image.release, 'version': '1.1-test', 'manifest': 'e' * 64}
  store.ask(new)
  store.seal(image.release)
  assert store.wanted(new)


def test_a_file_is_only_called_here_when_its_name_is_on_the_disk(image, store, monkeypatch):
  """Otherwise "complete" can outlive a power cut that some of the pieces do not."""
  order = []
  real, settle = image_store.Path.replace, image_store.settle
  monkeypatch.setattr(image_store.Path, 'replace', lambda path, to: order.append(image_store.Path(to).name) or real(path, to))
  monkeypatch.setattr(image_store, 'settle', lambda folder: order.append('settled') or settle(folder))
  store.ask(image.release)
  World(image, store).download.run()
  names = [name for name in order if name != 'settled']
  assert names[0] == image_store.REQUEST and names[-1] == image_store.COMPLETE and len(names) > 4
  assert order == [entry for name in names for entry in (name, 'settled')]


# ---- Making the SSD from it

@pytest.fixture
def stored(image, store):
  store.ask(image.release)
  World(image, store).download.run()
  image.source = disk.Source(image.release, None, store)                          # no way to download
  image.requests.clear()
  return store


def test_an_ssd_needs_no_network_at_all(image, stored):
  job = image.job(link=lambda: pytest.fail('nothing needs a network'))
  job.manifest = None
  with contextlib.suppress(disk.DiskError):                                       # this small one is refused, after the list was read
    job.prepare()
  assert job.manifest == image.manifest
  job.write()
  job.verify()
  assert image.content() == image.raw and not image.requests


def test_a_damaged_copy_falls_back_to_the_network_under_its_conditions(image, stored):
  piece = image.manifest['pieces'][5]
  stored.path(piece).write_bytes(b'\0' * piece['packed_size'])
  image.source = disk.Source(image.release, image.open, stored)
  links = ['mobile', 'mobile', 'wifi']
  job = image.job(link=lambda: links.pop(0) if len(links) > 1 else links[0])
  job.write()
  assert image.content() == image.raw and image.requests == [piece['packed_sha256'] + '.zst']
  assert 'mobile' in {entry['reason'] for entry in job.log if entry['state'] == 'paused'}
  assert stored.complete(image.release)                                           # the next SSD needs nothing any more


def test_a_damaged_copy_is_noticed_before_anything_is_erased(image, stored):
  piece = image.manifest['pieces'][-2]
  stored.path(piece).write_bytes(b'\0' * piece['packed_size'])
  image.source = disk.Source(image.release, image.open, stored)
  now, before = [0.], image.path.read_bytes()
  job = image.job(link=lambda: 'none', clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60))
  with pytest.raises(disk.DiskError, match='waited: offline'):
    job.write()
  assert image.path.read_bytes() == before and not stored.has(piece)


@pytest.mark.parametrize('missing', [False, True])
def test_a_wifi_without_internet_erases_nothing(image, stored, missing):
  """The first piece is here, and a later one is damaged or was never here. Only the server can tell whether it can be had."""
  piece = image.manifest['pieces'][4]
  if missing:
    stored.drop(piece)
  else:
    stored.path(piece).write_bytes(b'\0' * piece['packed_size'])
  asked, now, before = [], [0.], image.path.read_bytes()

  def dead(url):
    asked.append(url)
    raise OSError('no uplink')
  image.source = disk.Source(image.release, dead, stored)
  job = image.job(link=lambda: 'wifi', clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60))
  with pytest.raises(disk.DiskError, match='download'):
    job.write()
  assert asked and image.path.read_bytes() == before


@pytest.mark.parametrize('kept', [0, 1, 4])
@pytest.mark.parametrize('why', ['offline', 'car'])
def test_going_on_somewhere_else_asks_the_server_again(image, stored, kept, why):
  """The server answered, then the job had to wait, and now there is a Wi-Fi without Internet. The old system stays."""
  for piece in image.manifest['pieces'][kept:]:
    stored.drop(piece)
  now, asked, link, parked, before = [0.], [], ['wifi'], [True], image.path.read_bytes()

  @contextlib.contextmanager
  def leaving(url):
    asked.append(url)
    if len(asked) > 1:
      raise OSError('no uplink')
    with image.open(url) as response:
      yield response
    if len(asked) == 1:
      if why == 'car':
        parked[0] = False
      else:
        link[0] = 'none'

  def sleep(seconds):
    now[0] += seconds
    if now[0] > 600:
      parked[0], link[0] = True, 'wifi'
  image.source = disk.Source(image.release, leaving, stored)
  job = image.job(safe=lambda: parked[0], link=lambda: link[0], clock=lambda: now[0], sleep=sleep)
  writes = []
  job.device.write = lambda *a: writes.append(a)
  with pytest.raises(disk.DiskError, match='download'):
    job.write()
  assert now[0] > 600 and len(asked) > 1 and not writes and image.path.read_bytes() == before


@pytest.mark.parametrize('kept', [1, 4])
def test_a_short_wait_after_the_answer_of_the_server_asks_it_again(image, stored, kept):
  """The missing piece is here, and the driving programs come back for a moment before the first piece is read from the comma."""
  for piece in image.manifest['pieces'][kept:]:
    stored.drop(piece)
  asked, parked, naps, before = [], [True], [], image.path.read_bytes()

  @contextlib.contextmanager
  def leaving(url):
    asked.append(url)
    if len(asked) > 1:
      raise OSError('no uplink')
    with image.open(url) as response:
      yield response

  def sleep(seconds):
    naps.append(seconds)
    parked[0] = True
  image.source = disk.Source(image.release, leaving, stored)
  job, now = image.job(safe=lambda: parked[0], sleep=sleep), [0.]
  job.clock = lambda: now[0] + 40 * len(naps)
  own, patiently = image.source.own, job.patiently

  def answered(*args):
    value = patiently(*args)
    parked[0] = len(asked) != 1
    return value

  def first(piece):
    assert parked[0], 'the memory belongs to the driving programs'
    return own(piece)
  job.patiently, image.source.own = answered, first
  with pytest.raises(disk.DiskError, match='download'):
    job.write()
  assert len(asked) > 1 and image.path.read_bytes() == before


@pytest.mark.parametrize('kept', [0, 4])
@pytest.mark.parametrize('reason', ['none', 'programs'])
def test_a_piece_that_arrives_during_a_wait_is_no_answer(image, stored, kept, reason):
  """It ends while the job looks at the network, and that look says wait. After the wait the server is silent."""
  for piece in image.manifest['pieces'][kept:]:
    stored.drop(piece)
  now, asked, link, parked, before = [0.], [], ['wifi'], [True], image.path.read_bytes()
  looking, arrived, held = threading.Event(), threading.Event(), []

  @contextlib.contextmanager
  def slow(url):
    asked.append(url)
    if len(asked) > 1:
      raise OSError('no uplink')
    assert looking.wait(10)                                                       # longer than the job waits for it at once
    with image.open(url) as response:
      yield response

  def look():
    if asked and not arrived.is_set():
      looking.set()
      assert arrived.wait(10)
      link[0], parked[0] = ('none', True) if reason == 'none' else ('wifi', False)
    return link[0]

  def sleep(seconds):
    now[0] += seconds
    if not parked[0]:
      gc.collect()
      held.append(sum(ref() is not None for ref in kept_raw))
    if now[0] > 600:
      parked[0], link[0] = True, 'wifi'
  image.source = disk.Source(image.release, slow, stored)
  kept_raw, unpack = [], image.source.unpack

  class Raw(bytearray):
    """Can be watched"""

  def unpacked(piece, packed):
    raw = Raw(unpack(piece, packed))
    kept_raw.append(weakref.ref(raw))
    threading.Timer(.2, arrived.set).start()                                      # after its future has it
    return raw
  save = stored.save
  stored.save = lambda piece, blocks: (save(piece, blocks), threading.Timer(.2, arrived.set).start())
  image.source.store, image.source.unpack = stored, unpacked
  job = image.job(safe=lambda: parked[0], in_p=lambda: True, link=look, clock=lambda: now[0], sleep=sleep)
  writes = []
  job.device.write = lambda *a: writes.append(a)
  with pytest.raises(disk.DiskError, match='download'):
    job.write()
  assert now[0] > 600 and len(asked) > 1 and not writes and image.path.read_bytes() == before
  assert reason == 'none' or held and not any(held)


@pytest.mark.parametrize('left', [0, 3, 'all'])
def test_a_piece_from_the_download_ahead_of_time_is_no_answer_either(image, stored, left):
  """It is stored between the look for what is missing and the request. Only the last one ends the need for a network."""
  pieces = image.manifest['pieces']
  gone = pieces if left == 'all' else [pieces[0], *(pieces[-left:] if left else [])]
  data = {piece['packed_sha256']: stored.read(piece) for piece in gone}
  for piece in {piece['packed_sha256']: piece for piece in gone}.values():
    stored.drop(piece)
  asked, now, before = [], [0.], image.path.read_bytes()

  def dead(url):
    asked.append(url)
    raise OSError('no uplink')

  def link():
    if not stored.has(pieces[0]):
      image_store.Store(stored.folder).save(pieces[0], [data[pieces[0]['packed_sha256']]])
    return 'wifi'
  image.source = disk.Source(image.release, dead, stored)
  job = image.job(link=link, clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60))
  if left:
    with pytest.raises(disk.DiskError, match='download'):
      job.write()
    assert asked and image.path.read_bytes() == before
  else:
    job.write()
    assert not asked and image.content() == image.raw


@pytest.mark.parametrize('times', [1, 1000])
@pytest.mark.parametrize('index', [0, 2, 3])
@pytest.mark.parametrize('online', [False, True])
def test_a_damaged_copy_that_cannot_be_deleted_counts_as_missing(image, stored, monkeypatch, index, times, online):
  piece, now, asked, before = image.manifest['pieces'][index], [0.], [], image.path.read_bytes()
  path, unlink, tries = stored.path(piece), Path.unlink, []
  path.write_bytes(b'\0' * piece['packed_size'])

  def stuck(self, *a, **k):
    if self == path and len(tries) < times:
      tries.append(1)
      raise OSError(errno.EIO, 'I/O error')
    return unlink(self, *a, **k)
  monkeypatch.setattr(Path, 'unlink', stuck)

  def open_url(url):
    asked.append(url)
    return image.open(url)
  image.source = disk.Source(image.release, open_url, stored)
  job = image.job(link=lambda: 'wifi' if online else 'none', clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60))
  if online:
    job.write()
    job.verify()
    assert image.content() == image.raw and len(asked) == 1 and stored.right(piece) == (index != 0)  # The next one is written right away.
  else:
    with pytest.raises(disk.DiskError, match='waited'):
      job.write()
    assert not asked and image.path.read_bytes() == before


@pytest.mark.parametrize('code', [errno.ENOSPC, errno.EROFS])
def test_no_room_on_the_comma_does_not_stop_the_ssd(image, stored, code):
  """And nothing is downloaded over and over."""
  pieces, asked = image.manifest['pieces'], []
  for piece in pieces[1:]:
    stored.drop(piece)

  def full(piece, blocks):
    list(blocks)
    raise OSError(code, 'No room')
  stored.save = full

  def open_url(url):
    asked.append(url)
    return image.open(url)
  image.source = disk.Source(image.release, open_url, stored)
  job = image.job()
  job.write()
  job.verify()
  assert image.content() == image.raw and len(asked) == len(pieces)               # one of them twice


@pytest.mark.parametrize('index', [0, 2])
def test_a_copy_that_nobody_has_read_does_not_count(image, stored, index):
  """One look at it failed when the job made its list. It is damaged, and there is no network."""
  piece, now, before, has, failed = image.manifest['pieces'][index], [0.], image.path.read_bytes(), stored.has, []
  stored.path(piece).write_bytes(b'\0' * piece['packed_size'])

  def look(row):
    if row is piece and not failed:
      failed.append(1)
      return False
    return has(row)
  stored.has = look
  image.source = disk.Source(image.release, image.open, stored)
  image.requests.clear()
  with pytest.raises(disk.DiskError, match='waited'):
    image.job(link=lambda: 'none', clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60)).write()
  assert failed and not image.requests and image.path.read_bytes() == before


@pytest.mark.parametrize('names', [[], ['disk-0a1b2c3d']])
def test_nothing_is_erased_when_the_comma_cannot_store_the_registration(image, tmp_path, monkeypatch, names):
  state, before, opened = tmp_path / 'state', image.path.read_bytes(), Path.open
  for name in names:
    (state / 'v3' / name).mkdir(parents=True)

  def full(self, mode='r', *a, **k):
    if 'w' in mode and state in self.parents:
      raise OSError(errno.ENOSPC, 'No room')
    return opened(self, mode, *a, **k)
  prepared = lambda: disk.room(state, owner=contextlib.nullcontext)  # noqa: E731
  with monkeypatch.context() as patch:
    patch.setattr(Path, 'open', full)
    with pytest.raises(disk.DiskError, match='storage'):
      image.job(prepared=prepared).write()
  assert image.path.read_bytes() == before and sorted(path.name for path in (state / 'v3').iterdir()) == names
  job = image.job(prepared=prepared)
  job.write()
  job.verify()
  assert image.content() == image.raw and sorted(path.name for path in (state / 'v3').iterdir()) == names


@pytest.mark.parametrize('index', [0, 2, 3])
def test_one_failed_read_does_not_throw_a_good_copy_away(image, stored, index):
  piece, read, failed = image.manifest['pieces'][index], stored.read, []

  def once(row):
    if row is piece and not failed:
      failed.append(1)
      raise OSError(errno.EIO, 'I/O error')
    return read(row)
  stored.read = once
  image.source = disk.Source(image.release, image.open, stored)
  image.requests.clear()
  job = image.job(link=lambda: 'none')
  job.write()
  job.verify()
  assert failed and not image.requests and image.content() == image.raw and stored.right(piece)


def gone_after_reading(image, stored, index, when, spoil):
  """The copies were all right when the job read them. Then something happens to one of them, before or after the first piece
  was unpacked."""
  piece, names, right = image.manifest['pieces'][index], {row['packed_sha256'] for row in image.manifest['pieces']}, stored.right
  done = []

  def read(row, *a):
    value = right(row, *a)
    names.discard(row['packed_sha256'])
    if not names and when == 'early' and not done:
      done.append(spoil(piece))
    return value
  stored.right, unpack = read, image.source.unpack

  def unpacked(row, packed):
    raw = unpack(row, packed)
    if when == 'late' and not done:
      done.append(spoil(piece))
    return raw
  image.source.unpack = unpacked
  return done


@pytest.mark.parametrize('when', ['early', 'late'])
@pytest.mark.parametrize('index', [0, 2])
@pytest.mark.parametrize('link', ['none', 'mobile', 'metered', 'wifi'])
def test_a_copy_that_is_deleted_meanwhile_needs_the_server(image, stored, index, link, when):
  now, asked, before = [0.], [], image.path.read_bytes()

  def dead(url):
    asked.append(url)
    raise OSError('no uplink')
  image.source = disk.Source(image.release, dead, stored)
  done = gone_after_reading(image, stored, index, when, lambda piece: stored.path(piece).unlink())
  with pytest.raises(disk.DiskError, match='download' if link == 'wifi' else 'waited'):
    image.job(link=lambda: link, clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60)).write()
  assert done and bool(asked) == (link == 'wifi') and image.path.read_bytes() == before


@pytest.mark.parametrize('index,when', [(0, 'early'), (2, 'early'), (3, 'early'), (2, 'late'), (3, 'late')])
def test_a_copy_that_can_no_longer_be_reached_keeps_the_old_system(image, stored, monkeypatch, index, when):
  """It was right when the job read it. From then on every look at it fails. There is no network."""
  now, before, broken = [0.], image.path.read_bytes(), []

  def fail(real):
    def call(self, *a, **k):
      if self in broken:
        raise OSError(errno.EIO, 'I/O error')
      return real(self, *a, **k)
    return call
  for name in ('stat', 'open', 'read_bytes', 'unlink'):
    monkeypatch.setattr(Path, name, fail(getattr(Path, name)))
  image.source = disk.Source(image.release, image.open, stored)
  gone_after_reading(image, stored, index, when, lambda piece: broken.append(stored.path(piece)) or True)
  with pytest.raises(disk.DiskError, match='waited'):
    image.job(link=lambda: 'none', clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60)).write()
  assert broken and image.path.read_bytes() == before


def test_a_missing_copy_that_cannot_be_looked_at_either_still_waits(image, stored, monkeypatch):
  """It was right, it was deleted, and while the job waits for the network its place cannot be read any more."""
  now, before, broken, stat, tries = [0.], image.path.read_bytes(), [], Path.stat, []
  path = stored.path(image.manifest['pieces'][2])

  def failing(self, *a, **k):
    if self in broken:
      raise OSError(errno.EIO, 'I/O error')
    return stat(self, *a, **k)
  monkeypatch.setattr(Path, 'stat', failing)
  image.source = disk.Source(image.release, image.open, stored)
  gone_after_reading(image, stored, 2, 'early', lambda piece: path.unlink() or True)
  counted = stored.right

  def looked(*a):
    tries.append(1)
    assert len(tries) < 200                                                       # It would go on forever.
    return counted(*a)
  stored.right = looked

  def sleep(_):
    now[0] += 60
    broken[:] = [path]
  with pytest.raises(disk.DiskError, match='waited'):
    image.job(link=lambda: 'none', clock=lambda: now[0], sleep=sleep).write()
  assert broken and image.path.read_bytes() == before


def test_only_the_download_threads_use_the_network(image, stored):
  """The main thread has to see at once when the network or the car changes. The first piece goes while another one arrives."""
  pieces, threads = image.manifest['pieces'], []
  stored.drop(pieces[2])

  def open_url(url):
    threads.append(threading.current_thread())
    stored.path(pieces[0]).unlink(missing_ok=True)
    return image.open(url)
  image.source = disk.Source(image.release, open_url, stored)
  job = image.job()
  job.write()
  job.verify()
  assert len(threads) > 1 and threading.main_thread() not in threads and image.content() == image.raw


@pytest.mark.parametrize('index', [0, 2])
def test_a_copy_that_can_no_longer_be_looked_at_does_not_loop(image, stored, monkeypatch, index):
  """Its size cannot be told any more, but it was read, and it can still be read."""
  stat, broken = Path.stat, []

  def failing(self, *a, **k):
    if self in broken:
      raise OSError(errno.EIO, 'I/O error')
    return stat(self, *a, **k)
  monkeypatch.setattr(Path, 'stat', failing)
  image.source = disk.Source(image.release, image.open, stored)
  image.requests.clear()
  done = gone_after_reading(image, stored, index, 'early', lambda piece: broken.append(stored.path(piece)) or True)
  job = image.job(link=lambda: 'none')
  store, right, reading = job.store, stored.right, []
  job.store = lambda *a: (store(*a), setattr(stored, 'right', lambda *b: reading.append(b) or right(*b)))
  job.write()
  job.verify()
  assert done and not image.requests and image.content() == image.raw
  assert not reading                                                              # The main thread watches the network and the car.


def test_the_first_piece_is_unpacked_before_anything_is_erased(image, stored):
  """Its copy was right, and from then on it cannot be read. There is no network."""
  now, before, read, broken = [0.], image.path.read_bytes(), stored.read, []

  def failing(piece):
    if piece in broken:
      raise OSError(errno.EIO, 'I/O error')
    return read(piece)
  stored.read = failing
  image.source = disk.Source(image.release, image.open, stored)
  gone_after_reading(image, stored, 0, 'early', lambda piece: broken.append(piece) or True)
  with pytest.raises(disk.DiskError, match='waited'):
    image.job(link=lambda: 'none', clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60)).write()
  assert broken and image.path.read_bytes() == before


def test_one_failed_read_does_not_delete_what_was_downloaded(image, store):
  store.ask(image.release)
  world, right, failed = World(image, store), store.right, []

  def once(piece, *a):
    if not failed:
      failed.append(piece)
      return False
    return right(piece, *a)
  store.right = once
  world.download.run()
  names = [name for name in image.requests if name.endswith('.zst')]
  assert failed and len(names) == len(set(names)) and store.complete(image.release)


@pytest.mark.parametrize('limit', range(1, 12))
def test_a_registration_that_does_not_fit_is_found_out_before(tmp_path, monkeypatch, limit):
  """A comma can also run out of files. A registration has eight at most, its folder included."""
  state, opened, mkdir = tmp_path / 'state', Path.open, Path.mkdir
  (state / 'v3').mkdir(parents=True)
  made = lambda: sum(1 for _ in (state / 'v3').rglob('*'))  # noqa: E731

  def full(self):
    if state in self.parents and not self.exists() and made() >= limit:
      raise OSError(errno.ENOSPC, 'No room')
  monkeypatch.setattr(Path, 'open', lambda self, mode='r', *a, **k: (full(self) if 'w' in mode else None, opened(self, mode, *a, **k))[1])
  monkeypatch.setattr(Path, 'mkdir', lambda self, *a, **k: (full(self), mkdir(self, *a, **k))[1])
  if limit < 11:
    with pytest.raises(disk.DiskError, match='storage'):
      disk.room(state, owner=contextlib.nullcontext)
  else:
    disk.room(state, owner=contextlib.nullcontext)
  assert not made()


@pytest.mark.parametrize('call', [1, 2])
def test_driving_off_while_the_tables_are_erased(image, call):
  """Before the first write the old system stays when the server is gone after that. After it, no old table may stay."""
  now, parked, asked, calls, held, alive, before = [0.], [True], [], [], [], [], image.path.read_bytes()

  class Raw(bytearray):
    """Can be watched"""

  @contextlib.contextmanager
  def once(url):
    asked.append(url)
    if len(asked) > 1:
      raise OSError('no uplink')
    with image.open(url) as response:
      yield response

  def sleep(seconds):
    now[0] += 60 * seconds
    if not parked[0]:
      gc.collect()
      held.append(sum(ref() is not None for ref in alive))
      parked[0] = len(held) > 4
  image.source = disk.Source(image.release, once)
  unpack = image.source.unpack

  def unpacked(piece, packed):
    raw = Raw(unpack(piece, packed))
    alive.append(weakref.ref(raw))
    return raw
  image.source.unpack = unpacked
  job = image.job(safe=lambda: parked[0], in_p=lambda: True, clock=lambda: now[0], sleep=sleep)
  check = job.device.check

  def moved():
    calls.append(1)
    if len(calls) == call:
      parked[0] = False
    check()
  job.device.check = moved
  with pytest.raises(disk.DiskError, match='download'):
    job.write()
  head, tail = job.device.read(0, disk.layout.HEAD), job.device.read(job.device.tail_offset(), job.device.size - job.device.tail_offset())
  assert len(held) == 5 and not any(held)
  if call == 1:
    assert image.path.read_bytes() == before
  else:
    assert disk.layout.parse(head) is None and job.resumable() and not any(tail)


def test_an_attempt_that_is_continued_finds_everything_it_wrote(tmp_path):
  """More than twelve copies on the comma, and the first missing piece asked for before the erasing. It is not written ahead."""
  image, store = Image(tmp_path, 30), image_store.Store(tmp_path / 'store')
  store.ask(image.release)
  store.save_manifest(image.files['manifest.json'])
  for piece in image.manifest['pieces'][:14]:
    store.save(piece, [image.files[piece['packed_sha256'] + '.zst']])
  image.source = disk.Source(image.release, image.open, store)
  image.requests.clear()
  job, written = image.job(), []
  put = job.store

  def cut(piece, raw):
    if len(written) == 3:
      raise disk.DiskError('lost')
    put(piece, raw)
    written.append(image.manifest['pieces'].index(piece))
  job.store = cut
  with pytest.raises(disk.DiskError, match='lost'):
    job.write()
  job.device.close()
  assert written == [0, 1, 2] and image.requests[0] == image.manifest['pieces'][14]['packed_sha256'] + '.zst'
  image.requests.clear()
  again = image.job()
  assert again.kept() == {0, 1, 2}
  again.write()
  again.verify()
  names = [piece['packed_sha256'] + '.zst' for piece in image.manifest['pieces'][15:]]
  assert image.content() == image.raw and sorted(image.requests) == sorted(names)  # the one that was the answer is not asked for again


@pytest.mark.parametrize('moment', ['before', 'redirect', 'body'])
def test_a_redirect_is_another_request_on_the_network_of_that_moment(image, store, monkeypatch, moment):
  """GitHub answers with the address of a file server. The car can leave the Wi-Fi in between."""
  import email.message
  import urllib.request
  import urllib.response
  link, went = ['wifi'], []

  def answer(_, request):
    went.append((request.host, link[0]))
    headers = email.message.Message()
    if request.host == 'github.com':
      if moment == 'redirect':
        link[0] = 'mobile'
      headers['Location'] = 'https://files.example/' + request.full_url.rpartition('/')[2]
      body = io.BytesIO(b'moved')
      if moment == 'body':                                                        # urllib reads that before it goes on
        body.read = lambda *_: link.__setitem__(0, 'mobile') or b''
      reply = urllib.response.addinfourl(body, headers, request.full_url, 302)
    else:
      reply = urllib.response.addinfourl(io.BytesIO(image.files[request.full_url.rpartition('/')[2]]), headers, request.full_url, 200)
    reply.msg = 'x'
    return reply
  monkeypatch.setattr(urllib.request.HTTPSHandler, 'https_open', answer)
  monkeypatch.setattr(image_store, 'FOLDER', store.folder)
  image.source = disk.source_for(image.release)
  image.job(link=lambda: link[0])                                                 # Its owner agreed to Wi-Fi only.
  piece = image.manifest['pieces'][0]
  if moment == 'before':
    link[0] = 'mobile'
  with pytest.raises(disk.Paused):
    image.source.piece(piece)
  assert went == ([] if moment == 'before' else [('github.com', 'wifi')])
  link[0], moment = 'wifi', 'back'
  went.clear()
  assert image.source.piece(piece) == image.raw[0] and went == [('github.com', 'wifi'), ('files.example', 'wifi')]
  image.source.halt = True                                                        # The driving programs came back.
  with pytest.raises(disk.Paused):
    image.source.piece(piece)
  assert len(went) == 2


def test_the_copies_are_not_read_while_somebody_drives(image, stored, monkeypatch):
  parked, right, read = [True], stored.right, []

  def leaving(piece, pause):
    read.append(piece['packed_sha256'])
    parked[0] = len(read) != 3
    return right(piece, pause)
  monkeypatch.setattr(stored, 'right', leaving)
  job = image.job(safe=lambda: parked[0], sleep=lambda _: parked.__setitem__(0, True), link=lambda: 'none')
  job.write()
  assert read[2] == read[3] and len(read) == len(image.manifest['pieces']) + 1 and image.content() == image.raw


def test_an_incomplete_copy_still_needs_the_network_before_anything_is_erased(image, stored):
  stored.drop(image.manifest['pieces'][-1])
  image.source = disk.Source(image.release, image.open, stored)
  now, before = [0.], image.path.read_bytes()
  job = image.job(link=lambda: 'none', clock=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + 60))
  with pytest.raises(disk.DiskError, match='waited: offline'):
    job.write()
  assert image.path.read_bytes() == before


# ---- Its process

def test_the_manager_runs_it_only_while_it_is_wanted():
  tree = ast.parse((ROOT / 'openpilot/system/manager/process_config.py').read_text())
  wanted = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'jetson_image_wanted')
  asked = []
  path = types.SimpleNamespace(exists=lambda path: asked.append(path) or True)
  context = {'os': types.SimpleNamespace(path=path), 'car': types.SimpleNamespace(CarParams=None)}
  exec(compile(ast.Module(body=[wanted], type_ignores=[]), 'process_config', 'exec'), context)
  assert context['jetson_image_wanted'](True, None, None) is True
  assert asked == [str(image_store.FOLDER / image_store.REQUEST)]
  entry = next(ast.unparse(n) for n in ast.walk(tree) if isinstance(n, ast.Call) and n.args and ast.unparse(n.args[0]) == "'jetson_image'")
  assert 'openpilot.selfdrive.carrot.jetson_image' in entry and 'jetson_image_wanted' in entry
  from openpilot.selfdrive.carrot import jetson_image
  assert jetson_image.daemon is image_download.daemon


def test_the_process_outlives_every_error(monkeypatch, image, store):
  store.ask(image.release)
  monkeypatch.setattr(image_download, 'low_priority', lambda: None)
  monkeypatch.setattr(image_download.Download, 'full', lambda *_: False)          # not the disk of this computer
  monkeypatch.setattr(image_store, 'FOLDER', store.folder)
  monkeypatch.setattr(disk, 'load_release', lambda: image.release)
  states, answers = [], [disk.DiskError('image'), RuntimeError('x'), image.source]
  monkeypatch.setattr(image_download, 'save_status', states.append)
  monkeypatch.setattr(image_download.cloudlog, 'exception', lambda *_: states.append('logged'))

  def source_for(_):
    value = answers.pop(0)
    if isinstance(value, Exception):
      raise value
    return value

  def sleep(_):
    if not answers and store.complete(image.release):
      raise KeyboardInterrupt                                                     # the manager: nobody wants it any more
  monkeypatch.setattr(disk, 'source_for', source_for)
  monkeypatch.setattr(image_download.time, 'sleep', sleep)
  with pytest.raises(KeyboardInterrupt):
    image_download.daemon()
  assert states[0]['state'] == 'error' and states[0]['reason'] == 'image' and states[1] == 'logged' and store.complete(image.release)


def test_an_ssd_job_counts_only_while_it_lives(tmp_path):
  status = tmp_path / 'disk.json'
  assert not image_download.disk_job(status, tmp_path)
  status.write_text(json.dumps({'state': 'running', 'pid': 7}))
  assert not image_download.disk_job(status, tmp_path)
  (tmp_path / '7').mkdir()
  assert image_download.disk_job(status, tmp_path)
  status.write_text(json.dumps({'state': 'done', 'pid': 7}))
  assert not image_download.disk_job(status, tmp_path)


def test_the_ssd_job_and_the_download_save_the_same_piece_at_once(image, store, monkeypatch):
  """The download waits in the middle of a piece while the SSD is made, and that job may need the very same one."""
  monkeypatch.setattr(image_store, 'FOLDER', store.folder)
  job = disk.source_for(image.release).store
  piece = image.manifest['pieces'][4]
  data = b''.join(image.source.blocks(piece['packed_sha256'] + '.zst', 1 << 30))
  store.folder.mkdir()

  def of_the_job():
    yield data[:20]
    image_store.Store().tidy()                 # the manager started the download again
    yield data[20:]
  job.save(piece, of_the_job())
  assert job.right(piece)
  job.drop(piece)

  def of_the_download():
    yield data[:10]
    job.tidy()                                 # the job begins
    job.save(piece, [data])
    assert job.right(piece)
    yield data[10:]
  store.save(piece, of_the_download())
  assert store.right(piece) and [p.name for p in store.folder.iterdir()] == [store.path(piece).name]
