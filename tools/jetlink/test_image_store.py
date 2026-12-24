"""The image that is downloaded ahead of time, and an SSD that is made from it without a network."""
import ast
import contextlib
import json
from pathlib import Path
import types

import pytest

from tools.jetlink import image_download, image_store, jetson_disk as disk  # noqa: TID251 - top-level JetLink tools
from tools.jetlink.test_jetson_disk import Image  # noqa: TID251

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
    self.now, self.link, self.moving, self.job, self.room, self.log, self.naps, self.on_sleep = 0., 'mobile', False, False, 1 << 40, [], [], None
    self.download = image_download.Download(image.release, image.source, store, publish=self.log.append, link=lambda: self.link,
                                            driving=lambda: self.moving, busy=lambda: self.job, free=lambda path: self.room,
                                            clock=lambda: self.now, sleep=self.sleep, **kw)

  def sleep(self, seconds):
    self.now += seconds
    self.naps.append(seconds)
    assert self.now < 1e6
    if self.on_sleep:
      self.on_sleep()


def test_downloads_everything_once_and_says_so(image, store):
  store.ask()
  assert image_store.report(image.release, store, now=0)['state'] == 'running'   # asked, the manager has not started it yet
  world = World(image, store)
  image.requests.clear()
  world.download.run()
  assert len(image.requests) == len(set(image.requests)) == len(image.files)
  assert store.complete(image.release) and not store.wanted()
  total = sum(p['packed_size'] for p in image.manifest['pieces'])
  assert image_store.report(image.release, store)['state'] == 'done' and store.size() == total
  assert world.log[-1]['done'] == world.log[-1]['total'] == total
  assert not [p for p in store.folder.iterdir() if p.suffix in ('.part', '.tmp')]


def test_a_power_cut_costs_one_piece(image, store):
  store.ask()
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
  store.ask()
  name = image.manifest['pieces'][2]['packed_sha256'] + '.zst'
  image.fail[name] = [b'\0' * len(image.files[name]) if trouble is None else trouble] * 3
  world = World(image, store)
  world.link = 'none' if isinstance(trouble, OSError) else 'mobile'
  world.download.run()
  assert store.complete(image.release) and image.requests.count(name) == 4
  assert {entry['reason'] for entry in world.log if entry['state'] == 'paused'} == {'offline' if world.link == 'none' else 'server'}


def test_waits_for_space_and_for_a_running_ssd_job(image, store):
  store.ask()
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
  store.ask()
  World(image, store).download.run()
  piece = image.manifest['pieces'][3]
  store.path(piece).write_bytes(b'\0' * piece['packed_size'])
  (store.folder / 'complete.json').unlink()
  store.ask()
  image.requests.clear()
  World(image, store).download.run()
  assert image.requests == [piece['packed_sha256'] + '.zst'] and store.complete(image.release)


def test_a_drive_limits_the_rate_and_never_below_a_slow_network(image, store, monkeypatch):
  store.ask()
  monkeypatch.setattr(image_download, 'DRIVING_RATE', 1e6)
  total = sum(p['packed_size'] for p in image.manifest['pieces'])
  parked, moving = World(image, store), World(image, store)
  moving.moving = True
  for world in (parked, moving):
    world.download.store = image_store.Store(store.folder.with_name(f'store-{world.moving}'))
    world.download.store.ask()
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
  store.ask()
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
    'state': 'none', 'version': '1.0-test', 'done': sum(p['packed_size'] for p in image.manifest['pieces'][:2]), 'total': None}
  (store.folder / 'something-else').write_text('not ours')
  store.delete()
  assert [p.name for p in store.folder.iterdir()] == ['something-else'] and store.size() == 0
  image_store.Store(store.folder / 'missing').delete()


def test_another_version_is_not_complete(image, store):
  store.ask()
  World(image, store).download.run()
  other = {**image.release, 'version': '1.1-test', 'manifest': 'c' * 64}
  assert not store.complete(other) and store.manifest(other) is None
  assert image_store.report(other, store)['state'] == 'none' and image_store.report(None, store) is None


def test_the_report_of_a_download_that_died_is_not_believed(image, store, tmp_path):
  store.ask()
  status = tmp_path / 'status.json'
  live = {'state': 'paused', 'reason': 'offline', 'version': '1.0-test', 'done': 5, 'total': 9, 'rate': None, 'updated': 100., 'pid': 1}
  status.write_text(json.dumps(live))
  assert image_store.report(image.release, store, status, now=110)['reason'] == 'offline'
  for now in (100 + image_store.STALE + 1, 5):                                    # gone, or from before a restart
    assert image_store.report(image.release, store, status, now=now)['state'] == 'running'


# ---- Making the SSD from it

@pytest.fixture
def stored(image, store):
  store.ask()
  World(image, store).download.run()
  image.source = disk.Source(image.release, None, None, store)                    # not even an address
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
  image.source = disk.Source(image.release, 'https://x', image.open, stored)
  links = ['mobile', 'mobile', 'wifi']
  job = image.job(link=lambda: links.pop(0) if len(links) > 1 else links[0])
  job.write()
  assert image.content() == image.raw and image.requests == [piece['packed_sha256'] + '.zst']
  assert 'mobile' in {entry['reason'] for entry in job.log if entry['state'] == 'paused'}
  assert not stored.complete(image.release)


def test_an_incomplete_copy_still_needs_the_network_before_anything_is_erased(image, stored):
  stored.drop(image.manifest['pieces'][-1])
  image.source = disk.Source(image.release, 'https://x', image.open, stored)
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
  store.ask()
  monkeypatch.setattr(image_download, 'low_priority', lambda: None)
  monkeypatch.setattr(image_store, 'FOLDER', store.folder)
  monkeypatch.setattr(disk, 'load_release', lambda: image.release)
  states, answers = [], [disk.DiskError('mirror'), RuntimeError('x'), image.source]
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
  assert states[0]['state'] == 'error' and states[0]['reason'] == 'mirror' and states[1] == 'logged' and store.complete(image.release)


def test_an_ssd_job_counts_only_while_it_lives(tmp_path):
  status = tmp_path / 'disk.json'
  assert not image_download.disk_job(status, tmp_path)
  status.write_text(json.dumps({'state': 'running', 'pid': 7}))
  assert not image_download.disk_job(status, tmp_path)
  (tmp_path / '7').mkdir()
  assert image_download.disk_job(status, tmp_path)
  status.write_text(json.dumps({'state': 'done', 'pid': 7}))
  assert not image_download.disk_job(status, tmp_path)
