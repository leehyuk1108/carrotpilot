from collections import namedtuple
import hashlib
import http.client
import io
import os
from pathlib import Path
import re
import stat
import threading
import urllib.error

import pytest

from openpilot.selfdrive.navigation import road_map
from openpilot.selfdrive.navigation.tests.test_rendering import make_archive

DATA = bytes(range(251)) * 9000  # about 2.3 MB: a few blocks
Space = namedtuple('Space', 'total used free')
SEEN = 'version', 'installed', 'file', 'job'


class Reply(io.BytesIO):
  def __init__(self, data, status):
    super().__init__(data)
    self.status = status


class Server:
  """Serves DATA with ranges. `cut` ends a reply after that many bytes, `ranges` = False ignores the range."""

  def __init__(self, data=DATA):
    self.data, self.cut, self.ranges, self.error, self.asked, self.on_open = data, None, True, None, [], None

  def __call__(self, request, timeout):
    assert request.full_url == road_map.URL and timeout == 30
    self.asked.append(request.get_header('Range'))
    if self.on_open:
      self.on_open()
    if self.error:
      raise self.error
    start = int(re.fullmatch(r'bytes=(\d+)-', self.asked[-1])[1]) if self.asked[-1] and self.ranges else 0
    return Reply(self.data[start:][:self.cut], 206 if start else 200)


@pytest.fixture
def car(tmp_path, monkeypatch):
  monkeypatch.setattr(road_map, 'SIZE', len(DATA))
  monkeypatch.setattr(road_map, 'SHA256', hashlib.sha256(DATA).hexdigest())

  class Car:
    link, way, moving, model, now, tick, free = 'wifi', None, False, True, 1000., .6, 50 << 30

    def __init__(self):
      self.server, self.slept, self.path = Server(), [], tmp_path / 'navigation' / 'kr-roads.pmtiles'
      self.start()

    def start(self):
      self.map = road_map.RoadMap(self.path, network=self.network, route=lambda: self.way or self.link, driving=lambda: self.moving,
                                  automatic=lambda: self.model, opener=self.server, space=lambda _: Space(100 << 30, 0, self.free),
                                  clock=self.clock, sleep=self.sleep)

    def network(self):
      self.looked = getattr(self, 'looked', 0) + 1
      return self.link

    def clock(self):
      self.now += self.tick  # every look at the clock: a slow line
      return self.now

    def sleep(self, seconds):
      self.slept.append(seconds)
      self.now += seconds

    def later(self, seconds=100):
      self.now += seconds
      self.map.step()
      return self.map.status()

    def seen(self):
      value = self.map.status()
      return tuple(value[name] for name in SEEN)

    def put(self, data):
      self.path.parent.mkdir(exist_ok=True)
      self.path.write_bytes(data)

    def files(self):
      """The map, what came of it and the owner's request; the note of what the map is comes and goes with it."""
      names = sorted(f.name for f in self.path.parent.iterdir()) if self.path.parent.exists() else []
      assert not any(name.endswith('.new') for name in names)
      assert self.path.exists() or 'kr-roads.checked' not in names
      return [name for name in names if name != 'kr-roads.checked']

  return Car()


def test_it_comes_by_itself_on_wifi_for_a_navigation_model(car):
  assert car.map.status()['state'] == 'missing'
  value = car.later()
  assert value['state'] == 'ready' and value['installed'] and value['reason'] is None
  assert car.path.read_bytes() == DATA and car.files() == ['kr-roads.pmtiles']
  assert not car.slept  # full speed when parked
  car.later()
  assert len(car.server.asked) == 1


@pytest.mark.parametrize('change', [{'link': 'mobile'}, {'link': 'metered'}, {'link': 'none'}, {'moving': True}, {'model': False}])
def test_otherwise_it_waits_to_be_asked(car, change):
  for name, value in change.items():
    setattr(car, name, value)
  assert car.later()['state'] == 'missing' and car.map.status()['reason'] is None
  assert not car.server.asked and car.files() == []


def test_the_owner_can_ask_for_it_without_a_navigation_model(car):
  car.model = False
  car.map.ask()
  assert car.later()['state'] == 'ready' and car.files() == ['kr-roads.pmtiles']


def test_mobile_data_only_when_the_owner_says_so(car):
  car.link = 'mobile'
  car.map.ask()
  assert (car.later()['state'], car.map.status()['reason']) == ('waiting', 'wifi')
  assert not car.server.asked
  car.map.ask('mobile')
  assert car.map.status()['line'] == 'mobile' and car.later()['state'] == 'ready'


def test_the_wish_survives_a_restart(car):
  car.link = 'none'
  car.map.ask('mobile')
  assert car.later()['reason'] == 'offline'
  car.start()
  car.link = 'mobile'
  assert car.map.status()['state'] == 'waiting' and car.later()['state'] == 'ready'


def test_mobile_data_was_agreed_to_for_this_map_only(car, monkeypatch):
  car.link = 'mobile'
  car.map.ask('mobile')
  monkeypatch.setattr(road_map, 'VERSION', '2027-01-01')
  car.start()
  assert car.map.status()['line'] != 'mobile' and car.later()['reason'] == 'wifi' and not car.server.asked


def test_a_request_that_cannot_be_saved_leaves_the_last_one(car, monkeypatch):
  """Codex review R05: the disk is full, or the power goes, while the choice is written."""
  car.link = 'mobile'
  car.map.ask('mobile')
  for name in ('fsync', 'replace'):
    with monkeypatch.context() as m:
      m.setattr(road_map.os, name, lambda *a: (_ for _ in ()).throw(OSError('No space left on device')))
      with pytest.raises(OSError, match='No space'):
        car.map.ask()
      with pytest.raises(OSError, match='No space'):
        car.map.cancel()
    car.start()
    assert car.map.request()['line'] == 'mobile'


def test_an_asked_download_goes_on_slowly_while_driving(car):
  car.moving, car.tick = True, .001
  car.map.ask()
  assert car.later()['state'] == 'ready'
  assert .8 < sum(s for s in car.slept if s != .02) / (len(DATA) / road_map.DRIVING_RATE) <= 1
  assert car.slept.count(.02) == 3  # the check of the file takes its time as well: every megabyte


def reading(car, action, after=600_000):
  """Runs `action` once, when this many bytes of the reply have been read."""
  class Slow(Reply):
    def read(self, size=-1):
      if self.tell() >= after and not car.acted:
        car.acted = True
        action()
      return super().read(size)

  def opener(request, timeout):
    reply = Server.__call__(car.server, request, timeout)
    return Slow(reply.getvalue(), reply.status)
  car.acted = False
  car.map.opener = opener


def test_one_that_came_by_itself_stops_when_driving_starts_and_goes_on_later(car):
  reading(car, lambda: setattr(car, 'moving', True))
  value = car.later()
  assert value['state'] == 'missing' and value['reason'] is None and 0 < value['done'] < len(DATA) and car.files() == ['kr-roads.2026-12-22.part']
  car.moving = False
  assert car.later()['state'] == 'ready'
  assert car.server.asked == [None, f"bytes={value['done']}-"] and car.path.read_bytes() == DATA


@pytest.mark.parametrize('when', ['open', 'last block', 'hash', 'sync'])
def test_one_that_came_by_itself_is_not_finished_in_a_drive(car, monkeypatch, when):
  """Codex review R06: a short rest got past the look once a second, and the drive had the check of 80 MB."""
  def drive():
    car.moving = True
  if when == 'open':
    car.server.on_open = drive
  elif when == 'last block':
    reading(car, drive, len(DATA))
  elif when == 'hash':
    digest = car.map.digest
    monkeypatch.setattr(car.map, 'digest', lambda *a: (digest(*a), drive())[0])
  else:
    fsync = os.fsync
    monkeypatch.setattr(road_map.os, 'fsync', lambda fd: (fsync(fd), drive())[0])
  assert car.later()['state'] == 'missing' and not car.path.exists()
  assert car.server.asked == [None] and car.files() == ([] if when == 'open' else ['kr-roads.2026-12-22.part'])
  monkeypatch.undo() if when == 'sync' else None
  car.moving, car.server.on_open = False, None
  asked = len(car.server.asked)
  monkeypatch.setattr(road_map, 'SIZE', len(DATA))
  monkeypatch.setattr(road_map, 'SHA256', hashlib.sha256(DATA).hexdigest())
  if when == 'hash':
    monkeypatch.setattr(car.map, 'digest', digest)
  assert car.later()['state'] == 'ready' and len(car.server.asked) == asked + (when == 'open')  # nothing twice


@pytest.mark.parametrize('asked', [False, True])
def test_the_page_does_not_tell_the_download_which_network_it_has(car, asked):
  """Codex review R02: the page had asked a second ago, when it was still Wi-Fi."""
  if asked:
    car.map.ask()
  assert car.map.status()['network'] == 'wifi'
  car.link = 'mobile'
  car.now += 1
  car.map.step()
  assert not car.server.asked and car.map.status()['state'] == ('waiting' if asked else 'missing')


@pytest.mark.parametrize('way', [None, 'the same'])
def test_leaving_wifi_stops_it(car, way):
  """Within a second or two when the route shows it, else at the next look, 10 s later at most."""
  car.way, car.tick = way, .6 if way is None else 2.
  car.map.ask()
  reading(car, lambda: setattr(car, 'link', 'mobile'))
  value = car.later()
  assert (value['state'], value['reason']) == ('waiting', 'wifi') and car.path.with_suffix('.2026-12-22.part').exists()
  assert car.later()['reason'] == 'wifi' and len(car.server.asked) == 1


def test_the_network_is_looked_at_again_when_the_server_has_answered(car):
  car.map.ask()
  car.server.on_open = lambda: setattr(car, 'link', 'mobile')
  assert car.later()['reason'] == 'wifi' and car.files() == ['kr-roads.request']


def test_a_broken_line_goes_on_where_it_stopped(car):
  car.map.ask()
  car.server.cut = 1_000_000
  assert (car.later()['state'], car.map.status()['reason']) == ('waiting', 'server')
  car.map.step()
  assert len(car.server.asked) == 1  # not at once
  car.server.cut = None
  assert car.later()['state'] == 'ready' and car.server.asked == [None, 'bytes=1000000-'] and car.path.read_bytes() == DATA


def test_a_server_that_stays_away_is_asked_less_and_less(car):
  car.server.error, car.tick = urllib.error.URLError('no'), 0.
  car.map.ask()
  tried = []
  for _ in range(4 * 3600):
    before = len(car.server.asked)
    car.later(1)
    if len(car.server.asked) > before:
      tried.append(car.now)
  waits = [round(b - a) for a, b in zip(tried, tried[1:], strict=False)]
  assert waits[:5] == [60, 120, 240, 480, 960] and set(waits[5:]) == {1800}
  car.map.ask()  # the owner does not wait for that
  assert car.later(1)['reason'] == 'server' and car.now - tried[-1] < 1800


@pytest.mark.parametrize('error', [urllib.error.URLError('no'), TimeoutError(), http.client.IncompleteRead(b''), http.client.BadStatusLine('x'),
                                   urllib.error.HTTPError('u', 404, 'gone', {}, None)])
def test_a_server_that_fails_is_tried_again(car, error):
  car.server.error = error
  assert car.later()['reason'] == 'server'
  car.server.error = None
  assert car.later()['state'] == 'ready'


def test_a_server_without_ranges_sends_it_all_again(car):
  car.map.ask()
  car.server.cut = 700_000
  car.later()
  car.server.cut, car.server.ranges = None, False
  assert car.later()['state'] == 'ready' and car.path.read_bytes() == DATA


def test_mobile_data_is_spent_once_for_one_yes(car):
  """Codex review R03: a server that does not continue the file sent it from the start again and again."""
  car.link = 'mobile'
  car.map.ask('mobile')
  car.server.cut, car.server.ranges = 700_000, False
  car.later()
  assert car.map.status()['done'] == 700_000
  value = car.later()
  assert (value['state'], value['reason'], value['line'], value['done']) == ('waiting', 'again', 'free', 700_000)
  for _ in range(5):
    assert car.later()['reason'] == 'again'
  assert len(car.server.asked) == 2 and car.files() == ['kr-roads.2026-12-22.part', 'kr-roads.request']
  car.server.cut = None
  car.map.ask('mobile')  # a second yes is the whole file once more
  assert car.later()['state'] == 'ready' and car.server.asked[2:] == [None]


@pytest.mark.parametrize('data', [DATA[:-1] + b'x', DATA + b'x'], ids=['changed', 'longer'])
def test_a_damaged_file_is_never_used_and_not_fetched_again_by_itself(car, data):
  car.server.data = data
  value = car.later()
  assert (value['state'], value['reason'], value['installed']) == ('missing', 'damaged', None) and car.files() == ['kr-roads.request']
  car.later()
  assert len(car.server.asked) == 1 and car.map.status()['reason'] == 'damaged'
  car.start()
  assert car.later()['state'] == 'missing' and len(car.server.asked) == 1  # nor after a restart
  car.server.data = DATA
  car.map.ask()
  assert car.later()['state'] == 'ready'


def test_cancelling_removes_what_came_and_nothing_starts_by_itself(car):
  car.map.ask()
  car.server.on_open = car.map.cancel
  value = car.later()
  assert (value['state'], value['reason']) == ('missing', None) and car.files() == ['kr-roads.request']  # that says no
  assert car.later()['state'] == 'missing' and len(car.server.asked) == 1
  car.map.ask()
  car.server.cut, car.server.on_open = 500_000, None
  car.later()
  car.map.cancel()
  assert car.files() == ['kr-roads.request'] and car.map.status()['state'] == 'missing' and car.map.status()['done'] == 0
  car.start()  # also after a restart
  assert car.later()['state'] == 'missing' and len(car.server.asked) == 2


def test_cancelling_when_the_line_breaks_leaves_nothing(car):
  car.map.ask()
  car.server.on_open, car.server.cut = car.map.cancel, 1000
  value = car.later()
  assert (value['state'], value['reason']) == ('missing', None) and car.files() == ['kr-roads.request']


@pytest.mark.parametrize('place', ['open', 'read', 'hash', 'sync'])
@pytest.mark.parametrize('next_wish', [None, 'free', 'mobile'])
def test_a_press_wins_wherever_the_download_is(car, monkeypatch, place, next_wish):
  """Codex review R04, with two threads: the page's press comes back before the download goes on, and nothing of the old one is
  installed, or takes the new request away when it turns out damaged."""
  reached, pressed = threading.Event(), threading.Event()

  def hold(*_):
    if not reached.is_set():
      reached.set()
      assert pressed.wait(5)
  car.link = 'wifi'
  car.map.ask()
  if place == 'open':
    car.server.on_open = hold
  elif place == 'read':
    reading(car, hold)
  elif place == 'hash':
    digest = car.map.digest
    monkeypatch.setattr(car.map, 'digest', lambda *a: (digest(*a), hold())[0])
  else:
    fsync = os.fsync
    monkeypatch.setattr(road_map.os, 'fsync', lambda fd: (fsync(fd), hold() if threading.current_thread() is worker else None)[0])
  car.server.data = DATA if place == 'sync' else DATA[:-1] + b'x'  # the old reply is damaged
  worker = threading.Thread(target=car.map.step)
  worker.start()
  assert reached.wait(5)
  car.map.cancel()
  assert not car.path.exists() and car.map.status()['state'] == 'missing'
  if next_wish is not None:
    car.map.ask(next_wish)
  pressed.set()
  worker.join(5)
  assert not worker.is_alive() and not car.path.exists() and not car.map.part.exists()
  assert (car.map.request() or {}).get('line') == next_wish
  assert car.map.status()['reason'] is None and car.map.status()['state'] == ('missing' if next_wish is None else 'waiting')
  car.server.data = DATA
  if next_wish is not None:
    monkeypatch.setattr(car.map, 'opener', car.server)
    assert car.later()['state'] == 'ready'


def test_the_press_waits_for_the_file_that_takes_its_place_already(car, monkeypatch):
  car.map.ask()
  link, seen = os.link, []

  def linking(source, target):
    worker = threading.Thread(target=car.map.cancel)
    worker.start()
    worker.join(.2)
    seen.append(worker)
    assert worker.is_alive()
    link(source, target)
  monkeypatch.setattr(road_map.os, 'link', linking)
  assert car.later()['state'] == 'ready'
  seen[0].join(5)
  assert not seen[0].is_alive() and car.path.read_bytes() == DATA


@pytest.mark.parametrize('stage', range(12))
def test_the_power_goes_anywhere_in_between(car, monkeypatch, stage):
  """The map is whole or not there, and what the owner asked for is kept until it is (R05)."""
  class Off(BaseException):
    pass
  calls = []

  def dies(name):
    real = getattr(os, name)

    def call(*args):
      calls.append(name)
      if len(calls) == stage + 1:
        raise Off
      return real(*args)
    return call
  car.map.ask()
  with monkeypatch.context() as m:
    for name in ('fsync', 'replace'):
      m.setattr(road_map.os, name, dies(name))
    try:
      car.later()
    except Off:
      pass
  assert stage >= len(calls) - 1 or len(calls) == stage + 1
  assert not car.path.exists() or car.path.read_bytes() == DATA
  assert car.path.exists() or car.map.request()['line'] == 'free'
  car.start()
  assert car.later()['state'] == 'ready' and car.path.read_bytes() == DATA and car.later()['state'] == 'ready'
  assert car.map.request() is None and len(car.server.asked) == 1  # and nothing is fetched twice


def test_a_file_that_was_all_there_needs_no_network(car):
  """Codex review F01: the power went between the last byte and the check."""
  car.map.ask()
  car.map.part.write_bytes(DATA)
  car.link, car.free = 'none', 0
  car.start()
  assert car.map.status()['done'] == len(DATA)
  assert car.later()['state'] == 'ready' and not car.server.asked


def test_it_never_makes_room_by_deleting_drives_unless_asked(car):
  """Codex review R01: under 30 % or 5 GB the oldest drives are deleted (system/loggerd/deleter.py)."""
  text = (Path(road_map.__file__).parents[2] / 'system/loggerd/deleter.py').read_text()
  limits = dict(re.findall(r'^MIN_(BYTES|PERCENT) = ([\d *]+)$', text, re.M))
  assert (eval(limits['BYTES']), int(limits['PERCENT'])) == (road_map.KEPT, road_map.KEPT_PERCENT)
  car.free = (31 << 30) + len(DATA) - 1  # 30 % of 100 GB, and 1 GB for the drives recorded meanwhile
  assert car.later()['state'] == 'missing' and car.map.status()['reason'] is None and not car.server.asked
  assert not car.map.status()['deletes_drives']
  car.free = (30 << 30) + len(DATA) - 1
  assert car.map.status()['deletes_drives']
  car.map.ask(drives=True)  # the page has said so
  car.free = (8 << 30) + len(DATA) - 1
  assert car.later()['reason'] == 'space' and not car.server.asked
  car.free += 1
  assert car.later()['state'] == 'ready' and not car.map.status()['deletes_drives']


def test_by_itself_it_comes_with_just_enough_room(car):
  car.free = (31 << 30) + len(DATA)
  car.server.cut = 1_000_000
  assert car.later()['done'] == 1_000_000
  car.free -= 1_000_000  # those are written: only the rest is still to come
  car.server.cut = None
  assert car.later()['state'] == 'ready'


def test_filling_up_meanwhile_stops_it(car):
  reading(car, lambda: setattr(car, 'free', 30 << 30))
  assert car.later()['state'] == 'missing' and 0 < car.map.status()['done'] < len(DATA)


def test_an_older_map_of_ours_is_used_until_the_new_one_is_there(car, monkeypatch):
  new = road_map.SHA256
  monkeypatch.setattr(road_map, 'SHA256', hashlib.sha256(DATA[:-3]).hexdigest())
  monkeypatch.setattr(road_map, 'SIZE', len(DATA) - 3)
  monkeypatch.setattr(road_map, 'VERSION', '2026-01-01')
  car.server.data = DATA[:-3]
  assert car.later()['state'] == 'ready'
  monkeypatch.setattr(road_map, 'SHA256', new)
  monkeypatch.setattr(road_map, 'SIZE', len(DATA))
  monkeypatch.setattr(road_map, 'VERSION', '2026-12-22')
  car.server.data, car.link = DATA, 'mobile'
  car.start()
  value = car.later()
  assert (value['state'], value['installed']) == ('missing', 'older') and car.path.read_bytes() == DATA[:-3]
  car.link = 'wifi'
  assert car.later()['state'] == 'ready' and car.path.read_bytes() == DATA


@pytest.mark.parametrize('metadata,usable', [(b'{"vector_layers":[{"id":"roads"},{"id":"water"}]}', True), (b'{}', True),
                                             (b'{"vector_layers":[{"id":"road"},{"id":"building"}]}', False)])
def test_a_map_whose_roads_cannot_be_read_is_not_one(tmp_path, metadata, usable):
  path = tmp_path / 'kr-roads.pmtiles'
  path.write_bytes(make_archive(metadata=metadata))
  assert road_map.readable(path) is usable


def test_the_map_somebody_put_there_stays(car):
  """Codex review R07: a map of another size was taken for an older one and replaced by itself."""
  theirs = make_archive(leaf=True)
  car.put(theirs)
  assert car.map.status()['state'] == 'checking'
  for _ in range(3):
    value = car.later()
    assert (value['state'], value['installed'], value['reason']) == ('missing', 'other', None)
  assert not car.server.asked and car.path.read_bytes() == theirs
  car.map.ask()
  assert car.later()['state'] == 'ready' and car.path.read_bytes() == DATA


def test_the_right_size_is_not_enough(car):
  car.put(b'\0' * len(DATA))
  car.link = 'none'
  value = car.later()
  assert (value['state'], value['installed']) == ('missing', 'broken')
  car.link = 'wifi'  # nobody can use that one, but it may still be on its way there
  assert car.later()['state'] == 'missing' and not car.server.asked
  car.map.ask()
  assert car.later()['state'] == 'ready' and car.path.read_bytes() == DATA


def test_our_file_put_there_by_hand_is_read_once(car, monkeypatch):
  car.put(DATA)
  assert car.later()['state'] == 'ready' and not car.server.asked
  car.start()
  monkeypatch.setattr(car.map, 'digest', None)
  assert car.map.status()['state'] == 'ready' and car.later()['state'] == 'ready'


@pytest.mark.parametrize('text', ['', '[]', '{', '{"file": []}', '{"kind": "2026-12-22"}'])
def test_a_spoiled_note_is_made_again(car, text):
  car.put(DATA)
  car.map.checked_path.write_text(text)
  assert car.map.installed() == 'unchecked' and car.later()['state'] == 'ready'


def test_a_link_in_its_place_is_not_a_map(car, tmp_path):
  (tmp_path / 'elsewhere').write_bytes(DATA)
  car.path.parent.mkdir()
  car.path.symlink_to(tmp_path / 'elsewhere')
  assert car.map.installed() == 'broken' and car.later()['state'] == 'missing'
  car.map.ask()
  assert car.later()['state'] == 'ready' and not car.path.is_symlink() and (tmp_path / 'elsewhere').read_bytes() == DATA


@pytest.mark.parametrize('text', ['', '[]', 'null', '{"line": 1}', '{'])
def test_a_spoiled_request_never_allows_mobile_data(car, text):
  car.path.parent.mkdir()
  car.path.with_suffix('.request').write_text(text)
  car.link = 'mobile'
  assert car.map.status()['line'] != 'mobile' and car.later()['state'] in ('missing', 'waiting') and not car.server.asked


@pytest.mark.parametrize('restart', [False, True])
def test_the_oldest_drives_are_asked_about_when_it_comes_to_that(car, restart):
  """Codex review B01: there was room when the owner asked, and none for the drives when the network came."""
  car.link, car.free = 'none', 32 << 30
  assert not car.map.status()['deletes_drives']
  car.map.ask()
  car.later()
  car.link, car.free = 'wifi', (30 << 30) + len(DATA) - 1
  if restart:
    car.start()
  value = car.later()
  assert (value['state'], value['reason']) == ('waiting', 'drives') and value['deletes_drives'] and not car.server.asked
  car.free += 1
  reading(car, lambda: setattr(car, 'free', 25 << 30))  # and again in the middle of it
  value = car.later()
  assert (value['state'], value['reason']) == ('waiting', 'drives') and 0 < value['done'] < len(DATA)
  car.map.ask(drives=True)
  assert car.later()['state'] == 'ready'


@pytest.mark.parametrize('when', ['before', 'reading', 'hash'])
@pytest.mark.parametrize('restart', [False, True])
def test_an_old_request_does_not_replace_a_map_put_there_since(car, monkeypatch, when, restart):
  """Codex review B02."""
  theirs = make_archive(leaf=True)
  car.map.ask()
  if when == 'before':
    car.put(theirs)
  elif when == 'reading':
    reading(car, lambda: car.put(theirs))
  else:
    digest = car.map.digest
    monkeypatch.setattr(car.map, 'digest', lambda *a: (digest(*a), None if car.path.exists() else car.put(theirs))[0])
  for _ in range(3):
    value = car.later()
    if restart:
      car.start()
  assert (value['state'], value['reason'], value['installed']) == ('waiting', 'changed', 'other') and car.path.read_bytes() == theirs
  assert car.map.ask(seen=(road_map.VERSION, None, None, car.seen()[-1])) is False and car.later()['reason'] == 'changed'  # a page that has not seen it
  assert car.map.ask(seen=car.seen()) and car.later()['state'] == 'ready' and car.path.read_bytes() == DATA


def test_a_disk_that_does_not_read_says_nothing_about_the_map(car, monkeypatch):
  """Codex review B02: one error on opening it, and somebody's map was broken and replaced."""
  theirs, tiles = make_archive(leaf=True), road_map.LocalTiles
  car.put(theirs)

  def fails(path):
    raise OSError(5, 'Input/output error')
  monkeypatch.setattr(road_map, 'LocalTiles', fails)
  value = car.later()
  assert (value['state'], value['installed']) == ('missing', 'unchecked') and not car.server.asked and car.path.read_bytes() == theirs
  monkeypatch.setattr(road_map, 'LocalTiles', tiles)
  assert car.later(100)['installed'] == 'unchecked' and car.later(2000)['installed'] == 'other' and not car.server.asked
  monkeypatch.setattr(road_map, 'LocalTiles', fails)
  car.put(theirs + b'x')
  car.later()
  monkeypatch.setattr(road_map, 'LocalTiles', tiles)
  car.put(theirs)
  assert car.later()['installed'] == 'other'  # another file is looked at right away


def test_a_disk_that_takes_no_note_has_the_map_read_once(car, monkeypatch):
  """Codex review N03: it was read again every 20 seconds, and the page showed no button meanwhile."""
  car.put(make_archive(leaf=True))
  digest, save, read = car.map.digest, road_map.save_json, []
  monkeypatch.setattr(car.map, 'digest', lambda *a: (read.append(1), digest(*a))[1])
  monkeypatch.setattr(road_map, 'readable', lambda path: (read.append(1), True)[1])

  def full(path, value):
    if path == car.map.checked_path:
      raise OSError(28, 'No space left on device')
    save(path, value)
  monkeypatch.setattr(road_map, 'save_json', full)
  for _ in range(4):
    assert car.later(20)['installed'] == 'other'
  assert len(read) == 1


@pytest.mark.parametrize('restart', [False, True])
def test_what_mobile_data_brought_is_not_paid_for_twice(car, restart):
  """Codex review B04: on Wi-Fi the server sent it from the start, and mobile data went on from there again and again."""
  car.link = 'mobile'
  car.map.ask('mobile')
  car.server.cut = 700_000
  assert car.later()['done'] == 700_000
  car.link, car.server.ranges, car.server.cut = 'wifi', False, 200_000
  value = car.later()
  assert value['done'] == 200_000 and value['line'] == 'free'
  if restart:
    car.start()
  car.link, car.server.ranges = 'mobile', True
  value = car.later(200)
  assert (value['state'], value['reason']) == ('waiting', 'wifi') and len(car.server.asked) == 2
  car.link, car.server.cut = 'guessed', None
  assert car.later()['reason'] == 'hotspot' and len(car.server.asked) == 2
  car.map.ask('mobile')  # what the free Wi-Fi brought since is no part of what the server refused to continue
  assert car.later()['state'] == 'ready' and car.server.asked[-1] == 'bytes=200000-'


def test_a_wifi_taken_for_free_is_for_the_owner_to_choose(car):
  """Codex review B03: NetworkManager only guesses for most Wi-Fi."""
  car.link = 'guessed'
  assert car.later()['state'] == 'missing' and not car.server.asked
  car.map.ask('wifi')
  assert car.later()['state'] == 'ready'


def test_cancelling_during_the_slow_looks_opens_no_line(car, monkeypatch):
  """Codex review N01."""
  car.map.ask()
  network = car.map.network
  monkeypatch.setattr(car.map, 'network', lambda: (network(), car.map.cancel())[0])
  car.now += 100
  car.map.step()
  assert not car.server.asked and car.map.reason is None
  car.link = 'none'
  monkeypatch.setattr(car.map, 'network', lambda: (network(), car.map.cancel())[0])
  car.map.ask()
  car.map.step()
  assert car.map.reason is None


def test_a_part_of_an_older_map_is_not_continued(car, monkeypatch):
  """Codex review N05."""
  old = car.path.with_suffix('.2026-01-01.part')
  car.put(b'x')
  car.path.unlink()
  old.write_bytes(b'x' * 1000)
  assert car.later()['state'] == 'ready' and car.server.asked == [None] and old.exists()
  monkeypatch.setattr(car.map.wake, 'wait', lambda seconds: (_ for _ in ()).throw(KeyboardInterrupt))
  with pytest.raises(KeyboardInterrupt):
    car.map.run()
  assert not old.exists() and car.path.read_bytes() == DATA


def test_a_folder_that_cannot_be_synced_has_the_request_all_the_same(car, monkeypatch):
  """Codex review N02: the page said it was not saved, and mobile data was used all the same."""
  car.path.parent.mkdir()
  fsync = os.fsync

  def fails(fd):
    if stat.S_ISDIR(os.fstat(fd).st_mode):
      raise OSError(5, 'Input/output error')
    fsync(fd)
  monkeypatch.setattr(road_map.os, 'fsync', fails)
  job = car.map.job
  assert car.map.ask('mobile') and car.map.job == job + 1 and car.map.request()['line'] == 'mobile'
  car.map.cancel()
  assert car.map.request() is None and car.map.job == job + 2


@pytest.mark.parametrize('wait', [0., 1.2])
def test_a_drive_that_fills_the_disk_meanwhile_stops_it_before_the_block_is_written(car, monkeypatch, wait):
  """Codex review C01: it was looked at once a second and after the write, and the last block went under the 30 %."""
  monkeypatch.setattr(road_map, 'BLOCK', len(DATA) // 9 + 1)
  car.tick, car.link, car.free = 0., 'none', (30 << 30) + len(DATA)
  car.map.ask()
  car.later()
  car.link, read = 'wifi', Reply.read
  left = []

  def reply_read(reply, size=-1):
    block = read(reply, size)
    left.append(len(block))
    if sum(left) == len(DATA) and block:  # the last one
      car.free -= 1
      car.now += wait
    return block
  monkeypatch.setattr(Reply, 'read', reply_read)
  monkeypatch.setattr(car.map, 'space', lambda _: Space(100 << 30, 0, car.free - car.map.part_size()))
  value = car.later()
  assert (value['state'], value['reason'], value['done']) == ('waiting', 'drives', sum(left[:-1]))
  assert car.later()['state'] == 'waiting' and not car.path.exists()
  car.map.ask(drives=True)
  assert car.later()['state'] == 'ready'


def test_a_whole_file_is_installed_without_more_room(car):
  car.map.ask()
  car.put(b'')
  car.path.unlink()
  car.map.part.write_bytes(DATA)
  car.free, car.link = 1 << 30, 'none'
  assert car.later()['state'] == 'ready' and not car.server.asked


def test_the_request_replaces_the_file_the_page_showed_and_no_other(car):
  """Codex review C02: another map of somebody's looked the same on the page."""
  a, b = make_archive(leaf=True), make_archive()
  assert a != b
  car.put(a)
  car.later()
  shown = car.map.status()
  car.path.unlink()
  car.put(b)
  os.utime(car.path, ns=(1, 1))
  assert car.later()['installed'] == shown['installed'] == 'other'
  assert car.map.ask(seen=tuple(shown[name] for name in SEEN)) is False and car.map.request() is None
  shown = car.map.status()
  assert car.map.ask(seen=tuple(shown[name] for name in SEEN))
  assert car.later()['state'] == 'ready' and car.path.read_bytes() == DATA


@pytest.mark.parametrize('asked', [False, True])
@pytest.mark.parametrize('have', [None, 'older'])
def test_a_map_that_comes_in_the_last_moment_stays(car, monkeypatch, asked, have):
  """Codex review C02: the lock keeps no file from being copied there."""
  theirs, link, slow = make_archive(leaf=True), os.link, car.map.why_not
  if have:
    car.put(b'x')
    road_map.save_json(car.map.checked_path, {'file': car.map.file(), 'kind': '2026-01-01'})
    assert car.map.status()['installed'] == 'older'

  def copied():
    if car.path.exists():
      car.path.unlink()
    car.put(theirs)
  if asked:
    car.map.ask()
  if have:  # while the car and the model are looked at
    monkeypatch.setattr(car.map, 'why_not', lambda link: (slow(link), copied() if car.map.part_size() == len(DATA) and car.map.lock.locked() else None)[0])
  else:  # after the last look at the folder
    monkeypatch.setattr(road_map.os, 'link', lambda *a: (copied(), link(*a)))
  value = car.later()
  assert car.path.read_bytes() == theirs and value['state'] != 'ready'
  assert value['reason'] == ('changed' if asked else None)


def test_one_press_on_a_free_wifi_is_none_for_a_hotspot(car):
  """Codex review C03: the phone's hotspot came after the press, and the owner was told nothing about it."""
  car.map.ask('free')
  reading(car, lambda: setattr(car, 'link', 'guessed'))
  value = car.later()
  assert (value['state'], value['reason'], value['line']) == ('waiting', 'hotspot', 'free') and 0 < value['done'] < len(DATA)
  asked = len(car.server.asked)
  assert car.later()['reason'] == 'hotspot' and len(car.server.asked) == asked
  car.link = 'mobile'
  assert car.later()['reason'] == 'wifi' and len(car.server.asked) == asked
  car.link = 'guessed'
  car.map.ask('wifi')
  assert car.later()['state'] == 'ready'


@pytest.mark.parametrize('line, link', [('wifi', 'guessed'), ('mobile', 'guessed'), ('mobile', 'metered')])
def test_the_same_part_is_not_sent_twice_over_a_line_that_may_cost_money(car, line, link):
  """Codex review C04: a hotspot brought the first part again and again when the server did not continue it."""
  car.link, car.server.cut, car.server.ranges = link, 700_000, False
  car.map.ask(line)
  assert car.later()['done'] == 700_000
  for _ in range(4):
    value = car.later(2000)
    assert (value['state'], value['reason'], value['line'], value['done']) == ('waiting', 'again', 'free', 700_000)
  assert len(car.server.asked) == 2
  car.map.ask(line)  # the whole file once more
  car.server.cut = None
  assert car.later()['state'] == 'ready' and car.server.asked[2] is None


def test_what_came_over_mobile_data_is_continued_on_wifi_when_the_server_does_so_again(car):
  car.link, car.server.cut, car.server.ranges = 'mobile', 700_000, False
  car.map.ask('mobile')
  car.later()
  assert car.later()['reason'] == 'again'
  car.link, car.server.cut, car.server.ranges = 'wifi', None, True
  assert car.later()['state'] == 'ready' and car.server.asked[-1] == 'bytes=700000-'


def test_only_parts_of_our_own_older_maps_are_cleared_away(car, monkeypatch):
  """Codex review C05."""
  names = ['kr-roads.2026-01-01.part', 'kr-roads.pmtiles.part', 'kr-roads.my-backup.2026-12-22.part', 'kr-roads.pmtiles.2025-02-28.part',
           'kr-roads.my-backup.part', 'kr-roads.part', 'other.2026-01-01.part']
  car.put(b'')
  car.path.unlink()
  for name in names:
    (car.path.parent / name).write_bytes(b'x')
  car.model = False
  monkeypatch.setattr(car.map.wake, 'wait', lambda seconds: (_ for _ in ()).throw(KeyboardInterrupt))
  with pytest.raises(KeyboardInterrupt):
    car.map.run()
  assert car.files() == sorted(names[1:])


@pytest.mark.parametrize('spoil', ['lstat', 'kind'])
def test_a_map_that_cannot_be_told_is_not_replaced_by_itself(car, monkeypatch, spoil):
  """Codex review D01: no answer of the disk was no file, and a note without its kind was an older map of ours."""
  theirs, lstat = make_archive(leaf=True), os.lstat
  car.put(theirs)
  if spoil == 'kind':
    road_map.save_json(car.map.checked_path, {'file': car.map.file()})
    assert car.later()['installed'] == 'other'
  else:
    def fails(path, **kwargs):
      if path == car.path:
        raise OSError(5, 'Input/output error')
      return lstat(path, **kwargs)
    monkeypatch.setattr(road_map.os, 'lstat', fails)
    value = car.later()
    assert (value['state'], value['installed']) == ('missing', 'unchecked')
  assert not car.server.asked and car.path.read_bytes() == theirs


def fails_once(car, monkeypatch, what, nth):
  """The nth look at the request, or at the size of what came, gets no answer from the disk."""
  looks, read, size = [], road_map.read_json, car.map.part_size

  def look(answer):
    looks.append(None)
    if len(looks) == nth + 1:
      raise OSError(5, 'Input/output error')
    return answer()
  if what == 'request':
    monkeypatch.setattr(road_map, 'read_json', lambda path: look(lambda: read(path)) if path == car.map.request_path else read(path))
  else:
    monkeypatch.setattr(car.map, 'part_size', lambda: look(size))


@pytest.mark.parametrize('nth', range(8))
@pytest.mark.parametrize('what', ['request', 'part'])
def test_what_came_over_mobile_data_is_kept_when_the_disk_does_not_answer_once(car, monkeypatch, what, nth):
  """Codex review D02, E04: no answer was taken for an empty file, and for no request."""
  car.link, car.server.cut = 'mobile', 700_000
  car.map.ask('mobile')
  car.later()
  car.server.cut = None
  fails_once(car, monkeypatch, what, nth)
  for _ in range(4):
    car.now += 2000
    car.map.step()
  starts = [int((start or 'bytes=0-')[6:-1]) for start in car.server.asked[1:]]
  assert car.path.read_bytes() == DATA and starts == sorted(starts) and starts[0] == 700_000


@pytest.mark.parametrize('nth', range(8))
def test_the_yes_to_mobile_data_goes_with_what_came_when_the_disk_does_not_answer_once(car, monkeypatch, nth):
  car.link, car.server.cut = 'mobile', 700_000
  car.map.ask('mobile')
  car.later()
  car.link, car.server.ranges, car.server.cut = 'wifi', False, 200_000
  fails_once(car, monkeypatch, 'request', nth)
  for _ in range(3):
    car.now += 2000
    car.map.step()
  car.start()
  car.link, asked = 'mobile', len(car.server.asked)
  for _ in range(3):
    value = car.later(2000)
    assert (value['state'], value['reason']) == ('waiting', 'wifi') and len(car.server.asked) == asked


@pytest.mark.parametrize('nth', range(4))
def test_a_press_is_not_taken_when_the_disk_does_not_say_what_was_agreed_to(car, monkeypatch, nth):
  car.link, car.server.cut = 'mobile', 700_000
  car.map.ask('mobile')
  car.later()
  before = car.map.request_path.read_text()
  fails_once(car, monkeypatch, 'request', 0)
  with pytest.raises(OSError):
    car.map.ask('wifi') if nth % 2 else car.map.status()
  assert car.map.request_path.read_text() == before and car.map.part.stat().st_size == 700_000


@pytest.mark.parametrize('restart', [False, True])
def test_a_press_from_before_a_cancel_or_a_refusal_is_none(car, restart):
  """Codex review E03: one that came late, or twice, started the download over mobile data again."""
  car.link = 'mobile'
  late = car.seen()
  assert car.map.ask('wifi', seen=late)
  car.map.cancel()
  if restart:
    car.start()
  assert car.map.ask('mobile', seen=late) is False and car.map.request() is None
  assert car.later()['state'] == 'missing' and not car.server.asked
  car.server.cut, car.server.ranges = 700_000, False
  first = car.seen()
  assert car.map.ask('mobile', seen=first) and car.map.ask('mobile', seen=first) is False
  car.later()
  running = car.seen()
  assert car.later()['reason'] == 'again'
  if restart:
    car.start()
    car.later()
  for old in (late, first, running):
    assert car.map.ask('mobile', seen=old) is False
  assert car.map.part_size() == 700_000 and len(car.server.asked) == 2
  assert car.map.ask('mobile', seen=car.seen())


def test_a_damaged_file_is_not_paid_for_again_by_the_same_press(car):
  car.link, car.server.data = 'mobile', DATA[:-1] + b'x'
  car.map.ask('mobile')
  running = car.seen()
  assert car.later()['reason'] == 'damaged'
  assert car.map.ask('mobile', seen=running) is False


@pytest.mark.parametrize('kind', ['other', 'older'])
def test_a_map_copied_there_while_the_new_one_takes_its_place_comes_back(car, monkeypatch, kind):
  """Codex review E02: it was looked at, and what was there a moment later was gone."""
  theirs, rename = make_archive(leaf=True), os.rename
  car.put(make_archive())
  if kind == 'older':
    road_map.save_json(car.map.checked_path, {'file': car.map.file(), 'kind': '2026-01-01'})
  car.model = False
  assert car.later(0)['installed'] == kind

  def copied(source, target):
    if source == car.path:
      car.path.unlink()
      car.put(theirs)
    rename(source, target)
  monkeypatch.setattr(road_map.os, 'rename', copied)
  car.map.ask(seen=car.seen())
  car.later()
  value = car.later()
  assert (value['state'], value['reason']) == ('waiting', 'changed') and car.path.read_bytes() == theirs
  assert car.files() == ['kr-roads.2026-12-22.part', 'kr-roads.pmtiles', 'kr-roads.request']
  monkeypatch.setattr(road_map.os, 'rename', rename)
  assert car.map.ask(seen=car.seen()) and car.later()['state'] == 'ready' and car.files() == ['kr-roads.pmtiles']


def test_the_press_is_for_the_file_it_was_compared_with(car, monkeypatch):
  a, b = make_archive(leaf=True), make_archive()
  car.put(a)
  car.later()
  shown, seen = car.seen(), car.map.seen

  def compared(file):
    answer = seen(file)
    car.path.unlink()
    car.put(b)
    os.utime(car.path, ns=(1, 1))
    return answer
  monkeypatch.setattr(car.map, 'seen', compared)
  assert car.map.ask(seen=shown)
  monkeypatch.setattr(car.map, 'seen', seen)
  value = car.later()
  assert (value['state'], value['reason']) == ('waiting', 'changed') and car.path.read_bytes() == b


@pytest.mark.parametrize('step', ['rename', 'link', 'unlink'])
def test_the_power_goes_while_the_old_map_is_aside(car, monkeypatch, step):
  class Off(BaseException):
    pass
  theirs, real = make_archive(leaf=True), getattr(os, step)
  car.put(theirs)
  car.later()
  car.map.ask(seen=car.seen())

  def dies(source, *a, **k):
    if step != 'rename' and os.path.lexists(car.map.aside):
      raise Off
    real(source, *a, **k)
    if step == 'rename':
      raise Off
  with monkeypatch.context() as m:
    m.setattr(road_map.os, step, dies)
    with pytest.raises(Off):
      car.later()
  assert car.map.aside.read_bytes() == theirs
  car.start()
  car.map.step()
  assert car.path.read_bytes() in (theirs, DATA)
  assert car.later()['state'] == 'ready' and car.path.read_bytes() == DATA and car.files() == ['kr-roads.pmtiles']


def test_a_map_copied_there_while_the_old_one_is_aside_stops_it_once(car, monkeypatch):
  """Codex review 5: every further yes ended the same way, as the first map was still aside."""
  first, second, link = make_archive(), make_archive(leaf=True), os.link
  car.put(first)
  car.later()

  def copied(source, target, **k):
    if source == car.map.part and not car.path.exists():
      car.put(second)
    link(source, target, **k)
  car.map.ask(seen=car.seen())
  with monkeypatch.context() as m:
    m.setattr(road_map.os, 'link', copied)
    assert car.later()['reason'] == 'changed'
  assert car.path.read_bytes() == second
  car.later()
  assert car.map.ask(seen=car.seen()) and car.later()['state'] == 'ready' and car.path.read_bytes() == DATA
  kept, = car.path.parent.glob('*.kept')
  assert kept.read_bytes() == first and car.files() == [kept.name, 'kr-roads.pmtiles']


@pytest.mark.parametrize('there', [False, True])
def test_a_map_aside_is_kept_while_the_disk_does_not_tell_it_from_the_other(car, monkeypatch, there):
  """Codex review 5: no answer for either was taken for the same file twice, and the only one went."""
  theirs = make_archive(leaf=True)
  car.put(theirs)
  os.rename(car.path, car.map.aside)
  if there:
    car.put(make_archive())
  with monkeypatch.context() as m:
    m.setattr(car.map, 'file', lambda path=None: ['?'])
    car.map.put_back()
  assert car.map.aside.read_bytes() == theirs
  car.map.put_back()
  assert (car.map.aside if there else car.path).read_bytes() == theirs


def test_a_map_copied_there_right_after_the_new_one_is_not_taken_for_it(car, monkeypatch):
  """Codex review 5: it was noted as ours, and the next version would have taken its place without a word."""
  theirs, place = make_archive(leaf=True), car.map.place

  def copied():
    new = place()
    car.path.unlink()
    car.put(theirs)
    return new
  monkeypatch.setattr(car.map, 'place', copied)
  car.later()
  assert car.map.installed() == 'unchecked'
  assert car.later()['installed'] == 'other'
  monkeypatch.setattr(road_map, 'VERSION', '2027-01-01')
  car.start()
  car.later()
  assert car.later()['installed'] == 'other' and car.path.read_bytes() == theirs and len(car.server.asked) == 1


@pytest.mark.parametrize('theirs', [DATA, make_archive(leaf=True)], ids=['ours', 'other'])
def test_a_copy_the_owner_keeps_next_to_the_map_is_left_alone(car, theirs):
  """Review 6: kr-roads.before was taken for the map this moved aside, and deleted or used in place of none."""
  car.put(DATA)
  copies = [car.path.with_suffix(s) for s in ('.before', '.bak', '.old', '.kept')]
  for copy in copies:
    copy.write_bytes(theirs)
  car.later()
  assert car.later()['state'] == 'ready'
  car.path.unlink()
  car.later()
  assert car.later()['state'] == 'ready' and car.path.read_bytes() == DATA
  assert all(copy.read_bytes() == theirs for copy in copies)


def test_a_map_aside_that_the_disk_does_not_tell_is_not_written_over(car, monkeypatch):
  """Review 6: an error of the disk was taken for no file there."""
  first, second, look = make_archive(), make_archive(leaf=True), car.map.file
  car.put(first)
  os.rename(car.path, car.map.aside)
  car.put(second)
  car.later()
  car.map.ask(seen=car.seen())
  with monkeypatch.context() as m:
    m.setattr(car.map, 'file', lambda path=None: ['?'] if path == car.map.aside else look(path))
    assert car.later()['reason'] == 'server'
  assert car.map.aside.read_bytes() == first and car.path.read_bytes() == second
  assert car.later(3000)['state'] == 'ready' and car.path.read_bytes() == DATA


def test_a_second_name_of_the_map_in_place_is_not_written_to(car):
  """Review 6: the partial file stays one when its name could not be deleted after the map was put in place."""
  theirs = make_archive(leaf=True)
  car.put(theirs)
  os.link(car.path, car.map.part)
  car.start()
  car.later()
  assert car.path.read_bytes() == theirs and not car.map.part.exists()
  assert car.map.ask(seen=car.seen()) and car.later()['state'] == 'ready' and car.server.asked == [None]


def test_what_the_disk_did_not_write_is_not_put_in_place(car, monkeypatch):
  """Review 6: after an error the next fsync says nothing, and the memory still has what the disk does not."""
  def dropped(fd, *_):
    with car.map.part.open('r+b') as disk:
      disk.write(b'lost')
  monkeypatch.setattr(road_map.os, 'posix_fadvise', dropped, raising=False)
  monkeypatch.setattr(road_map.os, 'POSIX_FADV_DONTNEED', 4, raising=False)
  value = car.later()
  assert (value['state'], value['reason'], value['installed']) == ('missing', 'damaged', None) and not car.path.exists()


def test_what_came_does_not_stay_when_the_disk_cannot_read_it(car, monkeypatch):
  """Review 7: it said the server was not reached, again and again."""
  class Bad(io.BytesIO):
    def read(self, *_):
      raise OSError(5, 'Input/output error')
  car.server.cut = 700_000
  car.later()
  car.server.cut, real = None, Path.open
  with monkeypatch.context() as m:
    m.setattr(road_map.os, 'fsync', lambda fd: None)
    m.setattr(Path, 'open', lambda path, mode='r', *a, **k: Bad() if path == car.map.part and mode == 'rb' else real(path, mode, *a, **k))
    m.setattr(Bad, 'fileno', lambda self: 0)
    m.setattr(road_map.os, 'posix_fadvise', lambda *_: None, raising=False)
    m.setattr(road_map.os, 'POSIX_FADV_DONTNEED', 4, raising=False)
    value = car.later()
  assert (value['state'], value['reason'], value['done']) == ('missing', 'damaged', 0) and car.files() == ['kr-roads.request']
  assert car.map.ask(seen=car.seen()) and car.later()['state'] == 'ready'


def test_a_link_somebody_made_of_what_came_costs_nothing(car):
  """Review 7: the download began anew over mobile data, with the one yes."""
  car.link, car.server.cut = 'mobile', 700_000
  car.map.ask('mobile')
  car.later()
  os.link(car.map.part, car.path.with_name('copy'))
  car.server.cut = None
  assert car.later()['state'] == 'ready' and car.server.asked == [None, 'bytes=700000-']


def test_a_server_away_for_weeks(car):
  car.server.error = OSError('No route')
  car.map.fails = 5000
  assert car.later()['reason'] == 'server' and 1000 < car.map.retry_at - car.now <= road_map.RETRY_MOST


def test_a_map_taken_away_while_it_was_to_be_read(car, monkeypatch):
  car.put(make_archive())
  look, installed = car.map.file, car.map.installed

  def gone():
    kind = installed()
    car.path.unlink(missing_ok=True)
    return kind
  car.model = False
  with monkeypatch.context() as m:
    m.setattr(car.map, 'installed', gone)
    car.map.step()  # raises nothing
  assert look() is None and car.map.status()['state'] == 'missing' and car.map.status()['reason'] is None


def test_a_folder_that_does_not_say_what_is_there_takes_no_press(car, monkeypatch):
  """Codex review E02: any file was the one the owner agreed to replace."""
  car.put(make_archive(leaf=True))
  monkeypatch.setattr(car.map, 'file', lambda path=None: ['?'])
  with pytest.raises(OSError):
    car.map.ask(seen=car.seen())
  assert car.map.request() is None


@pytest.mark.parametrize('restart', [False, True])
def test_one_more_yes_is_enough_after_a_refusal(car, restart):
  """Codex review G01."""
  car.link, car.server.cut, car.server.ranges = 'mobile', 700_000, False
  car.map.ask('mobile')
  car.later()
  assert car.later()['reason'] == 'again'
  if restart:
    car.start()
    assert car.later()['reason'] == 'again'
  car.server.cut = None
  assert car.map.ask('mobile', seen=car.seen()) and car.later()['state'] == 'ready' and car.server.asked[2:] == [None]


def test_what_a_free_wifi_continued_after_a_refusal_is_kept(car):
  car.link, car.server.cut, car.server.ranges = 'mobile', 700_000, False
  car.map.ask('mobile')
  car.later()
  assert car.later()['reason'] == 'again'
  car.link, car.server.cut, car.server.ranges = 'wifi', 100_000, True
  assert car.later()['done'] == 800_000
  car.link, car.server.cut = 'mobile', None
  assert car.later()['reason'] == 'wifi'
  car.map.ask('mobile')
  assert car.later()['state'] == 'ready' and car.server.asked[-1] == 'bytes=800000-'


@pytest.mark.parametrize('link', ['mobile', 'wifi'])
def test_a_server_that_has_no_such_place_in_its_file(car, monkeypatch, link):
  """Codex review G02: it was asked the same again and again."""
  car.link, car.server.cut = 'mobile', 700_000
  car.map.ask('mobile')
  car.later()
  car.link, car.server.cut, opener = link, None, car.map.opener

  def none_there(request, timeout):
    if request.get_header('Range'):
      car.server.asked.append('416')
      raise urllib.error.HTTPError(request.full_url, 416, 'Range Not Satisfiable', {}, None)
    return opener(request, timeout)
  car.map.opener = none_there
  value = car.later()
  if link == 'mobile':
    assert (value['reason'], value['done']) == ('again', 700_000)
    assert car.later(2000)['reason'] == 'again' and len(car.server.asked) == 2
    car.map.ask('mobile')
  assert car.later(2000)['state'] == 'ready' and car.server.asked[1:] == ['416', None]


def test_the_page_and_a_press_do_not_wait_for_the_disk(car, monkeypatch):
  """Codex review D04."""
  sync, seen = road_map.sync_folder, []
  monkeypatch.setattr(road_map, 'sync_folder', lambda folder: (seen.append((car.map.installed(), car.map.lock.locked())), sync(folder)))
  assert car.later()['state'] == 'ready'
  assert ('ready', False) in seen and ('ready', True) not in seen


def test_the_published_file():
  assert re.fullmatch('[0-9a-f]{64}', road_map.SHA256) and 50e6 < road_map.SIZE < 200e6
  assert road_map.URL.startswith('https://github.com/leehyuk1108/carrotpilot/releases/download/') and road_map.VERSION.replace('-', '') in road_map.URL
