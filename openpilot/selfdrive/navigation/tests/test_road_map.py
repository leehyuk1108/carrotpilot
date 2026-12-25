from collections import namedtuple
import hashlib
import http.client
import io
import re
import urllib.error

import pytest

from openpilot.selfdrive.navigation import road_map

DATA = bytes(range(251)) * 9000  # about 2.3 MB: a few blocks
Space = namedtuple('Space', 'total used free')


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
    link, moving, model, now, tick, free = 'wifi', False, True, 1000., .6, 50 << 30

    def __init__(self):
      self.server, self.slept, self.path = Server(), [], tmp_path / 'navigation' / 'kr-roads.pmtiles'
      self.start()

    def start(self):
      self.map = road_map.RoadMap(self.path, network=lambda: self.link, driving=lambda: self.moving, automatic=lambda: self.model,
                                  opener=self.server, space=lambda _: Space(100 << 30, 0, self.free), clock=self.clock, sleep=self.sleep)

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

    def files(self):
      return sorted(f.name for f in self.path.parent.iterdir()) if self.path.parent.exists() else []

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
  car.map.ask(mobile=True)
  assert car.map.status()['mobile'] and car.later()['state'] == 'ready'


def test_the_wish_survives_a_restart(car):
  car.link = 'none'
  car.map.ask(mobile=True)
  assert car.later()['reason'] == 'offline'
  car.start()
  car.link = 'mobile'
  assert car.map.status()['state'] == 'waiting' and car.later()['state'] == 'ready'


def test_an_asked_download_goes_on_slowly_while_driving(car):
  car.moving, car.tick = True, .001
  car.map.ask()
  assert car.later()['state'] == 'ready'
  assert .8 < sum(car.slept) / (len(DATA) / road_map.DRIVING_RATE) <= 1


def test_one_that_came_by_itself_stops_when_driving_starts_and_goes_on_later(car):
  car.server.on_open = lambda: setattr(car, 'moving', True)
  value = car.later()
  assert value['state'] == 'missing' and 0 < value['done'] < len(DATA) and car.files() == ['kr-roads.part']
  car.server.on_open, car.moving = None, False
  assert car.later()['state'] == 'ready'
  assert car.server.asked == [None, f"bytes={value['done']}-"] and car.path.read_bytes() == DATA


def test_leaving_wifi_stops_it(car):
  car.map.ask()
  car.server.on_open = lambda: (setattr(car, 'link', 'mobile'), setattr(car.map, 'link_time', -1e9))
  assert car.later()['state'] == 'waiting' and car.path.with_suffix('.part').exists()
  assert car.later()['reason'] == 'wifi' and len(car.server.asked) == 1


def test_a_broken_line_goes_on_where_it_stopped(car):
  car.map.ask()
  car.server.cut = 1_000_000
  assert (car.later()['state'], car.map.status()['reason']) == ('waiting', 'server')
  car.map.step()
  assert len(car.server.asked) == 1  # not at once
  car.server.cut = None
  assert car.later()['state'] == 'ready' and car.server.asked == [None, 'bytes=1000000-'] and car.path.read_bytes() == DATA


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


@pytest.mark.parametrize('data', [DATA[:-1] + b'x', DATA + b'x'])
def test_a_damaged_file_is_never_used_and_not_fetched_again_by_itself(car, data):
  car.server.data = data
  value = car.later()
  assert (value['state'], value['reason'], value['installed']) == ('missing', 'damaged', False) and car.files() == []
  car.later()
  assert len(car.server.asked) == 1 and car.map.status()['reason'] == 'damaged'
  car.server.data = DATA
  car.map.ask()
  assert car.later()['state'] == 'ready'


def test_cancelling_removes_what_came_and_nothing_starts_by_itself(car):
  car.map.ask()
  car.server.on_open = car.map.cancel
  value = car.later()
  assert (value['state'], value['reason']) == ('missing', None) and car.files() == []
  assert car.later()['state'] == 'missing' and len(car.server.asked) == 1
  car.map.ask()
  car.server.cut, car.server.on_open = 500_000, None
  car.later()
  car.map.cancel()
  assert car.files() == [] and car.map.status()['state'] == 'missing'


def test_cancelling_when_the_line_breaks_leaves_nothing(car):
  car.map.ask()
  car.server.on_open, car.server.cut = car.map.cancel, 1000
  value = car.later()
  assert (value['state'], value['reason']) == ('missing', None) and car.files() == []


def test_it_leaves_room_for_the_drives(car):
  car.map.ask()
  car.free = (8 << 30) + 1000  # 8 % of 100 GB
  assert car.later()['reason'] == 'space' and not car.server.asked
  car.free += 100 << 20
  assert car.later()['state'] == 'ready'


def test_an_older_map_is_used_until_the_new_one_is_there(car):
  car.path.parent.mkdir()
  car.path.write_bytes(b'older')
  car.link = 'mobile'
  value = car.map.status()
  assert value['state'] == 'missing' and value['installed']
  car.link = 'wifi'
  assert car.later()['state'] == 'ready' and car.path.read_bytes() == DATA


def test_a_link_in_its_place_is_not_a_map(car, tmp_path):
  (tmp_path / 'elsewhere').write_bytes(DATA)
  car.path.parent.mkdir()
  car.path.symlink_to(tmp_path / 'elsewhere')
  assert car.map.installed() is None
  assert car.later()['state'] == 'ready' and not car.path.is_symlink()


@pytest.mark.parametrize('text', ['', '[]', 'null', '{"mobile": 1}', '{'])
def test_a_spoiled_request_never_allows_mobile_data(car, text):
  car.path.parent.mkdir()
  car.path.with_suffix('.request').write_text(text)
  car.link = 'mobile'
  assert not car.map.status()['mobile'] and car.later()['state'] in ('missing', 'waiting') and not car.server.asked


def test_the_published_file():
  assert re.fullmatch('[0-9a-f]{64}', road_map.SHA256) and 50e6 < road_map.SIZE < 200e6
  assert road_map.URL.startswith('https://github.com/leehyuk1108/carrotpilot/releases/download/') and road_map.VERSION.replace('-', '') in road_map.URL
