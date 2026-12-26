"""The road camera's pictures and the roads around the car, from the comma's messages to what the panel draws."""
import gzip
from pathlib import Path
import socket
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'tools/jetlink'), str(ROOT / 'openpilot/selfdrive/carrot/cluster')]
import cluster_map as MAP
import hud_map
import hud_navi
import hud_protocol
import hud_road
from openpilot.cereal import log
from openpilot.selfdrive.navigation import helpers, local_roads
from openpilot.selfdrive.navigation.tests.test_rendering import field, varint

SEOUL = 37.5665, 126.9780


def road_tile():
  """A highway through the middle, from the north to the south."""
  line = b''.join(varint(v) for v in (9, 4096, 0, 10, 0, 8192))
  return field(3, field(15, 2) + field(1, b'roads') + field(2, field(2, b'\x00\x00') + field(3, 2) + field(4, line))
               + field(3, b'kind') + field(4, field(1, b'highway')) + field(5, 4096))


# --- the pictures ----------------------------------------------------------------------------------------------------------
@pytest.fixture(scope='module')
def recording():
  """24 pictures of a grey that grows by 4 each time, a whole one every 8."""
  av = pytest.importorskip('av')
  try:
    encoder = av.CodecContext.create('libx265', 'w')
  except av.codec.codec.UnknownCodecError:
    pytest.skip('no HEVC encoder')
  encoder.width, encoder.height, encoder.pix_fmt, encoder.framerate = 320, 192, 'yuv420p', 20
  encoder.options = {'preset': 'ultrafast', 'tune': 'zerolatency',
                     'x265-params': 'keyint=8:min-keyint=8:scenecut=0:bframes=0:log-level=none:repeat-headers=1'}
  packets = []
  for n in range(24):
    frame = av.VideoFrame.from_ndarray(np.concatenate([np.full((192, 320), 60 + 4 * n, np.uint8), np.full((96, 320), 128, np.uint8)]),
                                       format='yuv420p')
    frame.pts = n
    packets += encoder.encode(frame)
  packets += encoder.encode(None)
  assert [packet.is_keyframe for packet in packets] == [n % 8 == 0 for n in range(24)]
  return [bytes(packet) for packet in packets]


def until(condition, seconds=3.):
  end = time.monotonic() + seconds
  while not condition() and time.monotonic() < end:
    time.sleep(.002)
  return condition()


@pytest.fixture
def road(tmp_path):
  address = f'/tmp/hud-road-{time.monotonic_ns()}'   # a Mac has no nameless ones, and tmp_path is too long for it
  video = hud_road.RoadVideo(tmp_path / 'road', address)
  assert until((tmp_path / 'road').exists)            # the comma sends none before
  hud_protocol.clock.__init__()
  hud_protocol.clock.heard(time.monotonic() - 100.)      # the comma's clock shows 100 now
  forward = hud_navi.HostForwarder(address)
  forward.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
  number = [0]

  def send(raw):
    number[0] += 1
    for fragment in hud_navi.fragments(raw, 7, number[0]):
      forward.send(fragment)
      time.sleep(.0005)

  def picture(packets, n, data=None, length=None):
    event = log.Event.new_message()
    encoded = event.init('roadEncodeData')
    encoded.data = packets[n] if data is None else data
    encoded.idx.len = len(encoded.data) if length is None else length
    encoded.idx.frameId, encoded.idx.encodeId, encoded.idx.flags = 500 + n, n, 8 if n % 8 == 0 else 0
    encoded.idx.timestampEof = int((100 + n * .05) * 1e9)
    send(event.to_bytes())
  yield SimpleNamespace(video=video, send=send, picture=picture, wanted=tmp_path / 'road')
  video.close()
  forward.close()
  Path(address).unlink(missing_ok=True)
  hud_protocol.clock.__init__()


def shown(video, n):
  return until(lambda: video.latest() is not None and video.latest().frame_id == 500 + n)


def test_the_pictures_come_with_their_own_time(road, recording):
  assert until(road.wanted.exists) and road.video.latest() is None
  for n in range(3):
    road.picture(recording, n)
    assert shown(road.video, n)
    frame = road.video.latest()
    assert frame.t == pytest.approx(100 + n * .05) and frame.size == (320, 192)
    luma = frame.planes[0][:frame.strides[0] * 192].reshape(192, -1)[:, :320]
    assert abs(float(luma.mean()) - (60 + 4 * n)) < 3
  road.video.close()
  assert not road.wanted.exists() and not any(thread.is_alive() for thread in road.video.threads)


def test_after_a_lost_or_damaged_one_it_waits_for_the_next_whole_picture(road, recording):
  for n in (1, 2):              # it joins in the middle of the recording
    road.picture(recording, n)
  for n in (8, 9, 11, 12):      # 10 is lost
    road.picture(recording, n)
  assert shown(road.video, 9)
  road.picture(recording, 16)
  assert shown(road.video, 16)
  road.picture(recording, 17, recording[17][:len(recording[17]) // 2], len(recording[17]))
  road.picture(recording, 18)
  time.sleep(.1)
  assert road.video.latest().frame_id == 516
  road.send(b'\0\0\0\0no event')
  road.send(hud_map.TILE + b'x')
  for n in range(16, 19):
    road.picture(recording, n)
  assert shown(road.video, 18)


def test_pictures_that_waited_too_long_are_not_shown(road, recording, monkeypatch):
  road.picture(recording, 0)
  assert shown(road.video, 0)
  began = road.video.latest().taken
  assert 0 <= time.monotonic() - began < 1
  monkeypatch.setattr(hud_road, 'LATE', -1.)
  for n in range(1, 9):
    road.picture(recording, n)
  time.sleep(.1)
  assert road.video.latest().frame_id == 500
  monkeypatch.undo()
  road.picture(recording, 9)                 # it needs a whole one now
  road.picture(recording, 16)
  assert shown(road.video, 16) and road.video.latest().taken > began


@pytest.mark.parametrize('which', ['receive', 'decode'])
def test_a_reader_that_ends_says_so_and_asks_for_no_more(tmp_path, monkeypatch, which):
  """The comma sends for as long as the file is there."""
  if which == 'decode':
    import av

    def none(*_):
      raise ValueError('no such decoder')
    monkeypatch.setattr(av, 'CodecContext', SimpleNamespace(create=none))
  address, wanted = f'/tmp/hud-road-{time.monotonic_ns()}', tmp_path / 'road'
  video = hud_road.RoadVideo(wanted, address)
  try:
    if which == 'receive':
      assert until(wanted.exists) and not video.failed
      video.sock.close()
    assert until(lambda: video.failed) and until(lambda: not wanted.exists())
  finally:
    video.close()
    Path(address).unlink(missing_ok=True)
  assert not any(thread.is_alive() for thread in video.threads) and not wanted.exists()


def test_the_commas_clock_by_the_quickest_of_the_last_snapshots():
  clock = hud_protocol.Clock()
  for n in range(200):
    clock.heard(5000. + (1.3 if n % 10 else .004))             # nine of ten are held up
    assert clock.shift == pytest.approx(5000.004)
  for _ in range(clock.LAST):                                  # one of the clocks has stood still for a second
    clock.heard(5001.004)
  assert clock.shift == pytest.approx(5001.004)
  clock.heard(4999.)
  assert clock.shift == 4999.
  clock.heard(9000.5)                                          # the comma has started anew
  assert clock.shift == 9000.5 and len(clock.shifts) == 1


@pytest.mark.parametrize('late', [True, False])
def test_the_first_picture_too_can_be_late(road, recording, late):
  """It was taken for the measure of all others, and a link that hung as it came showed the road of 1.8 s ago."""
  hud_protocol.clock.heard(time.monotonic() - 100. - (1.27 if late else .05))
  road.picture(recording, 0)
  assert until(lambda: road.video.latest() is not None, .4) != late


def test_a_picture_is_as_old_as_it_was_taken(road, recording):
  """The time that it usually takes to come was left out, and one of 0.64 s ago was shown when the link slowed down."""
  for n, age in ((0, .2), (8, .62)):
    hud_protocol.clock.__init__()
    hud_protocol.clock.heard(time.monotonic() - 100. - n * .05 - age + .05)     # the snapshot itself took .05
    road.picture(recording, n)
    time.sleep(.1)
    assert road.video.latest().frame_id == 500
  assert .3 <= time.monotonic() - road.video.latest().taken < 1.


def test_without_the_commas_clock_nothing_is_shown(road, recording, monkeypatch):
  monkeypatch.setattr(hud_protocol.clock, 'shift', None)
  for n in range(3):
    road.picture(recording, n)
  time.sleep(.1)
  assert road.video.latest() is None
  hud_protocol.clock.heard(time.monotonic() - 100.4)
  road.picture(recording, 3)                                   # it needs a whole one now
  road.picture(recording, 8)
  assert shown(road.video, 8)


def test_pictures_that_were_held_up_are_not_shown(road, recording):
  road.picture(recording, 0)
  assert shown(road.video, 0)
  time.sleep(.95)
  for n in range(1, 9):                            # taken .05 to .4 s after it
    road.picture(recording, n)
  time.sleep(.1)
  assert road.video.latest().frame_id == 500
  road.picture(recording, 16)                      # .8 s: the link has caught up
  assert shown(road.video, 16)
  assert .2 <= time.monotonic() - road.video.latest().taken < 1.


def test_a_decoder_that_is_ready_too_late_asks_for_nothing(tmp_path, monkeypatch):
  import av
  closed = threading.Event()
  monkeypatch.setattr(av, 'CodecContext', SimpleNamespace(create=lambda *_: closed.wait(5)))
  address, wanted = f'/tmp/hud-road-{time.monotonic_ns()}', tmp_path / 'road'
  video = hud_road.RoadVideo(wanted, address)
  for thread in video.threads:
    monkeypatch.setattr(thread, 'join', lambda timeout: None)
  video.close()
  closed.set()
  monkeypatch.undo()
  for thread in video.threads:
    thread.join(timeout=2)
  Path(address).unlink(missing_ok=True)
  assert not wanted.exists()


def test_the_map_between_the_pictures_takes_none_of_them(road, recording):
  place = hud_map.tile_place(*SEOUL)
  tile = int(place[0]), int(place[1])
  for n in range(4):
    road.send(hud_map.HERE + hud_map.HERE_BODY.pack(100., *SEOUL, 90., 10.))
    road.send(hud_map.TILE + hud_map.TILE_HEAD.pack(*tile) + gzip.compress(road_tile()))
    road.picture(recording, n)
  assert shown(road.video, 3)
  assert road.video.map.known(place) and len(road.video.map.roads.first) and road.video.map.at.bearing == 90.


def test_a_panel_program_that_hangs_holds_the_data_up_only_once():
  waits, answers = [], iter([None, ConnectionRefusedError(), TimeoutError(), BlockingIOError(), None, None])
  forward = hud_navi.HostForwarder('somewhere', patience=.02)
  timeout = [forward.sock.gettimeout()]
  forward.sock.close()

  def sendto(*_):
    waits.append(timeout[0])
    if (answer := next(answers)) is not None:
      raise answer
  forward.sock = SimpleNamespace(sendto=sendto, settimeout=lambda value: timeout.__setitem__(0, value))
  for _ in range(6):
    forward.send(bytes(100))
  assert waits == [.02, .02, .02, 0., 0., .02]


# --- the roads around ------------------------------------------------------------------------------------------------------
class Archive:
  def __init__(self, empty=()):
    self.asked, self.closed, self.empty, self.broken = [], False, empty, False

  def locate(self, z, x, y):
    assert z == 15
    self.asked.append((x, y))
    return None if (x, y) in self.empty else (len(self.asked), 1)

  def read(self, offset, length):
    if self.broken:
      raise ValueError('damaged')
    return gzip.compress(road_tile())

  def close(self):
    self.closed = True


@pytest.fixture
def source(monkeypatch, tmp_path):
  """MapSource without its thread, a file of the roads and the car in Seoul."""
  archives, at = [], [helpers.NavigationPosition(*SEOUL, 90., 10., 100., 100.)]
  monkeypatch.setattr(helpers, 'navigation_position', lambda sm: at[0])
  monkeypatch.setattr(local_roads, 'KOREA_ROADS', tmp_path / 'roads')
  monkeypatch.setattr(local_roads, 'local_roads', lambda *_: archives.append(Archive()) or archives[-1])
  (tmp_path / 'roads').write_text('x')
  route = SimpleNamespace(carrotRouteId=0, navigationSource='navdy', coordinates=[])

  class Messages(dict):
    valid, recv_time = {'navRoute': True}, {'navRoute': 0.}
  sm = Messages(navRoute=route)
  it = hud_map.MapSource(start=False)

  def step(now):
    sm.recv_time['navRoute'] = now
    it.step(sm, now)
    out = []
    while (raw := it.take()) is not None:
      out.append(raw)
    return out
  return SimpleNamespace(it=it, step=step, at=at, archives=archives, route=route, file=tmp_path / 'roads')


def test_the_tiles_around_are_sent_once_and_then_now_and_then(source):
  now, first = 100., []
  for _ in range(9):
    now += .1
    first += [raw for raw in source.step(now) if raw[:4] == hud_map.TILE]
  places = [hud_map.TILE_HEAD.unpack_from(raw, 4) for raw in first]
  x, y = (int(v) for v in hud_map.tile_place(*SEOUL))
  assert places[0] == (x, y) and set(places) == {(x + i, y + j) for i in (-1, 0, 1) for j in (-1, 0, 1)}
  later = [raw for n in range(200) for raw in source.step(now + .1 * (n + 1)) if raw[:4] == hud_map.TILE]
  assert 8 <= len(later) <= 11 and len({raw[4:12] for raw in later}) >= 8     # every one of them again within 20 s


def test_the_position_goes_once_for_every_new_one(source):
  sent = [raw[:4] for now in (100.1, 100.2, 100.3) for raw in source.step(now)]
  assert sent.count(hud_map.HERE) == 1
  source.at[0] = helpers.NavigationPosition(*SEOUL, 91., 10., 101., 101.)
  assert hud_map.HERE in [raw[:4] for raw in source.step(100.4)]
  source.at[0] = None
  assert not [raw for raw in source.step(100.5) if raw[:4] != hud_map.WAY]


def test_a_map_file_that_is_missing_damaged_or_new(source, monkeypatch):
  source.step(100.1)
  source.archives[0].broken = True
  assert hud_map.TILE not in [raw[:4] for raw in source.step(100.2)] and source.archives[0].closed
  assert hud_map.TILE not in [raw[:4] for raw in source.step(110.)] and len(source.archives) == 1
  assert hud_map.TILE in [raw[:4] for raw in source.step(131.)] and len(source.archives) == 2
  source.file.unlink()
  monkeypatch.setattr(local_roads, 'local_roads', lambda *_: None)
  assert hud_map.TILE not in [raw[:4] for raw in source.step(170.)] and source.archives[1].closed


def test_the_way_on_is_sent_and_ends_with_the_route(source):
  latitude, longitude = SEOUL
  points = [(longitude + i * .001, latitude) for i in range(-10, 60)]
  source.route.coordinates = [SimpleNamespace(longitude=x, latitude=y) for x, y in points]
  source.route.carrotRouteId = 5
  way, = (raw[4:] for raw in source.step(100.1) if raw[:4] == hud_map.WAY)
  way = np.frombuffer(way, '<f8').reshape(-1, 2)
  east = (way[:, 0] - longitude) * 88_200     # m
  assert -200 < east[0] <= -60 and 1500 <= east[-1] < 1650 and np.allclose(way[:, 1], latitude)
  source.at[0] = helpers.NavigationPosition(latitude + .02, longitude, 90., 10., 103., 103.)    # 2 km away from it
  assert [raw for raw in source.step(103.) if raw[:4] == hud_map.WAY] == [hud_map.WAY]
  source.at[0] = helpers.NavigationPosition(latitude, longitude + .03, 90., 10., 106., 106.)    # and back, further on
  assert len(next(raw for raw in source.step(106.) if raw[:4] == hud_map.WAY)) > 100
  source.route.carrotRouteId = 0
  assert [raw for raw in source.step(106.1) if raw[:4] == hud_map.WAY] == [hud_map.WAY]


@pytest.mark.parametrize('raw', [
  hud_map.HERE, hud_map.HERE + b'x', hud_map.HERE + hud_map.HERE_BODY.pack(1., float('nan'), 1., 1., 1.),
  hud_map.HERE + hud_map.HERE_BODY.pack(1., 91., 1., 1., 1.), hud_map.WAY + b'123', hud_map.WAY + np.array([1e9, 1.]).tobytes(),
  hud_map.TILE, hud_map.TILE + bytes(8) + b'no gzip', hud_map.TILE + bytes(8) + gzip.compress(road_tile())[:-9],
  hud_map.TILE + bytes(8) + gzip.compress(bytes(hud_map.MAX_TILE + 1)), hud_map.TILE + bytes(8) + gzip.compress(b'\xff' * 30),
])
def test_what_makes_no_sense_is_refused_and_changes_nothing(raw):
  road_map = MAP.RoadMap()
  with pytest.raises(ValueError):
    hud_map.read(raw, road_map, 0.)
  assert road_map.at is None and not road_map.tiles and not len(road_map.route)


def test_a_message_of_the_map_is_no_picture():
  assert not hud_map.is_map(log.Event.new_message(valid=True).to_bytes())
  assert all(hud_map.is_map(kind) for kind in (hud_map.TILE, hud_map.HERE, hud_map.WAY))


def test_the_place_on_the_map_is_that_of_the_file():
  x, y = hud_map.tile_place(*SEOUL)
  assert (int(x), int(y)) == (27941, 12689) and MAP.TILES == 1 << hud_map.ZOOM
