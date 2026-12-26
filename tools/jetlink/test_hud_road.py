"""The road camera's pictures and the roads around the car, from the comma's messages to what the panel draws."""
import array
import gzip
import math
from multiprocessing.connection import Connection
import os
from pathlib import Path
import signal
import socket
import subprocess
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
NORTH_M, EAST_M = 111_195., 88_140.     # m per degree there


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


@pytest.fixture(params=['RoadReader'])
def road(tmp_path, request):
  address = f'/tmp/hud-road-{time.monotonic_ns()}'   # a Mac has no nameless ones, and tmp_path is too long for it
  video = getattr(hud_road, request.param)(tmp_path / 'road', address)
  assert until((tmp_path / 'road').exists, 15.)       # the comma sends none before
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
  return until(lambda: video.frame is not None and video.frame.frame_id == 500 + n)


def test_the_pictures_come_with_their_own_time(road, recording):
  assert until(road.wanted.exists) and road.video.frame is None
  for n in range(3):
    road.picture(recording, n)
    assert shown(road.video, n)
    frame = road.video.frame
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
  assert road.video.frame.frame_id == 516
  road.send(b'\0\0\0\0no event')
  road.send(hud_map.TILE + b'x')
  for n in range(16, 19):
    road.picture(recording, n)
  assert shown(road.video, 18)


def test_pictures_that_waited_too_long_are_not_shown(road, recording, monkeypatch):
  road.picture(recording, 0)
  assert shown(road.video, 0)
  began = road.video.frame.taken
  assert 0 <= time.monotonic() - began < 1
  monkeypatch.setattr(hud_road, 'LATE', -1.)
  for n in range(1, 9):
    road.picture(recording, n)
  time.sleep(.1)
  assert road.video.frame.frame_id == 500
  monkeypatch.undo()
  road.picture(recording, 9)                 # it needs a whole one now
  road.picture(recording, 16)
  assert shown(road.video, 16) and road.video.frame.taken > began


@pytest.mark.parametrize('which', ['receive', 'decode'])
def test_a_reader_that_ends_says_so_and_asks_for_no_more(tmp_path, monkeypatch, which):
  """The comma sends for as long as the file is there."""
  if which == 'decode':
    import av

    def none(*_):
      raise ValueError('no such decoder')
    monkeypatch.setattr(av, 'CodecContext', SimpleNamespace(create=none))
  address, wanted = f'/tmp/hud-road-{time.monotonic_ns()}', tmp_path / 'road'
  video = hud_road.RoadReader(wanted, address)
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
  assert until(lambda: road.video.frame is not None, .4) != late


def test_a_picture_is_as_old_as_it_was_taken(road, recording):
  """The time that it usually takes to come was left out, and one of 0.64 s ago was shown when the link slowed down."""
  for n, age in ((0, .2), (8, .62)):
    hud_protocol.clock.__init__()
    hud_protocol.clock.heard(time.monotonic() - 100. - n * .05 - age + .05)     # the snapshot itself took .05
    road.picture(recording, n)
    time.sleep(.1)
    assert road.video.frame.frame_id == 500
  assert .3 <= time.monotonic() - road.video.frame.taken < 1.


def test_without_the_commas_clock_nothing_is_shown(road, recording, monkeypatch):
  monkeypatch.setattr(hud_protocol.clock, 'shift', None)
  for n in range(3):
    road.picture(recording, n)
  time.sleep(.1)
  assert road.video.frame is None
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
  assert road.video.frame.frame_id == 500
  road.picture(recording, 16)                      # .8 s: the link has caught up
  assert shown(road.video, 16)
  assert .2 <= time.monotonic() - road.video.frame.taken < 1.


def test_a_decoder_that_is_ready_too_late_asks_for_nothing(tmp_path, monkeypatch):
  import av
  closed = threading.Event()
  monkeypatch.setattr(av, 'CodecContext', SimpleNamespace(create=lambda *_: closed.wait(5)))
  address, wanted = f'/tmp/hud-road-{time.monotonic_ns()}', tmp_path / 'road'
  video = hud_road.RoadReader(wanted, address)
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


# --- and all of it from a program of its own --------------------------------------------------------------------------------
OWN = pytest.mark.parametrize('road', ['RoadVideo'], indirect=True)


@OWN
def test_the_other_program_hands_on_the_pictures_and_the_map(road, recording):
  place = hud_map.tile_place(*SEOUL)
  tile = int(place[0]), int(place[1])
  road.video.latest()                              # tells it the comma's clock
  road.send(hud_map.HERE + hud_map.HERE_BODY.pack(100., *SEOUL, 90., 10.))
  road.send(hud_map.WAY + np.array([[126.978, 37.566], [126.978, 37.567]]).tobytes())
  for _ in range(3):
    road.send(hud_map.TILE + hud_map.TILE_HEAD.pack(*tile) + gzip.compress(road_tile()))
  frames = []
  for n in range(10):                              # more than there are places for them
    road.picture(recording, n)
    assert until(lambda n=n: road.video.latest() is not None and road.video.latest().frame_id == 500 + n)
    frames.append(road.video.latest())
    luma, blue, _ = frames[-1].planes
    assert abs(float(luma[:frames[-1].strides[0] * 192].reshape(192, -1)[:, :320].mean()) - (60 + 4 * n)) < 3
    assert len(blue) == frames[-1].strides[1] * 96 and abs(float(blue[:160].mean()) - 128) < 3
  assert frames[3].size == (320, 192) and frames[3].t == pytest.approx(100.15) and 0 < time.monotonic() - frames[9].taken < 5
  known = road.video.map
  assert known.known(place) and len(known.roads.first) and known.at.bearing == 90. and len(known.route) == 2
  assert road.video.shift == pytest.approx(hud_protocol.clock.shift)
  began = time.monotonic()
  road.video.close()
  assert time.monotonic() - began < .05                        # the drawing goes on
  road.video.thread.join(timeout=5)
  assert road.video.process.poll() is not None and not road.wanted.exists() and not road.video.failed
  assert float(frames[9].planes[0][:320].mean()) > 90          # the panel may still draw the last one


def test_a_tile_and_a_picture_at_once_do_not_mix():
  """They come from two threads, and what is longer than the pipe holds goes in parts."""
  ours, theirs = os.pipe()
  out, back = hud_road.Sender(theirs), Connection(ours, writable=False)
  each, size = 40, 300_000

  def send(kind):
    for n in range(each):
      out.send((kind, n, bytes([n]) * size))
  threads = [threading.Thread(target=send, args=(kind,)) for kind in ('picture', 'put')]
  for thread in threads:
    thread.start()
  got = [back.recv() for _ in range(2 * each)]
  for thread in threads:
    thread.join()
  for name in ('picture', 'put'):
    assert [(n, data == bytes([n]) * size) for kind, n, data in got if kind == name] == [(n, True) for n in range(each)]
  back.close()
  out.close()


@OWN
def test_without_the_commas_clock_the_other_program_shows_nothing(road, recording, monkeypatch):
  monkeypatch.setattr(hud_protocol.clock, 'shift', None)
  road.video.latest()
  road.picture(recording, 0)
  time.sleep(.2)
  assert road.video.latest() is None


@OWN
def test_when_the_other_program_dies_it_says_so_and_asks_for_no_more(road):
  assert not road.video.failed
  road.video.process.kill()
  assert until(lambda: road.video.failed)
  assert not road.wanted.exists() and road.video.process.poll() is not None
  road.video.close()


@OWN
def test_the_next_one_begins_when_the_one_before_has_ended(road):
  """Else the old one would take away the file by which the comma sends."""
  road.video.close()
  address = f'/tmp/hud-road-{time.monotonic_ns()}'
  again = hud_road.RoadVideo(road.wanted, address)
  try:
    assert until(lambda: again.process is not None, 5.) and road.video.process.poll() is not None
    assert until(road.wanted.exists, 15.) and again.latest() is None
  finally:
    again.close()
    again.thread.join(timeout=5)
    Path(address).unlink(missing_ok=True)
  assert not road.wanted.exists()


@OWN
def test_a_program_that_hangs_ends_too(road):
  os.kill(road.video.process.pid, signal.SIGSTOP)
  road.video.close()
  road.video.thread.join(timeout=2)
  assert not road.video.thread.is_alive() and road.video.process.poll() is not None and not road.wanted.exists()


def test_closing_does_not_wait_for_one_that_is_just_starting(tmp_path, monkeypatch):
  begun, made = threading.Event(), []

  def slowly(*_, **__):
    begun.set()
    time.sleep(.3)
    made.append(subprocess.Popen(['/bin/sleep', '30'], stdin=subprocess.PIPE))
    return made[0]
  monkeypatch.setattr(hud_road, 'subprocess', SimpleNamespace(Popen=slowly, PIPE=subprocess.PIPE))
  video = hud_road.RoadVideo(tmp_path / 'road', 'somewhere')
  assert begun.wait(5)
  began = time.monotonic()
  video.close()
  assert time.monotonic() - began < .05
  video.thread.join(timeout=5)
  assert made[0].poll() is not None and not video.failed


def test_a_picture_whose_place_has_another_one_by_now_is_not_shown(tmp_path):
  video = hud_road.RoadVideo(tmp_path / 'road', f'/tmp/hud-road-{time.monotonic_ns()}')
  try:
    video.told[2:2 + hud_road.SLOTS] = array.array('d', [7., 2., 3., 4., 5., 6.])
    video.held = 'second', 1, 2
    assert video.latest() == 'second' and video.told[1] == 1.
    video.held = 'first', 0, 1                                  # told late: the seventh is there already
    assert video.latest() == 'second' and video.told[1] == 1.
    video.held = 'seventh', 0, 7
    assert video.latest() == 'seventh' and video.told[1] == 0.
  finally:
    video.close()
    video.thread.join(timeout=5)


def test_one_that_is_closed_before_it_has_begun_starts_nothing(tmp_path):
  hold = threading.Event()
  before = threading.Thread(target=hold.wait)
  before.start()
  hud_road.RoadVideo.newest = before
  video = hud_road.RoadVideo(tmp_path / 'road', 'somewhere')
  video.close()
  hold.set()
  video.thread.join(timeout=5)
  assert video.process is None and not video.failed and not (tmp_path / 'road').exists()


def test_without_another_thread_there_is_no_picture_and_nothing_is_left(tmp_path, monkeypatch):
  def none(_):
    raise RuntimeError("can't start new thread")
  monkeypatch.setattr(threading.Thread, 'start', none)
  with pytest.raises(OSError):                                 # cluster_ar_draw tries again later
    hud_road.RoadVideo(tmp_path / 'road', 'somewhere')


def test_the_place_that_the_panel_draws_from_is_left_alone(tmp_path, monkeypatch):
  given = {}
  sent = []

  class Reader:
    failed = True

    def __init__(self, *_):
      given['reader'] = self

    def close(self):
      picture = SimpleNamespace(size=(4, 2), strides=(4, 2, 2), planes=(np.zeros(8, np.uint8), np.zeros(2, np.uint8), np.zeros(2, np.uint8)))
      monkeypatch.setattr(hud_road, 'replace', lambda picture, planes: picture)
      for _ in range(20):
        self.show(picture)
  monkeypatch.setattr(hud_road, 'RoadReader', Reader)
  monkeypatch.setattr(hud_road, 'Sender', lambda pipe: SimpleNamespace(send=lambda message: sent.append(message[2])))
  with open(tmp_path / 'memory', 'w+b') as file:
    file.truncate(hud_road.SHARED)
    memory = hud_road.mmap.mmap(file.fileno(), hud_road.SHARED)
    memoryview(memory)[hud_road.TOLD:hud_road.TOLD + 16].cast('d')[1] = 2.
    hud_road.serve(str(tmp_path / 'road'), 'somewhere', file.fileno(), 0)
  assert len(sent) == 20 and set(sent) == {0, 1, 3, 4, 5} and all(a != b for a, b in zip(sent, sent[1:], strict=False))


def test_the_other_program_ends_with_the_panels(tmp_path):
  address, wanted = f'/tmp/hud-road-{time.monotonic_ns()}', tmp_path / 'road'
  code = f"""
import sys; sys.path[:0] = {sys.path!r}
import hud_road, time, pathlib, os, signal
video = hud_road.RoadVideo(pathlib.Path({str(wanted)!r}), {address!r})
while not video.wanted.exists(): time.sleep(.01)
print(video.process.pid, flush=True)
os.kill(os.getpid(), signal.SIGKILL)
"""
  run = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=20)
  assert int(run.stdout) > 0 and until(lambda: not wanted.exists())
  Path(address).unlink(missing_ok=True)


def test_a_tile_is_told_again_only_after_a_while(monkeypatch):
  told, now = [], [100.]
  monkeypatch.setattr(hud_road.time, 'monotonic', lambda: now[0])
  teller = hud_road.Teller(told.append)
  for second in range(0, 26, 2):
    now[0] = 100. + second
    if not teller.has((1, 2), b'x'):
      teller.tile((1, 2), b'x', [])
  assert [message[:3] for message in told] == [('put', (1, 2), b'x')] * 3
  assert not teller.has((1, 2), b'y') and not teller.has((3, 2), b'x')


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
    valid, recv_time = dict.fromkeys(hud_map.SERVICES, True), dict.fromkeys(hud_map.SERVICES, 0.)
  car, odometry = SimpleNamespace(vEgo=20.), SimpleNamespace(rot=[0., 0., 0.])
  sm = Messages(navRoute=route, carState=car, cameraOdometry=odometry)
  it, silent = hud_map.MapSource(start=False), set()

  def step(now):
    sm.recv_time.update(dict.fromkeys(sm.recv_time.keys() - silent, now))
    it.step(sm, now)
    out = []
    while (raw := it.take()) is not None:
      out.append(raw)
    return out
  return SimpleNamespace(it=it, step=step, at=at, archives=archives, route=route, car=car, sm=sm, odometry=odometry, silent=silent,
                         file=tmp_path / 'roads')


def follow_a_road(source, *corners):
  """The app guides along these places, given in metres east and north of the car."""
  latitude, longitude = SEOUL
  source.route.coordinates = [SimpleNamespace(longitude=longitude + east / EAST_M, latitude=latitude + north / NORTH_M) for east, north in corners]
  source.route.carrotRouteId += 1


def heres(source, *times):
  """The positions that go to the panel: time, metres east and north, bearing, speed."""
  out = []
  for raw in (raw for now in times for raw in source.step(now) if raw[:4] == hud_map.HERE):
    t, latitude, longitude, bearing, speed = hud_map.HERE_BODY.unpack(raw[4:])
    out.append((t, (longitude - SEOUL[1]) * EAST_M, (latitude - SEOUL[0]) * NORTH_M, bearing, speed))
  return out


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


def test_a_position_goes_out_as_it_was_taken(source):
  """The comma puts it forward by its old bearing: in a turn that is beside the road, and the map slid there."""
  latitude, longitude = SEOUL
  source.at[0] = helpers.NavigationPosition(latitude, longitude + 12. / EAST_M, 90., 10., 101.2, 100.)
  (t, east, north, bearing, speed), = heres(source, 101.3)
  assert (t, bearing, speed) == (100., 90., 10.) and east == pytest.approx(0., abs=.1) and north == pytest.approx(0., abs=.1)


def without_positions(source, since, until, turn=lambda now: 0., held=None):
  """turn: rad/s to the right; held: the last position, if it goes on being told."""
  source.at[0], went, now = held, [], since
  while now < until - 1e-6:
    now += .1
    if 'cameraOdometry' not in source.silent:
      source.odometry.rot = [0., 0., turn(now)]
    went += heres(source, now)
  return went


def test_without_positions_it_goes_on_along_the_route(source):
  """In a tunnel the map went away after a second."""
  follow_a_road(source, (-100, 0), (100, 0), (100, 900))
  heres(source, 100.)
  went = without_positions(source, 100., 110., lambda now: -math.pi / 2 if 104.5 < now < 105.5 else 0.)        # 200 m at 20 m/s
  assert len(went) >= 99 and all(a[0] < b[0] for a, b in zip(went, went[1:], strict=False))
  assert went[0][3] == pytest.approx(90., abs=1.) and abs(math.remainder(went[-1][3], 360.)) < 1.
  assert went[-1][1] == pytest.approx(100., abs=2.) and went[-1][2] == pytest.approx(100., abs=4.) and went[-1][4] == pytest.approx(20., abs=.1)
  source.car.vEgo = 0.
  stands = without_positions(source, 110., 115.)
  assert len(stands) == 50 and stands[-1][1:3] == stands[1][1:3] == pytest.approx(went[-1][1:3], abs=1.1)
  source.at[0] = helpers.NavigationPosition(*SEOUL, 90., 10., 115.1, 115.1)
  assert heres(source, 115.1)[-1][1] == pytest.approx(0., abs=.1)                  # a real one counts again at once


@pytest.mark.parametrize('route, turn', [
  (((-100, 0), (100, 0), (100, 9000)), lambda now: 0.),                                       # it did not turn
  (((-100, 0), (9000, 0)), lambda now: math.pi / 4 if 105. < now < 107. else 0.),                # or turned off
  (((-100, 0), (9000, 0)), lambda now: math.radians(65.) / 2 if 105. < now < 107. else 0.)])     # not much, and then straight on
def test_away_from_the_route_nothing_is_made_up(source, route, turn):
  follow_a_road(source, *route)
  heres(source, 100.)
  went = without_positions(source, 100., 130., turn)
  assert 103. < went[-1][0] < 108. and source.it.base is None
  source.at[0] = helpers.NavigationPosition(*SEOUL, 90., 10., 130.1, 130.1)
  assert heres(source, 130.1) and without_positions(source, 130.1, 131.)


def test_straight_on_where_the_route_turns_a_moment_after_the_last_position(source):
  """The route's direction is that over 100 m, so there it has turned by half already."""
  follow_a_road(source, (-300, 0), (5, 0), (5, 9000))
  heres(source, 100.)
  went = without_positions(source, 100., 130.)
  assert (not went or went[-1][0] < 108.) and source.it.base is None


@pytest.mark.parametrize('since', [100., 102.])
def test_after_a_turn_that_was_not_heard_nothing_is_made_up(source, since):
  follow_a_road(source, (-100, 0), (9000, 0))
  source.car.vEgo = 6.
  heres(source, 100.)
  turn = lambda now: math.pi / 8 if now < 104. else 0.                          # noqa: E731
  without_positions(source, 100., since, turn)
  source.sm.valid['cameraOdometry'] = False
  without_positions(source, since, since + 2., turn)
  source.sm.valid['cameraOdometry'] = True
  assert not without_positions(source, since + 2., 130., turn) and source.it.base is None


@pytest.mark.parametrize('silence', [.4, .8, 1.3])
@pytest.mark.parametrize('since', [100., 101., 102.])
def test_a_turn_that_was_heard_in_part_counts_as_a_whole(source, since, silence):
  """The last message stays there while no new ones come."""
  follow_a_road(source, (-100, 0), (9000, 0))
  source.car.vEgo = 5.
  heres(source, 100.)
  turn = lambda now: math.radians(80.) / 2.5 if 100.5 < now < 103. else 0.      # noqa: E731
  went = without_positions(source, 100., since, turn)
  source.silent.add('cameraOdometry')
  went += without_positions(source, since, since + silence, turn)
  source.silent.clear()
  went += without_positions(source, since + silence, 130., turn)
  assert (not went or went[-1][0] < 109.) and source.it.base is None


def stops_at_the_lights(source):
  follow_a_road(source, (-300, 0), (5, 0), (5, 9000))
  source.at[0] = helpers.NavigationPosition(SEOUL[0], SEOUL[1] - 60. / EAST_M, 90., 12., 90., 90.)
  heres(source, 90.)
  source.car.vEgo = 0.
  for now in (90. + n / 10 for n in range(1, 51)):
    source.at[0] = helpers.NavigationPosition(*SEOUL, 0., 0., now, now)
    source.step(now)


@pytest.mark.parametrize('turns', [True, False])
def test_after_standing_it_heads_where_it_did_before(source, turns):
  """The bearing told while it stands is any, and 5 m on the route turns."""
  stops_at_the_lights(source)
  assert not without_positions(source, 95., 100.)
  source.car.vEgo = 6.
  went = without_positions(source, 100., 130., lambda now: -math.pi / 6 if turns and now < 103. else 0.)
  if turns:
    assert went[-1][0] > 129.9 and went[-1][2] == pytest.approx(175., abs=8.)
  else:
    assert (not went or went[-1][0] < 110.) and source.it.base is None


def test_a_turn_right_after_a_slow_position_counts(source):
  follow_a_road(source, (-100, 0), (9000, 0))
  heres(source, 100.)
  source.at[0], source.car.vEgo = helpers.NavigationPosition(*SEOUL, 90., 2.4, 101., 101.), 2.4
  heres(source, *(100. + n / 10 for n in range(1, 11)))
  source.car.vEgo = 5.
  went = without_positions(source, 101., 130., lambda now: -math.pi / 8 if now < 105. else 0.)
  assert (not went or went[-1][0] < 110.) and source.it.base is None


@pytest.mark.parametrize('silent', [False, True])
@pytest.mark.parametrize('every', [1, 5])
def test_a_turn_while_slow_positions_come_counts(source, every, silent):
  """They come at the same moment as the car's data, or go on while those do not."""
  follow_a_road(source, (-100, 0), (9000, 0))
  heres(source, 99.)
  source.car.vEgo = 2.4
  for n in range(1, 43):                                                        # 90 degrees to the left on the spot of the first one
    now = 99. + n / 10
    if silent:
      source.silent.add('cameraOdometry')
    source.odometry.rot = [0., 0., -math.pi / 8 if n <= 40 and not silent else 0.]
    if n % every == 0:
      source.at[0] = helpers.NavigationPosition(*SEOUL, 90., 2.4, now, now)
    source.step(now)
  source.silent.clear()
  went = without_positions(source, 103.2, 130.)
  assert (not went or went[-1][0] < 109.) and source.it.base is None or source.it.heading is None and not went


@pytest.mark.parametrize('late', [0., .8, 1.5])
def test_a_late_position_does_not_undo_the_turn_since(source, late):
  """65 degrees to the left in 2.5 s; the last position is of its middle, or its bearing would tell all."""
  follow_a_road(source, (-100, 0), (9000, 0))
  source.car.vEgo = 5.
  heres(source, 98.)
  turn = lambda now: -math.radians(65.) / 2.5 if 100. < now <= 102.5 else 0.   # noqa: E731
  without_positions(source, 98., 101. + late, turn)
  source.at[0] = helpers.NavigationPosition(*SEOUL, 90. - 26., 5., 101., 101.)
  source.odometry.rot = [0., 0., turn(101. + late + .1)]
  source.step(101. + late + .1)
  went = without_positions(source, 101. + late + .1, 130., turn)
  assert (not went or went[-1][0] < 109.) and source.it.base is None


def test_a_position_goes_with_the_speed_it_had_then_without_the_turning_too(source):
  source.at[0], source.car.vEgo = None, 0.
  heres(source, *(97. + n / 10 for n in range(10)))
  source.silent.add('cameraOdometry')
  source.at[0] = helpers.NavigationPosition(*SEOUL, 0., 0., 98., 97.5)
  heres(source, 98.)
  source.at[0] = helpers.NavigationPosition(*SEOUL, 0., 2.6, 100., 99.)                             # it has begun to drive
  (_, _, _, _, speed), = heres(source, 100.)
  assert speed < .1 or speed == pytest.approx(2.6 / 1.5, abs=.1)                                    # it was put back by 2.6 m
  source.at[0] = helpers.NavigationPosition(SEOUL[0], SEOUL[1] + 25. / EAST_M, 90., 20., 101., 100.)
  assert heres(source, 101.)[0][4] > 2.5


def test_a_position_goes_with_the_speed_it_had_then(source):
  """Carrot tells the speed of now with it: a position of the car at the lights seemed to have a bearing, and the map turned round."""
  source.at[0], source.car.vEgo, told = None, 0., []
  for n in range(60):
    now = 97. + n / 10
    source.car.vEgo = max(0., 2.6 * (now - 98.))
    source.at[0] = helpers.NavigationPosition(*SEOUL, 0. if now < 99.5 else 90., source.car.vEgo, now, now - 1.)
    told += heres(source, now)
  assert len(told) > 40 and all(speed == pytest.approx(max(0., 2.6 * (t - 98.)), abs=.2) for t, *_, speed in told if t > 97.)
  assert all(speed < 2.5 for *_, bearing, speed in told if bearing == 0.)


def test_a_position_that_comes_late_is_as_good(source):
  follow_a_road(source, (-100, 0), (9000, 0))
  source.at[0], source.car.vEgo = None, 10.
  heres(source, *(97. + n / 10 for n in range(30)))
  source.at[0] = helpers.NavigationPosition(*SEOUL, 90., 10., 98.6, 98.6)
  heres(source, 100.)
  assert without_positions(source, 100., 105.)[-1][1] == pytest.approx(64., abs=1.)


def test_when_nobody_knows_where_it_heads_nothing_is_made_up(source):
  follow_a_road(source, (-100, 0), (9000, 0))
  source.at[0], source.car.vEgo = helpers.NavigationPosition(*SEOUL, 90., 0., 100., 100.), 0.
  heres(source, 100.)
  source.car.vEgo = 10.
  assert not without_positions(source, 100., 110.)


def test_a_new_route_without_positions_has_to_lead_where_it_goes(source):
  follow_a_road(source, (-100, 0), (9000, 0))
  heres(source, 100.)
  assert without_positions(source, 100., 105.)[-1][1] == pytest.approx(100., abs=1.)
  follow_a_road(source, (90, 0), (400, 0), (400, 5000))                          # straight on for now
  assert without_positions(source, 105., 110.)[-1][1] == pytest.approx(200., abs=1.)
  follow_a_road(source, (190, 0), (201, 0), (201, 5000))                         # and it goes straight on where this one turns
  went = without_positions(source, 110., 140.)
  assert (not went or went[-1][0] < 113.) and source.it.base is None


def test_standing_beside_its_route_it_stays_there(source):
  follow_a_road(source, (-100, 20), (9000, 20))
  heres(source, 100.)
  source.car.vEgo = 0.
  assert not without_positions(source, 100., 110.)
  source.car.vEgo = 10.
  assert without_positions(source, 110., 112.)[-1][2] == pytest.approx(20., abs=.1)
  follow_a_road(source, (-100, 39), (9000, 39))                                 # so far off it goes another way
  source.at[0] = helpers.NavigationPosition(*SEOUL, 90., 10., 113., 113.)
  assert heres(source, 113.) and not without_positions(source, 113., 118.)


@pytest.mark.parametrize('turn', [0., -math.pi / 2])
def test_what_it_does_while_the_last_position_is_still_told_counts(source, turn):
  """The comma tells it for 2 s more, and in them the car went on or turned off."""
  follow_a_road(source, (-100, 0), (9000, 0))
  heres(source, 100.)
  assert not without_positions(source, 100., 102., lambda now: turn / 2, source.at[0])
  went = without_positions(source, 102., 103.)
  if turn:
    assert not went and not without_positions(source, 103., 130.) and source.it.base is None
  else:
    assert went[0][1] == pytest.approx(42., abs=.5) and went[-1][1] == pytest.approx(60., abs=.5)


def test_a_small_difference_adds_up_to_nothing(source):
  follow_a_road(source, (-100, 0), (20_000, 0))
  heres(source, 100.)
  assert len(without_positions(source, 100., 400., lambda now: math.radians(.5))) >= 2999


def test_without_its_route_for_a_moment_it_goes_on_and_longer_it_does_not(source):
  follow_a_road(source, (-100, 0), (9000, 0))
  heres(source, 100.)
  first = without_positions(source, 100., 105.)
  number, source.route.carrotRouteId = source.route.carrotRouteId, 0
  assert not without_positions(source, 105., 107.)
  source.route.carrotRouteId = number              # the same one, read anew
  second = without_positions(source, 107., 110.)
  assert first[-1][1] == pytest.approx(100., abs=1.) and second[-1][1] == pytest.approx(200., abs=3.)     # no step back
  source.sm.valid['carState'] = False
  assert not without_positions(source, 110., 112.)
  source.sm.valid['carState'] = True
  assert not without_positions(source, 112., 120.)                                 # nobody knows how far it went


def test_without_positions_it_ends_with_the_route_and_after_a_while(source):
  follow_a_road(source, (-100, 0), (30, 0))
  heres(source, 100.)
  assert without_positions(source, 100., 106.)[-1][1] == pytest.approx(29., abs=1.5)
  follow_a_road(source, (-100, 0), (3000, 0))
  source.at[0], source.car.vEgo = helpers.NavigationPosition(*SEOUL, 90., 10., 200., 200.), 10.
  heres(source, 200.)
  source.car.vEgo = 1.
  assert without_positions(source, 200., 203. + hud_map.LOST)[-1][0] == pytest.approx(200. + hud_map.LOST, abs=.3)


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
