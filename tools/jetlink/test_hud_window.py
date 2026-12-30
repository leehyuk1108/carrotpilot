"""The window view's pictures: from the comma's setting, over the cable, to the part of the driver camera's picture the panel draws."""
from io import BytesIO
import math
import os
from pathlib import Path
import socket
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / 'tools/jetlink'), str(ROOT / 'tools/jetlink/jetson_v3'), str(ROOT / 'openpilot/selfdrive/carrot/cluster')]
import cluster_link as link
import cluster_window as W
import hud_navi
import hud_protocol
import hud_road
import hud_window as H
from openpilot import cereal
from openpilot.cereal import log

SIZE = (1344, 760)


# --- the comma asks, the Jetson says when it wants them -----------------------------------------------------------------------
@pytest.mark.parametrize('on, mode, onroad, connected, asks', [
  (True, 3, True, True, True), (True, 2, True, True, True), (True, 5, True, True, True), (False, 3, True, True, False),
  (True, 1, True, True, True), (True, 6, True, True, True), (True, 0, True, True, False), (True, 3, False, True, False), (True, 3, True, False, False)])
def test_the_comma_offers_them_for_every_display_mode_but_off(on, mode, onroad, connected, asks):
  params = SimpleNamespace(get_bool=lambda key: {W.ON_PARAM: on}[key], get_int=lambda key: {'ClusterHudDisplayMode': mode}[key])
  assert link.Vehicle.window_view(SimpleNamespace(params=params, connected=connected), onroad) is asks


def test_a_comma_built_before_the_setting_goes_on_without_it():
  def unknown(key):
    raise KeyError(key)
  assert link.Vehicle.window_view(SimpleNamespace(params=SimpleNamespace(get_bool=unknown), connected=True), True) is False


@pytest.mark.parametrize('said, answer, window', [
  (b'2', b'2', False), (b'62', b'2', True), (b'63', b'3', True), (b'64\0\0\0\x02ab', b'4ab', True), (b'4\0\0\0\x02ab', b'4ab', False)])
def test_the_answer_says_whether_the_window_is_wanted(monkeypatch, said, answer, window):
  monkeypatch.setattr(link, 'put', lambda pipe, data, limit: None)
  monkeypatch.setattr(link, 'take', lambda pipe, size, end: pipe.read(size))
  got = link.send_frame(SimpleNamespace(stdin=None, stdout=BytesIO(said)), b'x')
  assert got == answer and got.window is window


@pytest.fixture
def receiver(monkeypatch, tmp_path):
  handed = []

  class Forwarder:
    def __init__(self, address=None):
      self.address = address
      handed.append((address, 'open'))

    def send(self, data):
      handed.append((self.address, data))

    def close(self):
      handed.append((self.address, 'close'))
  monkeypatch.setattr(link, 'RUN', tmp_path)
  monkeypatch.setattr(link, 'PACKET', tmp_path / 'snapshot')
  monkeypatch.setattr(link, 'road_forwarder', lambda video, address=link.hud_road.ADDRESS: Forwarder(address))
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', Forwarder)
  monkeypatch.setattr(link.time, 'CLOCK_BOOTTIME', getattr(link.time, 'CLOCK_BOOTTIME', link.time.CLOCK_MONOTONIC), raising=False)

  def run(*packets):
    output = BytesIO()
    link.receive(BytesIO(b''.join(link.SIZE.pack(kind | len(data)) + data for data, kind in packets)), output, True)
    return output.getvalue(), [what for address, what in handed if address == H.ADDRESS]
  return SimpleNamespace(run=run, folder=tmp_path)


ASKS, NOT_ANY_MORE = b'{"window_view":true}', b'{"window_view":false}'


def test_the_receiver_hands_them_to_the_panel_as_long_as_it_shows_the_window(receiver):
  for name in ('active', 'connected', 'window'):
    (receiver.folder / name).touch()
  said, handed = receiver.run((b'early', link.DRIVER), (ASKS, 0), (b'one', link.DRIVER), (b'road', link.ROAD), (NOT_ANY_MORE, 0), (b'late', link.DRIVER))
  assert said == b'622' and handed == ['open', b'one', 'close']


def test_the_driver_cameras_pictures_go_after_all_else_with_a_number_of_their_own(monkeypatch):
  def one(age):
    event = log.Event.new_message()
    event.init(H.STREAM).idx.timestampEof = time.monotonic_ns() - int(age * 1e9)
    return event.to_bytes()
  now, sent = one(.05), []
  waiting = [one(2.), now]
  camera, sock = link.DriverCamera(), SimpleNamespace(receive=lambda non_blocking: waiting.pop(0) if waiting else None)
  camera.send(None, 0.)                                       # nobody has asked
  asked = []
  messaging = SimpleNamespace(sub_sock=lambda name, conflate, timeout: asked.append(name) or sock)
  monkeypatch.setitem(sys.modules, 'openpilot.cereal.messaging', messaging)
  monkeypatch.setattr(cereal, 'messaging', messaging, raising=False)
  camera.want(True)
  camera.want(True)
  assert asked == [H.STREAM]
  monkeypatch.setattr(link, 'put_messages', lambda pipe, kind, messages, patience: sent.append((kind, list(messages), patience)))
  camera.send(SimpleNamespace(stdin=None), 0.)
  assert sent == [(link.DRIVER, [(now, camera.epoch, 1)], .1)]
  waiting.append(one(.05))
  camera.send(SimpleNamespace(stdin=None), .15)               # the car's data have trouble enough
  assert len(sent) == 1 and not waiting
  camera.want(False)
  assert camera.sock is None


def test_a_link_that_takes_nothing_for_a_while_is_not_ended_by_them(monkeypatch):
  """what has begun has to be finished, and the session ends when it cannot be: so nothing begins that the pipe does not take at once"""
  monkeypatch.setattr(link.hud_navi, 'CHUNK', 8192)                           # a Mac's pipe takes 16 KB at once, the comma's 64
  out, into = os.pipe()
  if sys.platform == 'darwin':                                                # and tells only its reader what is in it
    ioctl = link.fcntl.ioctl
    monkeypatch.setattr(link.fcntl, 'ioctl', lambda pipe, *what: ioctl(out, *what))
  with open(out, 'rb', buffering=0) as end, open(into, 'wb', buffering=0) as pipe:
    pictures = [(bytes(65536), 1, n) for n in range(1, 4)]
    began = time.monotonic()
    link.put_messages(pipe, link.DRIVER, pictures, .1)                        # nobody reads: one fragment, and no error
    for kind in (link.MEDIA, link.ROAD):                                      # nor with what comes after them
      link.put_messages(pipe, kind, pictures, .1)
    assert time.monotonic() - began < .5
    header = link.SIZE.unpack(end.read(link.SIZE.size))[0]
    size = header & ~link.DRIVER
    assert header & link.DRIVER and len(end.read(size)) == size
    os.set_blocking(end.fileno(), False)
    assert end.read(1) is None
    link.put(pipe, b'the car', .1)                                            # and what follows is whole
    link.put_messages(pipe, link.DRIVER, pictures, .02)
    assert end.read(1 << 17) == b'the car'


@pytest.mark.parametrize('missing', ['active', 'connected', 'window'])
def test_nothing_is_asked_for_without_a_panel_that_looks(receiver, missing):
  for name in {'active', 'connected', 'window'} - {missing}:
    (receiver.folder / name).touch()
  said, handed = receiver.run((ASKS, 0), (b'one', link.DRIVER))
  assert b'6' not in said and not handed


def test_the_panels_window_is_what_the_comma_was_asked_with():
  import json
  assert H.ASKED in json.dumps({'window_view': True, 'params': {W.AREA_PARAM: '{"window_view":true}'}}, separators=(',', ':')).encode()
  assert H.ASKED not in json.dumps({'window_view': False, 'params': {W.AREA_PARAM: '{"window_view":true}'}}, separators=(',', ':')).encode()


# --- the pictures ----------------------------------------------------------------------------------------------------------------
@pytest.fixture(scope='module')
def recording():
  """20 pictures, a whole one every 10. Their left half is 60 + 4 n, their right one 160 - 4 n"""
  av = pytest.importorskip('av')
  try:
    encoder = av.CodecContext.create('libx265', 'w')
  except av.codec.codec.UnknownCodecError:
    pytest.skip('no HEVC encoder')
  encoder.width, encoder.height, encoder.pix_fmt, encoder.framerate = *SIZE, 'yuv420p', 20
  encoder.options = {'preset': 'ultrafast', 'tune': 'zerolatency',
                     'x265-params': 'keyint=10:min-keyint=10:scenecut=0:bframes=0:log-level=none:repeat-headers=1'}
  packets = []
  for n in range(20):
    y = np.full((760, 1344), 60 + 4 * n, np.uint8)
    y[:, 672:] = 160 - 4 * n
    frame = av.VideoFrame.from_ndarray(np.concatenate([y, np.full((380, 1344), 128, np.uint8)]), format='yuv420p')
    frame.pts = n
    packets += encoder.encode(frame)
  packets += encoder.encode(None)
  assert [packet.is_keyframe for packet in packets] == [n % 10 == 0 for n in range(20)]
  return [bytes(packet) for packet in packets]


def until(condition, seconds=5.):
  end = time.monotonic() + seconds
  while not condition() and time.monotonic() < end:
    time.sleep(.002)
  return condition()


@pytest.fixture
def panel(tmp_path, recording):
  address = f'/tmp/hud-window-{time.monotonic_ns()}'     # a Mac has no nameless ones, and tmp_path is too long for it
  video = H.WindowVideo(tmp_path / 'window', address)
  assert until((tmp_path / 'window').exists, 20.)        # the comma sends none before
  hud_protocol.clock.__init__()
  hud_protocol.clock.heard(time.monotonic() - 100.)      # the comma's clock shows 100 now
  forward = hud_navi.HostForwarder(address)
  forward.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
  began = time.monotonic()

  def picture(n, age=0., data=None):
    event = log.Event.new_message()
    encoded = event.init('driverEncodeData')
    encoded.data = recording[n] if data is None else data
    encoded.idx.len, encoded.idx.frameId, encoded.idx.encodeId = len(recording[n]), 500 + n, n
    encoded.idx.flags = 8 if n % 10 == 0 else 0
    encoded.idx.timestampEof = int((100 + time.monotonic() - began - age) * 1e9)
    for fragment in hud_navi.fragments(event.to_bytes(), 7, n + 1):
      forward.send(fragment)
      time.sleep(.0005)
  yield SimpleNamespace(video=video, picture=picture, wanted=tmp_path / 'window')
  video.close()
  forward.close()
  Path(address).unlink(missing_ok=True)
  hud_protocol.clock.__init__()


def luma(window):
  width, height = window.size
  return np.frombuffer(window.planes[0], np.uint8).reshape(height, width)


def test_the_window_is_there_as_soon_as_the_signal_is(panel):
  """All since the last whole picture is kept as it came: only then is it decoded, and the newest is there at once"""
  for n in range(6):
    panel.picture(n)
  time.sleep(.3)
  panel.video.look(None)
  assert panel.video.latest() is None                       # nobody looks: nothing is shown
  panel.picture(6)
  signal = time.monotonic()
  assert until(lambda: panel.video.look('left') or panel.video.latest() is not None)
  window = panel.video.latest()
  assert time.monotonic() - signal < 1. and window.side == 'left' and time.monotonic() - window.taken < 1.
  assert window.corners == [list(p) for p in W.DEFAULT_AREA[SIZE]['left']] or window.corners == W.DEFAULT_AREA[SIZE]['left']
  assert window.crop == W.crop(window.corners, SIZE) and window.whole == SIZE
  assert abs(luma(window).mean() - (160 - 4 * 6)) < 3       # the newest, of the picture's right half: the car's left window
  assert [len(plane) for plane in window.planes] == [window.size[0] * window.size[1] // part for part in (1, 4, 4)]
  panel.video.look('right')
  for n in (7, 8, 9):                                       # one that was already on its way may still be told as the left one
    panel.picture(n)
    if until(lambda: (w := panel.video.latest()) is not None and w.side == 'right', 1.):
      break
  window = panel.video.latest()
  assert window.side == 'right' and min(abs(luma(window).mean() - (60 + 4 * n)) for n in (7, 8, 9)) < 3
  panel.video.look(None)
  assert panel.video.latest() is None


@pytest.mark.parametrize('cost, between, waiting, whole', [(.015, 20, 5, False), (.015, 20, 13, False), (.015, 20, 15, True),    # a comma 4
                                                           (.04, 30, 3, False), (.04, 30, 10, True), (.06, 30, 2, True)])  # a comma 3X
def test_many_that_wait_are_left_out_when_the_next_whole_one_comes_first(cost, between, waiting, whole):
  """While they are decoded more come: with a comma 3X's pictures the window came one to two and a half seconds after the signal"""
  reader = H.WindowReader.__new__(H.WindowReader)
  reader.cost, reader.between, reader.kept = cost, between, [None] * waiting
  assert reader._whole_is_sooner() is whole
  catching_up = math.inf if cost >= H.EVERY else waiting * cost / (1 - cost / H.EVERY)
  assert whole is (catching_up > (between - waiting) * H.EVERY)


def test_a_slow_computer_waits_for_one_whole_picture_but_not_for_ever(recording):
  """What it costs is known only by doing it: two at a time and a guess that is too high kept it from ever beginning (Codex, 2026-12-28)"""
  reader, told = H.WindowReader.__new__(H.WindowReader), []
  reader.stream, reader.kept, reader.last, reader.codec, reader.done, reader.light = H.STREAM, None, None, None, 0, None
  reader.cost, reader.between, reader.wholes, reader.left_out = .048, 10, 0, None
  reader._tell = lambda side, area, picture, t, arrived: told.append(round(t * 100))
  for n in range(20):
    event = log.Event.new_message()
    encoded = event.init('driverEncodeData')
    encoded.data = recording[n]
    encoded.idx.len, encoded.idx.encodeId, encoded.idx.flags, encoded.idx.timestampEof = len(recording[n]), n, 8 if n % 10 == 0 else 0, n * 10_000_000
    reader._keep(7, n, event.to_bytes(), 0.)
    if n % 2:
      reader._show('left', None)
  assert told == [11, 13, 15, 17, 19]
  reader.cost, reader.wholes, reader.left_out, reader.kept, reader.last, reader.codec, told[:] = .048, 0, None, None, None, None, []
  for n in range(20):                                       # looked at for one moment in every whole picture's time, and never long enough
    event = log.Event.new_message()
    encoded = event.init('driverEncodeData')
    encoded.data = recording[n]
    encoded.idx.len, encoded.idx.encodeId, encoded.idx.flags, encoded.idx.timestampEof = len(recording[n]), n, 8 if n % 10 == 0 else 0, n * 10_000_000
    reader._keep(7, n, event.to_bytes(), 0.)
    if n % 2:
      reader._show('left' if n % 10 in (3, 5) else None, None)
  assert told == [13, 15]


def test_the_area_that_was_set_is_the_one_shown(panel):
  area = {'left': [[.55, .2], [.7, .2], [.7, .5], [.55, .5]]}
  panel.picture(0)
  assert until(lambda: panel.video.look('left', area) or panel.video.latest() is not None)
  window = panel.video.latest()
  assert [list(p) for p in window.corners] == area['left'] and window.crop == W.crop(area['left'], SIZE)


def test_after_a_lost_one_it_waits_for_the_next_whole_picture(panel):
  panel.picture(0)
  assert until(lambda: panel.video.look('left') or panel.video.latest() is not None)
  first = panel.video.latest()
  panel.picture(2)                                          # 1 is lost
  time.sleep(.2)
  assert panel.video.latest() is first and not panel.video.failed
  panel.picture(10)
  assert until(lambda: panel.video.latest() is not first)
  assert abs(luma(panel.video.latest()).mean() - (160 - 4 * 10)) < 3


def test_a_picture_that_was_held_up_is_not_shown(panel):
  panel.picture(0, age=hud_road.LATE + .3)
  end = time.monotonic() + .6
  while time.monotonic() < end:
    panel.video.look('left')
    time.sleep(.02)
  assert panel.video.latest() is None


def test_it_ends_with_the_panel(panel):
  process = panel.video.process
  panel.video.close()
  assert until(lambda: process.poll() is not None) and until(lambda: not panel.wanted.exists())
  assert not panel.video.failed


def test_a_program_that_dies_is_said_to_have(panel):
  os.kill(panel.video.process.pid, 9)
  assert until(lambda: panel.video.failed) and not panel.wanted.exists() and panel.video.latest() is None
