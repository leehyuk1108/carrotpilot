"""The program that looks through our windows, and what hud_marks.py and the link have to do with it."""
from io import BytesIO
import json
import os
from pathlib import Path
import shutil
import socket
import sys
import tempfile
import time
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / part) for part in ('', 'tools/jetlink', 'tools/jetlink/jetson_v3', 'openpilot/selfdrive/carrot/cluster')]
import cluster_link as link
import hud_sides as S
from openpilot import cereal
from openpilot.cereal import log
from openpilot.selfdrive.carrot.road_marks import windows as W

SIZE = 1344, 760


def picture(t, taken=None, size=SIZE):
  stride = size[0] + 64
  planes = tuple(np.zeros(n, np.uint8) + 100 for n in (stride * size[1], stride // 2 * size[1] // 2, stride // 2 * size[1] // 2))
  return SimpleNamespace(t=t, size=size, planes=planes, strides=(stride, stride // 2, stride // 2), taken=time.monotonic() if taken is None else taken)


def test_a_picture_is_looked_at_only_when_it_is_known_how_fast_we_are(tmp_path, monkeypatch):
  watch, steps = S.Watch(S.Glass(tmp_path / 'windows.json')), []
  assert watch.picture(picture(1.)) == (False, False)
  monkeypatch.setattr(W.Windows, 'step', lambda self, y, u, v, speed, dt, turn: steps.append((speed, round(dt, 3), turn)) or (True, False))
  watch.car = 20., .1, .02, 1.3, 0., time.monotonic()
  assert watch.picture(picture(1.)) == (True, False)
  assert watch.picture(picture(1.05)) == (True, False)
  assert watch.picture(picture(1.05)) is None                 # the same one again
  forgot = []
  monkeypatch.setattr(W.Windows, 'forget', lambda self, gone=None: forgot.append(gone))
  assert watch.picture(picture(1.3)) and forgot == [pytest.approx(.25)]        # some were lost
  assert steps == [(20., .05, .1)] * 3
  watch.car = 20., .1, .02, 1.3, 0., time.monotonic() - 1
  assert watch.picture(picture(1.35)) == (False, False)       # and it is not known any more
  assert forgot[1:] == [None]                                 # and nobody is beside us then
  for speed in (float('nan'), -2., -0.):                           # when we go back the road streams the other way, as a car would
    watch.car = speed, .1, .02, 1.3, 0., time.monotonic()
    assert watch.picture(picture(1.4)) == (False, False)      # and what was told before does not stay
  with pytest.raises(ValueError):
    watch.car = 20., .1, .02, 1.3, 0., time.monotonic()
    watch.picture(picture(1.45, size=(640, 480)))


def test_what_was_learned_is_there_on_the_next_drive_and_a_broken_file_is_none(tmp_path):
  path = tmp_path / 'windows.json'
  watch = S.Watch(S.Glass(path))
  watch.car = 20., 0., 0., 1.3, 0., time.monotonic()
  watch.picture(picture(1.))
  watch.windows.sides[0].moved[2, 3:9], watch.windows.sides[0].looked[2, 3:9] = 1600., 4000.
  watch.windows.sides[1].still[1, 1] = .9
  watch.save()
  left, right = S.Glass(path).of(SIZE)
  assert left[1].max() == S.SURE and left[0].max() == 400. and (left[0] > 0).sum() == 6 and right[2, 1, 1] == pytest.approx(.9)
  assert W.Window(learned=left).glass[2, 3:9].all()
  assert S.Glass(path).of((1928, 1208)) == (None, None)       # another camera, another window
  kept = json.loads(path.read_text())
  kept['1344x760'] = [side[:3] for side in kept['1344x760']]  # of before it was learned how fast the ground streams by
  path.write_text(json.dumps(kept))
  again = S.Glass(path).of(SIZE)[0]
  assert (again[:3] == left[:3]).all() and (again[3] == W.GROUND[0]).all()
  for broken in ('', '[]', '{"1344x760": 3}', '{"1344x760": [[NaN]]}'):
    path.write_text(broken)
    assert S.Glass(path).of(SIZE) == (None, None)


def test_when_the_camera_is_turned_the_glass_stays_known(tmp_path):
  watch = S.Watch(S.Glass(tmp_path / 'windows.json'))
  watch.car = 20., 0., 0., 1.3, 0., time.monotonic()
  watch.picture(picture(1.))
  first = watch.windows
  first.sides[0].moved[2, 3:9] = 50.
  watch.car = 20., 0., .001, 1.3, 0., time.monotonic()
  watch.picture(picture(1.05))
  assert watch.windows is first
  watch.car = 20., 0., .02, 1.3, 0., time.monotonic()
  watch.picture(picture(1.1))
  assert watch.windows is not first and watch.windows.sides[0].moved[2, 3] == 50.


def until(condition, seconds=20.):
  end = time.monotonic() + seconds
  while not condition() and time.monotonic() < end:
    time.sleep(.02)
  return condition()


def test_the_program_runs_answers_and_ends_with_the_one_that_has_started_it(tmp_path, monkeypatch):
  """with a real recording's messages, one after another as the comma sends them"""
  av = pytest.importorskip('av')
  import hud_navi
  short = tempfile.mkdtemp(dir='/tmp')
  address = f'{short}/a' if sys.platform == 'darwin' else S.ADDRESS + str(os.getpid())
  program = tmp_path / 'program.py'                          # (a Mac has no such addresses, and /var/lib is not ours)
  program.write_text((ROOT / 'tools/jetlink/hud_sides.py').read_text().replace("ADDRESS = '\\0carrot-jetlink-sides'", f'ADDRESS = {address!r}')
                     .replace("'/var/lib/hl-cluster/windows.json'", repr(str(tmp_path / 'windows.json')))
                     .replace('Path(__file__).resolve().parents[2]', f'Path({str(ROOT)!r})'))
  monkeypatch.setattr(S, '__file__', str(program))
  codec, packets = av.CodecContext.create('libx265', 'w'), []
  codec.width, codec.height, codec.pix_fmt, codec.framerate = *SIZE, 'yuv420p', 20
  codec.options = {'preset': 'ultrafast', 'tune': 'zerolatency', 'x265-params': 'keyint=20:scenecut=0:bframes=0:log-level=none:repeat-headers=1'}
  for n in range(6):
    frame = av.VideoFrame.from_ndarray(np.full((SIZE[1] * 3 // 2, SIZE[0]), 90 + n, np.uint8), format='yuv420p')
    frame.pts = n
    packets += codec.encode(frame)
  packets += codec.encode(None)
  sides = S.Sides(tmp_path)
  try:
    def ready():
      sides.car(20., 0., 0., 1.3, 0.)
      return sides.ready or sides.process is None
    assert until(ready) and sides.ready
    assert sides.found() is None
    forward = hud_navi.HostForwarder(address, patience=1.)
    forward.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
    times = []
    for n, packet in enumerate(packets):
      sides.car(20., 0., 0., 1.3, 0.)
      event = log.Event.new_message()
      road, data = event.init(S.STREAM), bytes(packet)
      now = time.monotonic_ns()
      times.append(now * 1e-9)
      road.idx.encodeId, road.idx.frameId, road.idx.timestampEof, road.idx.len, road.idx.flags = n, n, now, len(data), 8 if packet.is_keyframe else 0
      road.data = data
      for fragment in hud_navi.fragments(event.to_bytes(), 1, n + 1):
        forward.send(fragment)
      time.sleep(.05)
    assert until(lambda: sides.found() is not None, 5)
    assert min(abs(sides.found()[0] - t) for t in times) < 1e-6 and sides.found()[1:] == (False, False)
    forward.close()
    process = sides.process
    sides.close()
    assert not sides.ready and sides.found() is None
    assert process.wait(5) == 0 and not (tmp_path / 'sides').exists()
    assert S.Glass(tmp_path / 'windows.json').of(SIZE)[0] is not None and not (tmp_path / 'sides-ready').exists()
  finally:
    for process in [sides.process, *sides.ending]:
      if process is not None:
        process.kill()
        process.wait()
    shutil.rmtree(short)


def test_nothing_of_one_that_was_killed_counts(tmp_path):
  def left():
    (tmp_path / 'sides').write_bytes(S.TOLD.pack(100., 1, 0))
  left()
  (tmp_path / 'sides-ready').touch()
  sides = S.Sides(tmp_path)
  assert not list(tmp_path.iterdir())
  left()                                                      # the one before was slower to end
  sides.process = SimpleNamespace()
  assert sides.found() is None                                # until the new one takes pictures
  (tmp_path / 'sides-ready').touch()
  assert sides.found() == (100., True, False)


def test_one_that_fails_is_left_alone_for_a_while(tmp_path, monkeypatch, capfd):
  monkeypatch.setattr(S, '__file__', str(tmp_path / 'none.py'))
  sides = S.Sides(tmp_path)
  sides.car(1., 0., 0., 1.3, 0.)
  first = sides.process
  first.wait()
  sides.car(1., 0., 0., 1.3, 0.)
  assert sides.process is None and sides.retry > time.monotonic() + S.AGAIN / 2 and sides.wait == 2 * S.AGAIN
  sides.car(1., 0., 0., 1.3, 0.)
  assert sides.process is None and 'ended with' in capfd.readouterr().err


def test_one_that_does_not_listen_is_ended(tmp_path, monkeypatch):
  program = tmp_path / 'hangs.py'
  program.write_text('import time\ntime.sleep(60)\n')
  monkeypatch.setattr(S, '__file__', str(program))
  sides = S.Sides(tmp_path)
  for _ in range(5000):
    sides.car(1., 0., 0., 1.3, 0.)
    if sides.process is None:
      break
  assert sides.process is None and until(lambda: sides.ending[0].poll() is not None, 5)


def answer(driver):
  return log.Event.new_message(valid=True, roadMarks=dict(valid=True, driverCamera=driver)).to_bytes()


def test_the_comma_sends_the_driver_camera_only_while_the_jetson_asks(monkeypatch):
  marks = link.Marks()
  marks.pub = SimpleNamespace(send=lambda *_: None)
  monkeypatch.setitem(sys.modules, 'openpilot.cereal.messaging', SimpleNamespace())  # it is built on the comma only
  monkeypatch.setattr(cereal, 'messaging', SimpleNamespace(), raising=False)
  assert not marks(b'') and not marks(answer(False))          # one of before never asks
  assert marks(answer(True)) and marks(b'')
  marks.asked -= 1.
  assert not marks(b'')


def test_the_driver_cameras_pictures_go_after_all_else_with_a_number_of_their_own(monkeypatch):
  def one(age):
    event = log.Event.new_message()
    event.init(S.STREAM).idx.timestampEof = time.monotonic_ns() - int(age * 1e9)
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
  assert asked == [S.STREAM]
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


def test_the_receiver_hands_them_to_the_program_while_the_marks_are_looked_for(monkeypatch, tmp_path):
  handed, closed = [], []

  class Forwarder:
    def __init__(self, address=None):
      self.address = address

    def send(self, data):
      handed.append((self.address, data))

    def close(self):
      closed.append(self.address)
  (tmp_path / 'sides-ready').touch()
  monkeypatch.setattr(link, 'RUN', tmp_path)
  monkeypatch.setattr(link, 'PACKET', tmp_path / 'snapshot')
  monkeypatch.setattr(link, 'road_forwarder', lambda video, address=link.hud_road.ADDRESS: Forwarder(address))
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', Forwarder)
  monkeypatch.setattr(link.time, 'CLOCK_BOOTTIME', getattr(link.time, 'CLOCK_BOOTTIME', link.time.CLOCK_MONOTONIC), raising=False)

  class Keeper:
    process, ready = None, False

    def __init__(self, run):
      pass

    def want(self, asked):
      self.process = object() if asked else None

    def close(self):
      pass
  monkeypatch.setattr(link.hud_marks, 'Keeper', Keeper)

  def packet(data, kind=0):
    return link.SIZE.pack(kind | len(data)) + data
  asks, not_any_more = b'{"road_marks":true}', b'{"road_marks":false}'
  output = BytesIO()
  link.receive(BytesIO(packet(b'early', link.DRIVER) + packet(asks) + packet(b'one', link.DRIVER) + packet(b'road', link.ROAD) +
                       packet(not_any_more) + packet(b'late', link.DRIVER)), output, True)
  assert [data for address, data in handed if address == S.ADDRESS] == [b'one']
  assert (link.hud_marks.ADDRESS, b'road') in handed and (link.hud_marks.ADDRESS, b'one') not in handed
  assert closed.count(S.ADDRESS) == 1 and output.getvalue() == b'00'


def test_the_message_says_who_is_beside_us():
  import hud_marks
  finder = hud_marks.Finder.__new__(hud_marks.Finder)
  finder.stood, finder.wheels, finder.angles, finder.height = time.monotonic(), [(1., -3.)], (0., .02, 0.), 1.3
  finder.way, finder.marks = [(1., 3., .1), (1.05, 3., .2)], SimpleNamespace(turn=.3)
  assert finder.drives() == (-3., .2, .02, 1.3)               # and which way, and how fast we turn
  finder.way = []
  assert finder.drives() == (-3., .3, .02, 1.3)
  finder.angles = None
  assert finder.drives() is None
