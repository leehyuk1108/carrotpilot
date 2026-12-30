import io
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / part) for part in ('tools/jetlink', 'tools/jetlink/jetson_v3', 'openpilot/selfdrive/carrot/cluster')]
import cluster_ffsd_ego
import cluster_link as link
import hud_marks
import hud_protocol
from openpilot.cereal import log


def until(condition, seconds=5.):
  end = time.monotonic() + seconds
  while not condition() and time.monotonic() < end:
    time.sleep(.005)
  return condition()


def message(count=4):
  return log.Event.new_message(logMonoTime=int(9e9), valid=True, roadMarks={'valid': True, 'timestampEof': int(8.9e9), 'laneCount': count}).to_bytes()


@pytest.fixture(autouse=True)
def clock(monkeypatch):
  monkeypatch.setattr(time, 'CLOCK_BOOTTIME', getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC), raising=False)  # not on a Mac


def write(run, raw, ago=0.):
  (run / 'marks').write_bytes(hud_protocol.HEADER.pack(time.monotonic() - ago) + raw)


def test_only_somebody_who_looks_has_it_done(monkeypatch, tmp_path):
  stamp = tmp_path / 'stamp'
  monkeypatch.setattr(hud_marks, 'LOOKED_AT', stamp)
  assert hud_marks.wanted(True, 3, True) and hud_marks.wanted(True, 5, True)
  assert not hud_marks.wanted(True, 4, True) and not hud_marks.wanted(False, 3, True) and not hud_marks.wanted(False, 5, True)
  assert not hud_marks.wanted(True, 3, False)                         # no panel there
  assert hud_marks.wanted(True, 1, False, 4) and not hud_marks.wanted(False, 3, True, 4)   # changing lanes by itself needs it
  assert not hud_marks.wanted(True, 1, False, 2)
  stamp.touch()
  assert hud_marks.wanted(True, 4, True) and hud_marks.wanted(True, 1, False) and not hud_marks.wanted(False, 4, True)
  os.utime(stamp, (time.time() - 10,) * 2)
  assert not hud_marks.wanted(True, 4, True)


def test_the_page_and_the_jetson_mean_the_same_file():
  from openpilot.selfdrive.carrot.server.features import viz_can
  assert Path(viz_can.MARKS_WANTED) == hud_marks.LOOKED_AT


@pytest.fixture
def program(tmp_path, monkeypatch):
  """Stands in for the program: takes pictures at once, and ends when its input is closed."""
  python = tmp_path / 'python'
  python.write_text(f'#!{sys.executable}\nimport pathlib, sys\nrun = pathlib.Path(sys.argv[-1])\n(run / "marks-ready").touch()\n'
                    f'open(run / "started", "a").write("x")\nsys.stdin.read()\n(run / "ended").touch()\n')
  python.chmod(0o755)
  monkeypatch.setattr(hud_marks, 'PYTHON', str(python))
  keepers = []

  def keeper():
    keepers.append(hud_marks.Keeper(tmp_path, str(python)))
    return keepers[-1]
  yield SimpleNamespace(run=tmp_path, keeper=keeper)
  for made in keepers:
    made.close()


def test_the_program_runs_as_long_as_it_is_asked_for(program):
  keeper = program.keeper()
  keeper.want(False)
  assert keeper.process is None and not keeper.ready and keeper.answer() == b''
  keeper.want(True)
  assert until(lambda: keeper.ready)
  write(program.run, message(3))
  assert keeper.answer() == message(3) and keeper.answer() == b''     # each only once
  write(program.run, message(2), ago=2.)
  assert keeper.answer() == b''                                       # too old
  write(program.run, bytes(hud_marks.MOST + 1))
  assert keeper.answer() == b''                                       # the comma would not take it, and hang up
  process = keeper.process
  keeper.want(False)
  assert not (program.run / 'marks').exists() and not (program.run / 'marks-ready').exists()
  assert until(lambda: process.poll() is not None)


def test_a_program_that_ends_by_itself_is_not_started_at_once(program, monkeypatch):
  keeper = program.keeper()
  keeper.want(True)
  assert until(lambda: keeper.ready)
  keeper.process.kill()
  keeper.process.wait()
  keeper.want(True)
  assert keeper.process is None and not keeper.ready
  keeper.want(True)
  assert keeper.process is None
  keeper.retry = 0.
  keeper.want(True)
  assert keeper.process is not None


def test_a_jetson_without_that_python_goes_on(tmp_path, capsys):
  keeper = hud_marks.Keeper(tmp_path, str(tmp_path / 'nothing'))
  keeper.want(True)
  assert keeper.process is None and 'Road marks' in capsys.readouterr().err


@pytest.mark.parametrize('connected, mode', [(True, b'4'), (False, b'5')])
def test_the_answer_brings_back_what_was_found(program, monkeypatch, connected, mode):
  run, sent, output = program.run, [], io.BytesIO()
  monkeypatch.setattr(link.signal, 'setitimer', lambda *_: None)      # this comma waits for the program
  monkeypatch.setattr(link, 'RUN', run)
  monkeypatch.setattr(link, 'PACKET', run / 'snapshot')
  monkeypatch.setattr(hud_marks.Keeper.__init__, '__defaults__', (run, hud_marks.PYTHON))
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', lambda address=link.hud_navi.ADDRESS, patience=0.: SimpleNamespace(
    send=lambda data: sent.append((address, data)), close=lambda: None))
  for name in ('active', *(['connected'] if connected else [])):
    (run / name).touch()
  car = b'{"road_marks":true}'

  class Source(io.BytesIO):
    turn = 0

    def read(self, size):
      if size == link.SIZE.size:
        self.turn += 1
        if self.turn == 2:
          assert until(lambda: (run / 'marks-ready').exists())
        if self.turn == 3:
          write(run, message())
        if self.turn == 5:
          assert until(lambda: len(sent) >= 2)
      return super().read(size)
  frame = link.SIZE.pack(len(car)) + car
  source = Source(frame * 3 + link.SIZE.pack(link.ROAD | 5) + b'roads' + link.SIZE.pack(18) + b'{"road_marks":fal}')
  link.receive(source, output, True)
  plain = b'2' if connected else b'1'
  said = message()
  assert output.getvalue() in [first + mode + link.SIZE.pack(0) + mode + link.SIZE.pack(len(said)) + said + plain
                               for first in (plain, mode + link.SIZE.pack(0))]
  assert sorted(sent) == sorted([(link.hud_road.ADDRESS, b'roads'), (hud_marks.ADDRESS, b'roads')])
  assert (run / 'started').read_text() == 'x'


def test_without_its_socket_the_rest_goes_on(program, monkeypatch, capsys):
  monkeypatch.setattr(link, 'RUN', program.run)
  monkeypatch.setattr(link, 'PACKET', program.run / 'snapshot')
  monkeypatch.setattr(hud_marks.Keeper.__init__, '__defaults__', (program.run, hud_marks.PYTHON))
  for name in ('active', 'connected'):
    (program.run / name).touch()

  def forwarder(address=link.hud_navi.ADDRESS, patience=0.):
    if address == hud_marks.ADDRESS:
      raise OSError('no socket')
    return SimpleNamespace(send=lambda data: None, close=lambda: None)
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', forwarder)
  car, output = b'{"road_marks":true}', io.BytesIO()
  link.receive(io.BytesIO((link.SIZE.pack(len(car)) + car) * 3), output, True)
  assert output.getvalue() == b'222' and capsys.readouterr().err.count('no socket') == 1


@pytest.mark.parametrize('raw', [
  b'12345678', message()[:40], log.Event.new_message(carState={}).to_bytes(), log.Event.new_message(valid=False, roadMarks={}).to_bytes()])
def test_the_panel_gets_all_else_when_a_message_is_broken(monkeypatch, tmp_path, capsys, raw):
  import hud
  monkeypatch.setattr(hud.hud_marks, 'RUN', tmp_path)
  monkeypatch.setattr(hud, 'clock', SimpleNamespace(shift=1.))
  sm = hud.RemoteSubMaster(['carState', 'roadMarks'])
  monkeypatch.setattr(sm, '_car', lambda: sm.alive.update(carState=True))
  write(tmp_path, raw)
  sm.update()
  assert sm.alive == {'carState': True, 'roadMarks': False} and not sm.valid['roadMarks'] and not sm.updated['roadMarks']
  time.sleep(.002)
  write(tmp_path, raw)
  sm.update()
  assert capsys.readouterr().err.count('roadMarks: ') == 1
  sm.update()                                                          # the same file once more
  assert not sm.alive['roadMarks'] and not sm.valid['roadMarks']
  write(tmp_path, message(3))
  sm.update()
  assert sm.alive['roadMarks'] and sm.valid['roadMarks'] and sm.updated['roadMarks'] and sm['roadMarks'].laneCount == 3


def test_one_broken_service_does_not_stop_the_others(monkeypatch, capsys):
  import base64
  import hud
  good = base64.b64encode(log.Event.new_message(carState={'vEgo': 7.}).to_bytes()).decode()
  value = {'sent': 1., 'valid': {'carState': True, 'modelV2': True}, 'alive': {'carState': True, 'modelV2': True}, 'received': {},
           'mono': {'carState': 5, 'modelV2': 5}, 'events': {'modelV2': base64.b64encode(b'12345678').decode(), 'carState': good}}
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (time.monotonic(), value))
  monkeypatch.setattr(hud, 'clock', SimpleNamespace(shift=0., heard=lambda shift: None))
  sm = hud.RemoteSubMaster(['modelV2', 'carState'])
  for _ in range(3):
    sm.update()
  assert sm['carState'].vEgo == 7. and sm.valid['carState'] and not sm.valid['modelV2'] and not sm.alive['modelV2']
  assert capsys.readouterr().err.count('modelV2') == 1


def test_a_finder_that_does_not_end_holds_nothing_up(program, capsys):
  keeper = program.keeper()
  ending = SimpleNamespace(stdin=io.BytesIO(), kill=lambda: None, poll=lambda: None)
  keeper.process = ending
  (program.run / 'marks').mkdir()                                      # nor a file that cannot be removed
  began = time.monotonic()
  keeper.want(False)
  assert time.monotonic() - began < .2 and keeper.process is None and 'Road marks' in capsys.readouterr().err
  keeper.want(True)
  assert keeper.process is None                                        # not a second one beside it
  ending.poll = lambda: -9
  keeper.want(True)
  assert keeper.process is not None


def test_a_comma_of_before_is_answered_as_before(program, monkeypatch):
  monkeypatch.setattr(link, 'RUN', program.run)
  monkeypatch.setattr(link, 'PACKET', program.run / 'snapshot')
  for name in ('active', 'connected', 'marks-ready'):
    (program.run / name).touch()
  output = io.BytesIO()
  car = b'{"saved":""}'
  link.receive(io.BytesIO(link.SIZE.pack(len(car)) + car), output, True)
  assert output.getvalue() == b'2' and not (program.run / 'started').exists()


def jetson(said):
  """A process whose answers come in small pieces."""
  import threading
  ours, theirs = os.pipe()
  taken, given = os.pipe()

  def give():
    for n in range(0, len(said), 7):
      os.write(theirs, said[n:n + 7])
      time.sleep(.001)
    os.close(theirs)
  threading.Thread(target=give, daemon=True).start()
  return SimpleNamespace(stdin=os.fdopen(given, 'wb', 0), stdout=os.fdopen(ours, 'rb', 0), other=os.fdopen(taken, 'rb', 0))


def test_a_long_answer_is_taken_whole():
  said = message()
  proc = jetson(b'2' + b'4' + link.SIZE.pack(len(said)) + said + b'5' + link.SIZE.pack(0) + b'1')
  assert [link.send_frame(proc, b'x') for _ in range(4)] == [b'2', b'4' + said, b'5', b'1']
  with pytest.raises(ConnectionError):
    link.send_frame(proc, b'x')
  with pytest.raises(ValueError):
    link.send_frame(jetson(b'4' + link.SIZE.pack(1 << 30)), b'x')
  with pytest.raises(ConnectionError):
    link.send_frame(jetson(b'4' + link.SIZE.pack(50) + b'half'), b'x')


@pytest.mark.parametrize('mode, roads', [(2, False), (3, True), (4, True), (5, True)])
def test_the_pictures_are_sent_and_what_comes_back_is_published(monkeypatch, mode, roads):
  said, on, published = [], iter([True] * 3 + [False] * 2), []
  answers = iter([b'2', b'4' + message(), b'5'])
  connected = []
  params = SimpleNamespace(get_int=lambda key: mode if key == 'ClusterHudDisplayMode' else 0, get_bool=lambda key: False,
                           put_bool=lambda key, value: connected.append(value))
  monkeypatch.setattr(link.subprocess, 'Popen', lambda *a, **k: SimpleNamespace(terminate=lambda: None, wait=lambda timeout: None, stdin='pipe'))
  monkeypatch.setattr(link, 'enabled', lambda params: next(on))
  monkeypatch.setattr(link, 'Vehicle', lambda: SimpleNamespace(packet=lambda: b'x', close=lambda: None))
  monkeypatch.setattr(link, 'send_frame', lambda proc, data, limit=0: next(answers))
  monkeypatch.setattr(link, 'say_off', lambda proc, vehicle: None)
  monkeypatch.setattr(link, 'publish_marks', published.append)
  monkeypatch.setattr(link, 'Road', lambda: SimpleNamespace(want=lambda *what: said.append(what) if what not in said else None,
    ready=lambda wait, way: [b'picture'], send=lambda pipe, ready: said.append(ready[0]), close=lambda: said.append('close')))
  answers = iter([b'2', b'2', b'4' + message(), b'5'])
  on = iter([True] * 3 + [False] * 2)
  link.session([], params)
  assert said == [(True, roads), b'picture', b'picture', 'close'] and published == [b'', message(), b''] and connected == [True, False]


def test_what_comes_back_is_published_as_if_found_here(monkeypatch, capsys):
  sent, made = [], []
  monkeypatch.setattr(link, 'print', print, raising=False)
  from openpilot.cereal import messaging
  monkeypatch.setattr(messaging, 'PubMaster', lambda names: made.append(names) or SimpleNamespace(send=lambda name, raw: sent.append((name, raw))))
  publish = link.Marks()
  publish(b'')
  publish(b'nonsense')
  publish(b'nonsense')
  publish(log.Event.new_message(carState={}).to_bytes())
  assert not made and capsys.readouterr().out.count('Road marks') == 2
  publish(message())
  publish(message(2))
  assert made == [['roadMarks']] and sent == [('roadMarks', message()), ('roadMarks', message(2))]


def test_the_panel_reads_them_as_a_message_of_the_car(monkeypatch, tmp_path):
  import hud
  monkeypatch.setattr(hud_marks, 'RUN', tmp_path)
  hud_protocol.clock.__init__()
  now = time.monotonic()
  packet = {'sent': now - 100., 'events': {}, 'mono': {}, 'received': {}, 'valid': {'carState': True}, 'alive': {'carState': True}}
  snapshot = [(now, packet)]
  monkeypatch.setattr(hud, 'read_snapshot', lambda: snapshot[0])
  sm = hud.RemoteSubMaster(['carState', 'roadMarks'])
  sm.update()
  assert not sm.alive['roadMarks'] and not sm.updated['roadMarks']
  write(tmp_path, message())
  sm.update()                                                         # the car's data are the same as before
  assert sm.alive['roadMarks'] and sm.valid['roadMarks'] and sm.updated['roadMarks'] and sm['roadMarks'].laneCount == 4
  assert sm.generations['roadMarks'] == int(9e9) and sm.logMonoTime['roadMarks'] == pytest.approx(109e9, abs=1e6)
  assert sm.recv_time['roadMarks'] == pytest.approx(time.monotonic(), abs=.2)
  sm.update()
  assert sm.alive['roadMarks'] and not sm.updated['roadMarks']
  write(tmp_path, message(2), ago=1.)
  sm.update()
  assert not sm.alive['roadMarks'] and sm['roadMarks'].laneCount == 4
  write(tmp_path, message(2))
  snapshot[0] = None                                                  # nothing from the comma any more
  sm.update()
  assert not sm.alive['roadMarks']
  hud_protocol.clock.__init__()


def test_the_jetson_gets_what_the_program_needs():
  from tools.jetlink.build_host_bundle import PATHS  # noqa: TID251 - top-level JetLink tools
  assert 'openpilot/selfdrive/carrot/road_marks' in PATHS
  for mesh in cluster_ffsd_ego.MESHES.values():
    car = cluster_ffsd_ego.read(mesh)                                 # with its pictures: without them it is drawn as clay
    assert car.skin and car.glow and all(path.is_file() and str(path.relative_to(ROOT)) in PATHS for path in (mesh, car.skin, car.glow))
  assert set(hud_marks.SERVICES) <= set(hud_protocol.SERVICES) and 'roadMarks' not in hud_protocol.SERVICES
  assert link.REMOTE.endswith('/cluster_link.py video')               # a Jetson's nap.py of before knows only this one
  assert hud_marks.PYTHON in (ROOT / 'tools/jetlink/jetson_v3/hl-cluster.service').read_text()
