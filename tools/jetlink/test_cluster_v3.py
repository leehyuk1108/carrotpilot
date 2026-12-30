import base64
from io import BytesIO
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / 'jetson_v3'))
import cluster_link as link


class Settings:
  def __init__(self, host=1, active=1, layout=3):
    self.settings = {'ClusterHudOutput': host, 'ClusterHud': active, 'ClusterHudDisplayMode': layout}

  def get_int(self, key):
    return self.settings[key]


def test_exclusive_owner():
  assert link.enabled(Settings())
  for kwargs in ({'host': 0}, {'host': 2}, {'active': 0}, {'layout': 0}):
    assert not link.enabled(Settings(**kwargs))


def test_web_display_settings_are_forwarded():
  menu = json.loads((HERE.parents[1] / 'openpilot/selfdrive/carrot_settings.json').read_text())['menu']
  groups = [g for cat in menu for g in cat.get('groups', []) if g['id'] == 'DISP_HUD']
  assert groups
  keys = {key for section in groups[0]['groups'] for key in section['params']}
  keys.remove('ShowCameraWithCluster')  # what the comma's own screen shows meanwhile
  assert keys <= set(link.Vehicle.keys)
  assert 'peripheralState' in link.hud.SERVICES


@pytest.mark.parametrize('bad', [link.SIZE.pack(5) + b'bad', link.SIZE.pack(link.hud.MAX_HUD_BYTES + 1)])
def test_reject_invalid_telemetry(monkeypatch, tmp_path, bad):
  monkeypatch.setattr(link, 'RUN', tmp_path)
  monkeypatch.setattr(link, 'PACKET', tmp_path / 'snapshot')
  with pytest.raises(ValueError):
    link.receive(BytesIO(bad), BytesIO())
  assert not link.PACKET.exists()


@pytest.mark.parametrize('status', [0, 1, 2])
def test_handshake_does_not_report_an_unplugged_panel(monkeypatch, tmp_path, status):
  monkeypatch.setattr(link, 'RUN', tmp_path)
  monkeypatch.setattr(link, 'PACKET', tmp_path / 'snapshot')
  if status:
    (tmp_path / 'active').touch()
  if status == 2:
    (tmp_path / 'connected').touch()
  output = BytesIO()
  link.receive(BytesIO(link.SIZE.pack(0)), output)
  assert output.getvalue() == str(status).encode()
  assert not link.PACKET.exists()


@pytest.mark.parametrize('video, wanted, answer', [(True, True, b'3'), (True, False, b'2'), (False, True, b'2')])
def test_the_road_pictures_are_asked_for_only_while_they_are_shown(monkeypatch, tmp_path, video, wanted, answer):
  """And only of a comma that can send them. They go to the panel program, apart from the navigation app's pictures."""
  import time
  from types import SimpleNamespace
  sent = []

  class Source(BytesIO):
    def read(self, size):
      end = time.monotonic() + 5
      while not (data := super().read(size)) and len(sent) < 2 and time.monotonic() < end:
        time.sleep(.001)                      # what is not passed on yet when the link ends is left out
      return data
  monkeypatch.setattr(link, 'RUN', tmp_path)
  monkeypatch.setattr(link, 'PACKET', tmp_path / 'snapshot')
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', lambda address=link.hud_navi.ADDRESS, patience=0.: SimpleNamespace(
    send=lambda data: sent.append((address, data)), close=lambda: None))
  for name in ('active', 'connected', *(['road'] if wanted else [])):
    (tmp_path / name).touch()
  output = BytesIO()
  link.receive(Source(link.SIZE.pack(link.ROAD | 4) + b'road' + link.SIZE.pack(link.MEDIA | 4) + b'navi' + link.SIZE.pack(0)), output, video)
  assert output.getvalue() == answer
  assert sorted(sent) == sorted([(link.hud_road.ADDRESS, b'road'), (link.hud_navi.ADDRESS, b'navi')])


class Behind:
  """A reader's socket that takes nothing until it may."""
  def __init__(self, *_, **__):
    import threading
    self.go, self.got, self.closed = threading.Event(), [], False

  def send(self, packet):
    self.go.wait(5)
    self.got.append(packet)

  def close(self):
    self.closed = True


def test_a_reader_that_is_behind_loses_nothing_and_holds_nothing_up(monkeypatch):
  import time
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', Behind)
  forward = link.RoadForwarder()
  behind = forward.forward
  began = time.monotonic()
  for n in range(forward.PACKETS):
    forward.send(n)
  assert time.monotonic() - began < .5 and not behind.got
  behind.go.set()
  while len(behind.got) < forward.PACKETS and time.monotonic() - began < 3:
    time.sleep(.01)
  assert behind.got == list(range(forward.PACKETS))
  forward.close()
  assert behind.closed and not forward.thread.is_alive()


def test_a_reader_that_takes_nothing_at_all_does_not_hold_the_end_up(monkeypatch):
  import time
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', Behind)
  forward = link.RoadForwarder()
  behind = forward.forward
  for n in range(forward.PACKETS + 50):       # what is too much is left out
    forward.send(n)
  began = time.monotonic()
  forward.close()
  assert time.monotonic() - began < .5 and behind.closed
  behind.go.set()
  forward.thread.join(2)
  assert not forward.thread.is_alive() and len(behind.got) <= 1


@pytest.mark.parametrize('video', [True, False])
def test_the_car_data_need_no_thread(monkeypatch, tmp_path, capsys, video):
  """If the Jetson can make none, the pictures go on as before."""
  from types import SimpleNamespace
  made = []

  def start(thread):
    raise RuntimeError("can't start new thread")
  monkeypatch.setattr(link, 'RUN', tmp_path)
  monkeypatch.setattr(link, 'PACKET', tmp_path / 'snapshot')
  monkeypatch.setattr(link.threading.Thread, 'start', start)
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', lambda address=link.hud_navi.ADDRESS, patience=0.: made.append((address, patience)) or
                      SimpleNamespace(send=lambda data: None, close=lambda: made.append('closed')))
  for name in ('active', 'connected'):
    (tmp_path / name).touch()
  output = BytesIO()
  link.receive(BytesIO(link.SIZE.pack(link.ROAD | 4) + b'road' + link.SIZE.pack(0)), output, video)
  assert output.getvalue() == b'2'
  road = link.hud_road.ADDRESS
  assert made == [(link.hud_navi.ADDRESS, 0.), *([(road, 1.5), 'closed'] if video else []), (road, .02), 'closed', 'closed']
  assert ('new thread' in capsys.readouterr().err) == video


def test_the_road_is_sent_as_long_as_the_jetson_asks_for_it(monkeypatch):
  from types import SimpleNamespace
  said, answers, on, mode = [], iter([b'2', b'2', b'3', b'3', b'2', b'3', b'3']), iter([True] * 6 + [False] * 2), iter([4, 4, 4, 2])
  proc = SimpleNamespace(terminate=lambda: None, wait=lambda timeout: None, stdin='pipe')
  params = SimpleNamespace(get_int=lambda key: next(mode) if key == 'ClusterHudDisplayMode' else 0, get_bool=lambda key: False, put_bool=lambda *a: None)
  monkeypatch.setattr(link.subprocess, 'Popen', lambda *a, **k: proc)
  monkeypatch.setattr(link, 'enabled', lambda params: next(on))
  monkeypatch.setattr(link, 'Vehicle', lambda: SimpleNamespace(packet=lambda: b'x', close=lambda: None))
  monkeypatch.setattr(link, 'send_frame', lambda proc, data, limit=0: next(answers))
  monkeypatch.setattr(link, 'say_off', lambda proc, vehicle: None)
  monkeypatch.setattr(link, 'Road', lambda: said.append('open') or SimpleNamespace(want=lambda *what: None,
    ready=lambda wait, way: [b'picture'], send=lambda pipe, ready: said.append((pipe, *ready)), close=lambda: said.append('close')))
  link.session([], params)
  sent = 'pipe', b'picture'
  assert said == ['open', sent, sent, 'close', 'open', sent, 'close']   # the last time another mode has been chosen


def test_the_roads_around_go_without_the_pictures_when_only_they_are_shown(monkeypatch):
  from types import SimpleNamespace
  said, waiting = [], [b'Here', b'Way ']
  taken = SimpleNamespace(take=lambda: waiting.pop(0) if waiting else None, close=lambda: said.append('close'))
  monkeypatch.setattr(link.hud_map, 'MapSource', lambda: said.append('open') or taken)
  monkeypatch.setattr(link, 'put_messages', lambda pipe, kind, messages, patience: said.extend(raw for raw, _, _ in messages))
  road, proc = link.RoadLink(), SimpleNamespace(stdin='pipe')
  for _ in range(4):
    road.want(False, True)
    assert not road.pump(proc, .01)                # it has not waited: session() has to
  assert road.road.sock is None and said == ['open', b'Here', b'Way ']
  road.want(False, False)                          # one answer without them while the panel changes over
  road.want(False, True)
  assert said[3:] == []
  road.want(False, False)
  road.roads_at -= link.ROADS_KEPT
  road.want(False, False)
  assert road.road is None and said[3:] == ['close']


def test_the_map_goes_on_while_the_pictures_come_and_go_and_they_while_it_does(monkeypatch):
  from types import ModuleType, SimpleNamespace
  said, sockets = [], []
  messaging = ModuleType('openpilot.cereal.messaging')
  messaging.Poller = lambda: SimpleNamespace(poll=lambda ms: [])
  messaging.sub_sock = lambda name, poller, conflate: sockets.append(name) or object()
  import openpilot.cereal
  monkeypatch.setitem(sys.modules, messaging.__name__, messaging)
  monkeypatch.setattr(openpilot.cereal, 'messaging', messaging, raising=False)
  monkeypatch.setattr(link.hud_map, 'MapSource', lambda: said.append('open') or SimpleNamespace(take=lambda: None, close=lambda: said.append('close')))
  road = link.RoadLink()
  road.want(True, True)
  stream, sock = road.road.epoch, road.road.sock
  road.want(False, True)                           # over to mode 5 before anything is looked for in the pictures
  assert road.road.sock is None and said == ['open']
  road.want(True, True)
  sock = road.road.sock
  road.want(True, False)
  road.roads_at -= link.ROADS_KEPT
  road.want(True, False)
  road.want(True, True)
  assert road.road.epoch == stream and road.road.sock is sock and len(sockets) == 2 and said == ['open', 'close', 'open']
  road.want(False, False)
  road.roads_at -= link.ROADS_KEPT
  road.want(False, False)
  assert road.road is None and said[3:] == ['close']


@pytest.mark.parametrize('answer, mode, asked', [
  (b'2', 5, []), (b'3', 5, [(False, True)]), (b'4\0\0\0\0', 5, [(True, True)]), (b'3', 4, [(True, True)]), (b'3', 2, []), (b'4\0\0\0\0', 2, [(True, False)]),
  (b'3', 3, [(False, True)]), (b'4\0\0\0\0', 3, [(True, True)])])                    # 3 is shown as 5
def test_what_is_sent_goes_by_what_the_panel_shows(monkeypatch, answer, mode, asked):
  from types import SimpleNamespace
  said, on = [], iter([True] * 3 + [False] * 2)
  params = SimpleNamespace(get_int=lambda key: mode if key == 'ClusterHudDisplayMode' else 0, get_bool=lambda key: False, put_bool=lambda *a: None)
  monkeypatch.setattr(link.subprocess, 'Popen', lambda *a, **k: SimpleNamespace(terminate=lambda: None, wait=lambda timeout: None, stdin='pipe'))
  monkeypatch.setattr(link, 'enabled', lambda params: next(on))
  monkeypatch.setattr(link, 'Vehicle', lambda: SimpleNamespace(packet=lambda: b'x', close=lambda: None))
  monkeypatch.setattr(link, 'send_frame', lambda proc, data, limit=0: answer if data else b'2')
  monkeypatch.setattr(link, 'say_off', lambda proc, vehicle: None)
  monkeypatch.setattr(link, 'publish_marks', lambda raw: None)
  monkeypatch.setattr(link, 'Road', lambda: SimpleNamespace(
    want=lambda pictures, roads: said.append((pictures, roads)), ready=lambda wait, way: [], close=lambda: None))
  link.session([], params)
  assert list(dict.fromkeys(said)) == asked


def test_a_camera_that_cannot_be_read_leaves_the_rest_as_it_is(monkeypatch, capsys):
  from types import SimpleNamespace
  now, opened, closed = [100.], [], []

  def ready(wait, way):
    raise RuntimeError('no such stream')
  monkeypatch.setattr(link.time, 'monotonic', lambda: now[0])
  monkeypatch.setattr(link, 'Road', lambda: opened.append(now[0]) or SimpleNamespace(want=lambda *what: None, ready=ready, close=lambda: closed.append(now[0])))
  road = link.RoadLink()
  for _ in range(120):
    road.want(True)
    assert not road.pump(None, .01)
    now[0] += .1
  assert len(opened) == 2 == len(closed) and opened[1] >= opened[0] + 10. and 'no such stream' in capsys.readouterr().out

  def broken():
    raise OSError('no memory')
  monkeypatch.setattr(link, 'Road', broken)
  now[0] += 20.
  road.want(True)
  assert not road.pump(None)
  road.close()


def test_a_link_that_takes_nothing_does_not_hold_this_program():
  """The manager kills it 5 s after it has asked it to end."""
  import os
  import time
  from types import SimpleNamespace
  read, write = os.pipe()
  pipe = os.fdopen(write, 'wb', 0)
  road = SimpleNamespace(epoch=1, seq=0)
  try:
    began = time.monotonic()
    with pytest.raises(TimeoutError):        # it ends the session, whichever of the two has to wait
      link.Road.send(road, pipe, [bytes(20_000)] * 8)
      link.put(pipe, bytes(1 << 20))
    assert .35 <= time.monotonic() - began < 1.5
    began = time.monotonic()                 # with no room at all a picture is left out at once
    link.Road.send(road, pipe, [bytes(20_000)] * 8)
    assert time.monotonic() - began < .5 and road.seq == 16
  finally:
    pipe.close()
    os.close(read)


def test_a_link_that_takes_little_by_little_does_not_hold_this_program_either(monkeypatch):
  """Every piece went through within its second, and the pictures went on for 6 s after the manager had asked."""
  import os
  import threading
  import time
  read, write = os.pipe()
  pipe, over = os.fdopen(write, 'wb', 0), threading.Event()

  def reader():
    while not over.wait(.3):
      os.read(read, 65536)
  thread = threading.Thread(target=reader)
  thread.start()
  monkeypatch.setattr(link.stop, 'asked', False)
  try:
    messages = [(bytes(256 * 1024), 1, 1)] + [(bytes(32 * 1024), 1, n) for n in range(2, 9)]
    began = time.monotonic()
    link.put_messages(pipe, link.ROAD, messages, .1)
    assert time.monotonic() - began < .8
    monkeypatch.setattr(link.stop, 'asked', True)
    began = time.monotonic()
    link.put_messages(pipe, link.MEDIA, messages, 5.)
    assert time.monotonic() - began < .05
  finally:
    over.set()
    thread.join()
    pipe.close()
    os.close(read)


def test_the_answer_has_only_what_the_frame_has_left(monkeypatch):
  import os
  import time
  from types import SimpleNamespace
  read, write = os.pipe()
  answer, _ = os.pipe()
  proc = SimpleNamespace(stdin=os.fdopen(write, 'wb', 0), stdout=os.fdopen(answer, 'rb', 0))
  began = time.monotonic()
  with pytest.raises(TimeoutError):
    link.send_frame(proc, b'x', .2)
  assert .15 < time.monotonic() - began < .5
  proc.stdin.close()
  proc.stdout.close()
  os.close(read)
  os.close(_)


def test_old_pictures_are_not_sent():
  import time
  from types import SimpleNamespace
  from openpilot.cereal import log

  def picture(age):
    event = log.Event.new_message()
    event.init('roadEncodeData').idx.timestampEof = time.monotonic_ns() - int(age * 1e9)
    return event.to_bytes()
  now, before = picture(.08), picture(1.75)
  waiting = [before, now, before]
  road = link.Road.__new__(link.Road)
  road.poller = SimpleNamespace(poll=lambda ms: [1])
  road.sock = SimpleNamespace(receive=lambda non_blocking: waiting.pop(0) if waiting else None)
  road.map = SimpleNamespace(take=lambda: None)
  assert road.ready() == [now] and not waiting
  waiting[:] = [picture(.27)]                      # not old yet, but it will be when it gets there
  assert road.ready(way=.26) == [] and not waiting
  asked, held = [], link.RoadLink()
  held.road, held.way, held.pictures = SimpleNamespace(ready=lambda wait, way: asked.append((wait, way)) or []), .26, True
  assert held.pump(None, .01) and asked == [(.01, .26)]


def test_everything_arrives_whole_through_a_slow_link():
  import os
  import threading
  read, write = os.pipe()
  pipe, got, data = os.fdopen(write, 'wb', 0), [], os.urandom(700_000)

  def reader():
    while part := os.read(read, 50_000):
      got.append(part)
  thread = threading.Thread(target=reader)
  thread.start()
  link.put(pipe, data)
  pipe.close()
  thread.join()
  os.close(read)
  assert b''.join(got) == data


HOLD = """import sys
from pathlib import Path
import subprocess
sys.path.insert(0, sys.argv[1])
import cluster_link as link
link.RUN, link.PACKET = Path(sys.argv[2]), Path(sys.argv[2]) / 'snapshot'
link.SILENT, link.STARTING = float(sys.argv[3]), float(sys.argv[4])
link.time.CLOCK_BOOTTIME = getattr(link.time, 'CLOCK_BOOTTIME', link.time.CLOCK_MONOTONIC)  # not on a Mac
link.hud_navi.HostForwarder = type('Forwarder', (), dict(__init__=lambda *_, **__: None, send=lambda *_: None, close=lambda *_: None))
link.receive(sys.stdin.buffer, sys.stdout.buffer)
"""


@pytest.mark.parametrize('frame, silent, starting', [(b'x', .4, 60), (b'', 60, .4)])
def test_a_receiver_whose_cable_is_gone_makes_way(monkeypatch, tmp_path, frame, silent, starting):
  """Its sshd kept it for 90 s with the display locked, and the panel was dark that long (2026-12-25)."""
  import subprocess
  import time
  monkeypatch.setattr(link, 'RUN', tmp_path)
  monkeypatch.setattr(link, 'PACKET', tmp_path / 'snapshot')
  old = subprocess.Popen([sys.executable, '-c', HOLD, str(HERE / 'jetson_v3'), str(tmp_path), str(silent), str(starting)],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE)
  try:
    for _ in range(6):  # longer than the silence, so each frame starts it over
      old.stdin.write(link.SIZE.pack(len(frame)) + frame)
      old.stdin.flush()
      assert old.stdout.read(1) == b'0'
      time.sleep(.1)
    for _ in range(6 if frame else 0):  # a run of navigation pictures gets no answer, but the comma is there
      old.stdin.write(link.SIZE.pack(0x80000001) + b'x')
      old.stdin.flush()
      time.sleep(.1)
    assert old.poll() is None
    with pytest.raises(BlockingIOError):  # one at a time, and the working one stays
      link.receive(BytesIO(link.SIZE.pack(0)), BytesIO())
    assert old.wait(timeout=5) == -14
    output = BytesIO()
    link.receive(BytesIO(link.SIZE.pack(0)), output)
    assert output.getvalue() == b'0'
  finally:
    old.kill()
    old.wait()


def test_the_silence_is_longer_than_any_pause_of_the_comma():
  import signal
  assert 1.5 <= link.SILENT <= 5 and link.STARTING >= 10  # send_frame gives up after 1.5 s; two frames are 0.2 s apart at most
  assert signal.getitimer(signal.ITIMER_REAL)[0] == 0  # and nothing is left running behind the other tests


def test_only_the_comma_gadget_qualifies(tmp_path):
  import acc_role
  role = tmp_path / 'role'
  device = tmp_path / '2-2'
  device.mkdir()
  role.write_text('device')
  (device / 'idVendor').write_text('1209')
  (device / 'idProduct').write_text('0001')
  assert not acc_role.comma_attached(role, tmp_path)
  role.write_text('host')
  assert acc_role.comma_attached(role, tmp_path)
  (device / 'idProduct').write_text('0002')
  assert not acc_role.comma_attached(role, tmp_path)


@pytest.mark.parametrize('after,expected', [(0, []), (3, ['host']), (100, ['host', 'auto'])])
def test_acc_usb_host_falls_back_to_pc_after_one_window(after, expected):
  from contextlib import nullcontext
  from types import SimpleNamespace
  import acc_role
  actions = []
  ticks = []
  policy = SimpleNamespace(validate_platform=lambda: None, policy_lock=nullcontext, wait_ready=lambda: None,
                           SysfsPolicy=lambda _: None, assert_inference_stopped=lambda: None,
                           apply_policy=lambda io, mode: actions.append(mode))
  driver = SimpleNamespace(select_host=lambda: actions.append('host'))
  acc_role.prefer_comma(policy, driver, lambda: len(ticks) >= after, lambda: len(ticks) / 10, ticks.append)
  assert actions == expected
  assert len(ticks) <= 80


def test_the_panel_program_never_looks_for_a_registered_wifi_display():
  """/data is closed to it, and looking there ended it every second once a TURZX was plugged into the Jetson (2026-12-25)."""
  import ast
  source = (HERE / 'jetson_v3/cluster_host.py').read_text()
  configure = next(node for node in ast.parse(source).body if isinstance(node, ast.FunctionDef) and node.name == 'configure')
  replaced = {ast.unparse(node.targets[0]): ast.unparse(node.value) for node in configure.body if isinstance(node, ast.Assign)}
  assert replaced['cluster.load_wifi_config'] == 'lambda: None' and replaced['cluster.create_display'] == 'LocalDisplay'
  # Those are the only two ways its main() reaches the registration
  main = ast.parse((HERE.parents[1] / 'openpilot/selfdrive/carrot/cluster/main.py').read_text())
  taken = {alias.asname or alias.name for node in ast.walk(main) if isinstance(node, ast.ImportFrom) and node.module.startswith('cluster_wifi')
           for alias in node.names}
  assert taken == {'load_wifi_config', 'create_display'}


@pytest.fixture
def host(monkeypatch, tmp_path):
  """cluster_host with the renderer it configures left out."""
  from dataclasses import replace
  from types import SimpleNamespace
  import time
  monkeypatch.setattr(time, 'CLOCK_BOOTTIME', getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC), raising=False)  # not on a Mac
  monkeypatch.syspath_prepend(str(HERE))
  import cluster_host
  import cluster_live

  class Gate:
    def __init__(self):
      self._params = cluster_host.Params()

    def allowed(self):
      return self._params.get_int('ClusterHudDisplayMode') != 0 and self._params.get_bool('IsOnroad')

    def off_reason(self):
      return 'IsOnroad=0'
  class Live:
    def __init__(self):
      self._standby_state = cluster_live.standby_state()
      self.alive, self.onroad, self.forgot = True, True, 0
      vars(self).update(dict.fromkeys(cluster_host.MEMORY))

    def start_over(self):
      self.forgot += 1

    def update(self):
      return replace(self._standby_state, speed_kph=79., steering_output=111., onroad=True) if self.alive else self._standby_state

    def _service_alive(self, name):
      return name == 'carState' and self.alive

    def onroad_state(self):
      return self.onroad
  cluster = SimpleNamespace(OpenpilotLiveSource=Live, ClusterScreenInputs=object, ClusterHudOutputGateParamReader=Gate, ClusterUsbFpsReader=object,
                            resolve_usb_output_rate=None, ClusterUiRenderer=object)
  usb, bus = SimpleNamespace(TuringUsbDisplay=object), SimpleNamespace()
  monkeypatch.setattr(cluster_host.bridge, 'configure', lambda params: (cluster, {}))
  monkeypatch.setitem(sys.modules, 'cluster_screens', SimpleNamespace(PanelFade=type('PanelFade', (), {'update': lambda self, now, lit: lit})))
  monkeypatch.setitem(sys.modules, 'cluster_usb_display', usb)
  monkeypatch.setitem(sys.modules, 'cluster_h264_pipeline', SimpleNamespace(H264UsbPipeline=SimpleNamespace()))
  monkeypatch.setitem(sys.modules, 'openpilot.common.usbgpu_bus_lock', bus)
  monkeypatch.setitem(sys.modules, 'openpilot.common', SimpleNamespace(usbgpu_bus_lock=bus))
  monkeypatch.setattr(cluster_host, '_last', None)
  monkeypatch.setattr(cluster_host, 'RUN', tmp_path)
  now = [1000.]
  monkeypatch.setattr(cluster_host, 'time', SimpleNamespace(monotonic=lambda: now[0]))
  monkeypatch.setattr(cluster_host.bridge, 'time', SimpleNamespace(monotonic=lambda: now[0]))
  said = [None]

  def read():  # what hud_protocol.read_snapshot does with the file
    return said[0] if said[0] and now[0] - said[0][0] < .5 else None
  monkeypatch.setattr(cluster_host.hud, 'read_snapshot', read)
  monkeypatch.setattr(cluster_host.bridge, 'read_snapshot', read)

  def say(**changes):
    import base64
    values = {'ClusterHud': 1, 'ClusterHudOutput': 1, 'ClusterHudDisplayMode': 3, 'IsOnroad': 1, **changes}
    if not said[0] or now[0] - said[0][0] >= link.GAP:  # as link.receive does
      (tmp_path / 'since').write_text(str(now[0]))
    said[0] = now[0], {'params': {k: base64.b64encode(str(v).encode()).decode() for k, v in values.items()}}
  configured = cluster_host.configure()
  source = configured.OpenpilotLiveSource()
  source.start_over = lambda: Live.start_over(source)
  monkeypatch.setattr(cluster_host, '_dark_until', 0.)
  return SimpleNamespace(module=cluster_host, gate=configured.ClusterHudOutputGateParamReader(), source=source,
                         say=say, now=now)


def test_a_gap_shows_no_speed_and_nothing_from_before_it(host):
  host.say()
  state = host.source.update()
  assert state.speed_kph == 79. and state.speed_known and state.steering_output == 111.
  host.now[0] += .6
  state = host.source.update()
  assert not state.speed_known and state.steering_output is None and state.cruise_kph is None and host.source.last_state is state
  host.source.update()
  assert host.source.forgot == 1
  # the data is back, but may be old: drawn only after a second of it without another gap
  for wait in (0., .3, .3, .6, .3, .3, .3):
    host.now[0] += wait
    if wait == .6:
      assert host.source.update() == state
    host.say()
    assert host.source.update() == state and host.source.forgot == 1
  host.now[0] += .2
  host.say()
  # a new connection has nothing of the car yet
  host.source.alive, host.source.onroad = False, None
  assert not host.source.update().speed_known
  host.source.onroad = True
  assert not host.source.update().speed_known
  host.source.onroad = False
  assert host.source.update().speed_known  # the ignition is off: the standby screens as ever
  host.source.alive = True
  state = host.source.update()
  assert state.speed_known and state.speed_kph == 79. and host.source.forgot == 2
  host.now[0] += .6
  host.source.update()
  assert host.source.forgot == 3
  for wait in (1., .4, .4, .3):
    host.now[0] += wait
    host.say()
  assert host.source.update().speed_known and host.source.forgot == 4
  # a gap that began and ended between two frames
  host.now[0] += .51
  host.say()
  assert not host.source.update().speed_known and host.source.forgot == 5


@pytest.fixture
def panel(host, monkeypatch, tmp_path):
  """A second configure() with a panel and a renderer that write down what they are asked."""
  from types import SimpleNamespace
  module, did = host.module, []

  class Usb:
    def __init__(self):
      self.dev, self.orientation, self.display_fps, self.brightness, self._frame_error_count = SimpleNamespace(bus=1, address=6), 1, 30, 80, 0
      self._initialize_device()

    def _initialize_device(self):
      did.append('setup')

    def _send_brightness(self, value, name):
      did.append('brightness')

    def start_h264_stream(self, requested=0):
      did.append('stream')
      return 4096

    def stop_h264_stream(self):
      did.append('stop')

    def _reset_and_reconnect(self):
      did.append('reset')
      self._initialize_device()

    def _load_protocol_helpers(self):
      did.append('helpers')

  class Renderer:
    def __init__(self, *args, **settings):
      self.args = args, settings
      did.append('renderer')

    def __getattr__(self, name):
      return lambda *args, **more: did.append(name)
  cluster, _ = module.bridge.configure(None)
  screens, live = sys.modules['cluster_screens'], sys.modules['cluster_live']
  for name, value in {'Screen': lambda *a: a, 'WELCOME': 'welcome', 'sample_welcome': lambda now: now, 'WAKE_DARK_S': 1.}.items():
    monkeypatch.setattr(screens, name, value, raising=False)
  monkeypatch.setattr(live, 'standby_state', lambda: None)
  monkeypatch.setattr(sys.modules['cluster_usb_display'], 'TuringUsbDisplay', Usb)
  monkeypatch.setattr(cluster, 'ClusterUiRenderer', Renderer)
  for name in ('RENDERER', 'STREAM', 'WOKEN', 'STORE', 'CONNECTED'):
    monkeypatch.setattr(module, name, tmp_path / name)
  monkeypatch.setattr(module, 'event', did.append)
  module.time.time = lambda: 5.
  minutes = {'JetsonSleep': 10}
  monkeypatch.setattr(module, 'Params', lambda: SimpleNamespace(get_int=minutes.get))
  module.configure()
  return SimpleNamespace(minutes=minutes, module=module, cluster=cluster, screens=screens, did=did, Renderer=Renderer, Usb=Usb)


def test_the_panel_is_set_up_once_as_long_as_it_has_power(panel):
  first = panel.cluster.create_display()
  assert first.start_h264_stream() == 4096 and panel.did == ['setup', 'stream']
  first.stop_h264_stream()  # The program ends, or the Jetson sleeps.
  panel.did.clear()
  second = panel.cluster.create_display()
  assert second.start_h264_stream() == 4096 and panel.did == ['panel_still_set_up', 'brightness'] and panel.screens.WAKE_DARK_S == .15
  panel.did.clear()
  second._reset_and_reconnect()  # It did not take a frame.
  assert second.start_h264_stream() == 4096 and panel.did == ['reset', 'setup', 'stream']


def test_switched_off_while_the_panel_is_on(panel):
  display = panel.cluster.create_display()
  display.start_h264_stream()
  panel.cluster.ClusterUiRenderer(1920, 462)
  panel.minutes['JetsonSleep'] = 0
  display.stop_h264_stream()
  assert panel.did[-1] == 'stop' and not panel.module.STREAM.exists() and not panel.module.RENDERER.exists()


def test_without_the_sleep_everything_is_as_it_was(panel):
  first = panel.cluster.create_display()
  first.start_h264_stream()
  panel.cluster.ClusterUiRenderer(1920, 462)
  assert panel.module.STREAM.exists() and panel.module.RENDERER.exists()
  panel.minutes['JetsonSleep'] = 0
  for _ in range(2):
    panel.did.clear()
    display = panel.cluster.create_display()
    display.start_h264_stream()
    display.stop_h264_stream()
    panel.cluster.ClusterUiRenderer(1920, 462)
    assert panel.did == ['setup', 'stream', 'stop', 'renderer']
  assert not panel.module.STREAM.exists() and not panel.module.RENDERER.exists()


def test_a_full_disk_does_not_keep_the_display_dark(panel, monkeypatch, tmp_path):
  for name in ('STREAM', 'RENDERER'):
    monkeypatch.setattr(panel.module, name, tmp_path / 'no such folder' / name)
  assert panel.cluster.create_display().start_h264_stream() == 4096
  assert panel.cluster.ClusterUiRenderer(1920, 462).args
  assert [line for line in panel.did if 'FileNotFoundError' in line]


@pytest.mark.parametrize('change', [{'panel': [1, 7]}, {'fps': 60}, {'orientation': 2}, 'broken', '[]', '{}'])
def test_a_panel_that_had_no_power_is_set_up_again(panel, change):
  """It has another address then."""
  import json
  panel.cluster.create_display().start_h264_stream()
  stream = panel.module.STREAM
  stream.write_text(change if isinstance(change, str) else json.dumps({**json.loads(stream.read_text()), **change}))
  panel.did.clear()
  assert panel.cluster.create_display().start_h264_stream() == 4096 and panel.did == ['setup', 'stream']


def test_the_renderer_is_ready_before_the_data(panel):
  make = panel.cluster.ClusterUiRenderer
  panel.cluster.warm_up()
  assert panel.did[-1].startswith('not warm')  # never made one yet
  panel.did.clear()
  first = make(1920, 462, scale=1)
  assert panel.did == ['renderer']
  panel.did.clear()
  panel.cluster.warm_up()
  assert panel.did[0] == 'renderer' and 'render_to_rgba_bytes' in panel.did and panel.did[-1] == 'warm'
  panel.did.clear()
  ready = make(1920, 462, scale=1)
  assert ready is not first and panel.did == [] and ready.cluster_screen is None
  panel.cluster.warm_up()
  panel.did.clear()
  assert make(1920, 462, scale=2).args == ((1920, 462), {'scale': 2}) and panel.did == ['close', 'renderer']  # other settings: one window only
  assert '"scale": 2' in panel.module.RENDERER.read_text()


@pytest.mark.parametrize('woken,doors,held_times', [(True, [False, True, True], 2), (False, [False, True, True], 0), (True, [None, None, True, True, True], 1),
                                                    (True, [None, False, False, False], 1)])
def test_the_welcome_after_a_sleep_does_not_wait_for_the_drive_before(panel, monkeypatch, tmp_path, woken, doors, held_times):
  """For three minutes after a drive an open door is taken for the driver who leaves. One who has locked the car has left. And the
  first data after the sleep, if there is none from before, may come later than the driver's hand to the door."""
  from types import SimpleNamespace
  module, screens, quiet, held = panel.module, panel.screens, [999.], []
  monkeypatch.setattr(module, 'RUN', tmp_path)
  monkeypatch.setattr(module, 'ALONE', tmp_path / 'alone')
  (tmp_path / 'boot-seen').touch()
  (tmp_path / 'WOKEN').touch()
  values = {'ClusterHud': 1, 'ClusterHudDisplayMode': 3, 'ClusterHudFps': 30}
  monkeypatch.setattr(module, 'Params', lambda: SimpleNamespace(get_int=lambda key: values.get(key, 0), get_bool=lambda key: False))
  doors, now = iter(doors), [100.]
  monkeypatch.setattr(module, 'since_nap', lambda woke: {} if (door := next(doors)) is None else {'door': door})
  monkeypatch.setattr(module, 'recent', dict)
  monkeypatch.setattr(module.time, 'monotonic', lambda: now[0], raising=False)
  told = iter([woken])
  monkeypatch.setattr(module, 'woken', lambda: 100. if next(told, False) else None)
  monkeypatch.setattr(module, 'take_back', lambda screens, woke: None)
  for name, value in {'read_quiet': lambda: quiet[-1] > 5., 'write_quiet': quiet.append, 'read_hold': lambda: None, 'WELCOME_S': 9.,
                      'write_hold': lambda *hold: held.append(hold)}.items():
    monkeypatch.setattr(screens, name, value, raising=False)
  allowed = iter([False, False, True])
  cluster = SimpleNamespace(ClusterHudOutputGateParamReader=lambda: SimpleNamespace(allowed=lambda: next(allowed)), warm_up=lambda: None,
                            product_id_for_hud_mode=lambda mode: 1, find_supported_usb_product=lambda product: product, main=lambda **_: held.append('main'))
  monkeypatch.setattr(module.time, 'sleep', lambda seconds: now.__setitem__(0, now[0] + 2), raising=False)
  monkeypatch.setattr(sys, 'argv', [])
  module.start(cluster)
  assert held == [(screens.WELCOME, 14.)] * held_times + ['main']
  assert module._dark_until == 0.  # The data has come already.


USUAL, DRIVER = 'jetlink inference link', 'jetlink driver'


@pytest.fixture
def back(panel, monkeypatch, tmp_path):
  """take_back() with the comma's name on the USB and its data coming in at their times. (s, lit) whenever that changes, and the hold."""
  module, screens = panel.module, panel.screens
  now, hold, seen, fade = [0.], ['welcome'], [], panel.cluster.PanelFade()
  monkeypatch.setattr(module, 'ALONE', tmp_path / 'alone')
  monkeypatch.setattr(module, 'WOKEN', tmp_path / 'woken')
  monkeypatch.setattr(screens, 'WELCOME_S', 45., raising=False)
  monkeypatch.setattr(screens, 'read_hold', lambda: hold[0] and (hold[0], 45.), raising=False)
  monkeypatch.setattr(screens, 'write_hold', lambda kind, until: hold.__setitem__(0, None), raising=False)

  def look():
    lit = fade.update(now[0], True)
    if not seen or seen[-1][1] is not lit:
      seen.append((round(now[0], 1), lit))

  def sleep(seconds):
    now[0] += seconds
    look()
  monkeypatch.setattr(module.time, 'monotonic', lambda: now[0], raising=False)
  monkeypatch.setattr(module.time, 'sleep', sleep, raising=False)

  def run(names=(), data=(), start='welcome'):
    def at(rows):
      return next((value for when, value in reversed(rows) if when <= now[0]), None)
    monkeypatch.setattr(module, 'comma_name', lambda: at(names))
    monkeypatch.setattr(module, 'since_nap', lambda woke: at(data) or {})
    hold[0] = start
    monkeypatch.setattr(module, '_dark_until', 45.)
    module.WOKEN.touch()
    look()
    module.take_back(screens, 0.)
    ended = now[0]
    assert not module.WOKEN.exists()  # It is known now, for one that starts anew, too.
    while now[0] < ended + 5:
      sleep(.1)
    return seen, hold[0], round(ended, 1), module.ALONE.exists()
  return run


@pytest.mark.parametrize('names,data,lit,hold,alone', [
  # Nobody is there: dark until the welcome is off the screen. An errand, and a comma that does not know what the car does.
  ([(1.1, USUAL)], [(4, {'errand': True, 'driver': False, 'door': False})], 7., None, True),
  ([(1.1, USUAL)], [(4, {'errand': False, 'driver': False, 'door': False})], 7., None, True),
  ([(1.1, USUAL)], [(4, {'errand': True})], 7., None, True), ([], [(4, {'driver': False})], 7., None, True),
  # A driver: lit as soon as the comma is on the USB, also on a slow cable.
  ([(1.1, DRIVER)], [(4, {'errand': False, 'driver': True})], 1.1, 'welcome', False),
  ([(4, DRIVER)], [(6, {'driver': True})], 4., 'welcome', False),
  # One who came in the meantime, and one whose name could not be written.
  ([(1.1, USUAL)], [(4, {'errand': False, 'driver': True, 'door': False})], 4., 'welcome', False),
  ([(1.1, USUAL)], [(4, {'errand': True, 'driver': False, 'door': True})], 4., 'welcome', False),
  # A comma of before all this.
  ([(1.1, USUAL)], [(4, {'door': False})], 4., 'welcome', False), ([], [(4, {'params': {}})], 4., 'welcome', False),
  # The data has the last word.
  ([(1.1, DRIVER)], [(4, {'errand': True, 'driver': False})], 1.1, None, True)])
def test_the_welcome_waits_in_the_dark_until_it_is_known_for_whom(back, names, data, lit, hold, alone):
  seen, held, ended, marked = back(names, data)
  assert seen[0] == (0., False) and seen[1] == (pytest.approx(lit, abs=.11), True) and held == hold and marked is alone
  assert ended == pytest.approx(data[0][0], abs=.1)
  again = [(pytest.approx(4., abs=.11), False), (pytest.approx(7., abs=.11), True)] if lit == 1.1 and alone else []
  assert seen[2:] == again


def test_another_screen_is_not_taken_back(back):
  assert back([], [(2, {'errand': True})], start='summary')[1] == 'summary'


@pytest.mark.parametrize('names,lit', [([], 45.), ([(1.1, USUAL)], 45.), ([(1.1, DRIVER)], 1.1)])
def test_a_comma_that_says_nothing(back, names, lit):
  seen, hold, ended, marked = back(names)
  assert seen == [(0., False), (pytest.approx(lit, abs=.11), True)] and hold == 'welcome' and ended == 45. and not marked


@pytest.mark.parametrize('name,ids,said', [(DRIVER, ('1209', '0001'), DRIVER), (USUAL, ('1209', '0001'), USUAL), ('', ('1209', '0001'), None),
                                           (DRIVER, ('1209', '0002'), None), (None, None, None)])
def test_the_name_of_the_comma_on_the_usb(host, monkeypatch, tmp_path, name, ids, said):
  module = host.module
  monkeypatch.setattr(module, 'DEVICES', tmp_path / 'devices')
  for entry in ('usb2', '2-2:1.0'):
    (tmp_path / 'devices' / entry).mkdir(parents=True)
  if ids:
    device = tmp_path / 'devices/2-2'
    device.mkdir()
    for file, text in zip(('idVendor', 'idProduct', 'configuration'), (*ids, name), strict=True):
      (device / file).write_text(text + '\n')
  assert module.comma_name() == said
  comma = (Path(__file__).resolve().parents[2] / 'openpilot/selfdrive/modeld/jetlink/daemon.py').read_text()
  assert f"\nDRIVER = '{module.DRIVER}'  #" in comma and module.DRIVER == DRIVER


def test_data_from_before_the_nap_says_nothing_about_the_reason(host, monkeypatch):
  """The clock stands still while it sleeps, so the last packet looks new for half a second."""
  record = [(9.9, {'errand': True})]
  monkeypatch.setattr(host.module.hud, 'read_snapshot', lambda: record[0])
  assert host.module.since_nap(10.) == {} and host.module.since_nap(-10.) == {'errand': True}
  record[0] = 10.1, {'errand': False}
  assert host.module.since_nap(10.) == {'errand': False}
  record[0] = None
  assert host.module.since_nap(-10.) == {}


@pytest.fixture
def program(panel, monkeypatch, tmp_path):
  """start() with what the comma says at each look, until the panel program begins. The holds, and the looks for a driver."""
  from types import SimpleNamespace
  module, screens = panel.module, panel.screens
  world = SimpleNamespace(module=module, hold=None, did=[], watched=[], boot=1000., monotonic=100., known=lambda: None)
  for name, file in {'RUN': '', 'ALONE': 'alone', 'WOKEN': 'woken'}.items():
    monkeypatch.setattr(module, name, tmp_path / file)
  (tmp_path / 'boot-seen').touch()
  values = {'ClusterHud': 1, 'ClusterHudDisplayMode': 3, 'ClusterHudFps': 30}
  monkeypatch.setattr(module, 'Params', lambda: SimpleNamespace(get_int=lambda key: values.get(key, 0), get_bool=lambda key: False))
  monkeypatch.setattr(module.time, 'monotonic', lambda: world.monotonic, raising=False)
  monkeypatch.setattr(module.time, 'clock_gettime', lambda clock: world.boot, raising=False)
  monkeypatch.setattr(module.time, 'CLOCK_BOOTTIME', 7, raising=False)
  monkeypatch.setattr(module.time, 'sleep', lambda seconds: None, raising=False)
  monkeypatch.setattr(module.time, 'time', lambda: 0., raising=False)
  monkeypatch.setattr(module, 'take_back', lambda *args: world.watched.append(args))
  monkeypatch.setattr(module, 'recent', lambda: {'params': {}})

  def write_hold(kind, until):
    world.did.append(kind if until else 'off')
    world.hold = (kind, until) if until else None
  for name, value in {'read_quiet': lambda: False, 'write_quiet': lambda until: None, 'read_hold': lambda: world.hold, 'WELCOME_S': 45.,
                      'write_hold': write_hold}.items():
    monkeypatch.setattr(screens, name, value, raising=False)

  def run(*says):
    says = iter(says)
    left = [None]

    def since_nap(woke):
      left[0] = next(says)
      return left[0]
    monkeypatch.setattr(module, 'since_nap', since_nap)
    monkeypatch.setattr(module, '_woken', None)  # started anew
    monkeypatch.setattr(module, '_dark_until', 0.)
    monkeypatch.setattr(sys, 'argv', [])
    world.did.clear()
    world.watched.clear()
    says = iter(rest := list(says))
    allowed = iter([False] * (len(rest) - 1) + [True])
    module.start(SimpleNamespace(ClusterHudOutputGateParamReader=lambda: SimpleNamespace(allowed=lambda: next(allowed)), warm_up=lambda: None,
                                 product_id_for_hud_mode=lambda mode: 1, find_supported_usb_product=lambda product: product, main=lambda **_: None))
    return world.did
  world.run = run
  return world


@pytest.mark.parametrize('data,held', [({'errand': True, 'driver': False, 'door': False}, []), ({'errand': True}, []),
  ({'errand': True, 'door': True}, ['welcome']), ({'driver': True, 'door': False}, ['welcome']), ({'door': False}, ['welcome']),
  ({'driver': False, 'door': False}, None), ({'driver': False, 'door': True}, ['welcome'])])
@pytest.mark.parametrize('restarted', [False, True])
def test_a_panel_that_comes_after_the_data_shows_none_at_all(program, data, held, restarted):
  """restarted: with the Jetson, after an update. Only a comma that puts it to sleep knows of a driver, so without one that is no sign then."""
  if restarted:
    (program.module.RUN / 'boot-seen').unlink()
  else:
    program.module.WOKEN.write_text('999.5')
  held = (['welcome'] if restarted else []) if held is None else held
  assert program.run(data, data, data) == held and program.module.ALONE.exists() is not bool(held)
  assert not program.watched and program.module._dark_until == 0. and not program.module.WOKEN.exists()  # It is known already.


@pytest.mark.parametrize('nap', [True, False])
def test_one_welcome_for_a_driver_who_wakes_it_after_an_errand(program, nap):
  """What the comma said before the nap counts no longer."""
  program.module.ALONE.touch()
  if nap:
    program.module.WOKEN.write_text('999.5')
    assert program.run({}, {'driver': True}, {'driver': True}) == ['welcome'] and not program.module.ALONE.exists()
  else:
    assert program.run({'driver': False}, {'driver': False}) == [] and program.module.ALONE.exists()


@pytest.mark.parametrize('later,held', [({'errand': True}, ['off']), ({'driver': False, 'door': False}, ['off']),
                                        ({'driver': True}, ['welcome']), ({}, ['welcome'])])
def test_a_panel_program_that_starts_anew_before_the_data_still_does_not_know(program, later, held):
  program.module.WOKEN.write_text('999.5')
  assert program.run({}) == ['welcome'] and program.watched[0][1] == 99.5 and program.module._dark_until == 145. and program.module.WOKEN.exists()
  program.monotonic, program.boot = 106., 1006.
  assert program.run(later, later) == held and bool(program.hold) is (held == ['welcome'])
  if later:
    assert not program.watched and program.module._dark_until == 0. and not program.module.WOKEN.exists()
    program.hold = None
    assert program.run(later, later) == [] and not program.watched
  else:
    assert program.watched[0][1] == 99.5 and program.module._dark_until == 151. and program.module.WOKEN.exists()  # still in the dark


@pytest.mark.parametrize('record,errand,driver', [('{"errand": true}', True, False), ('{"driver": true, "busy": true}', False, True),
  ('{"errand": 1}', False, False), ('{}', False, False), ('[]', False, False), ('', False, False), (None, False, False)])
def test_the_comma_says_who_is_there(monkeypatch, tmp_path, record, errand, driver):
  from types import SimpleNamespace
  monkeypatch.setattr(link, 'LINK', tmp_path / 'link')
  if record is not None:
    link.LINK.write_text(record)
  vehicle = SimpleNamespace(params=SimpleNamespace(get_bool=lambda key: False, get_int=lambda key: 0), snapshot='s', offroad=dict, connected=False,
                            junctions=lambda wanted: None, gm_camera=lambda onroad: None, window_view=lambda onroad: False,
                            phone_light=lambda onroad: None, screens=SimpleNamespace(read_preview=lambda params, onroad: 0, read_door=lambda: False))
  data = {'params': {}}
  link.Vehicle.extend(vehicle, data)
  assert data['errand'] is errand and data['driver'] is driver and data['door'] is False


def test_the_light_that_the_phone_tells_of_comes_along_and_goes_again(monkeypatch, tmp_path):
  import base64
  from types import SimpleNamespace
  monkeypatch.setattr(link, 'LINK', tmp_path / 'link')
  said = {}
  vehicle = SimpleNamespace(params=SimpleNamespace(get_bool=lambda key: key == 'IsOnroad', get_int=lambda key: 0), snapshot='s', offroad=dict, connected=True,
                            junctions=lambda wanted: None, gm_camera=lambda onroad: None, window_view=lambda onroad: False, memory=said,
                            screens=SimpleNamespace(read_preview=lambda params, onroad: 0, read_door=lambda: False))
  vehicle.phone_light = lambda onroad: link.Vehicle.phone_light(vehicle, onroad)
  data = {'params': {'ClusterHud': 'MQ=='}}                                 # the same ones for a second: hud_protocol.SnapshotBuilder.packet
  for raw in ('{"source":"navdy","lamp":"red","remain":12,"ts":99.7}', b'{"lamp":"green"}'):
    said['TrafficLight'] = raw
    link.Vehicle.extend(vehicle, data)
    assert base64.b64decode(data['params']['TrafficLight']) == (raw if isinstance(raw, bytes) else raw.encode())
  for raw in (None, b'', b'x' * 1025, 7):
    said['TrafficLight'] = b'{}'
    link.Vehicle.extend(vehicle, data)
    assert 'TrafficLight' in data['params']
    said['TrafficLight'] = raw
    link.Vehicle.extend(vehicle, data)
    assert 'TrafficLight' not in data['params'] and data['params']['ClusterHud'] == 'MQ=='
  said['TrafficLight'] = b'{}'
  assert link.Vehicle.phone_light(vehicle, True) == b'{}' and link.Vehicle.phone_light(vehicle, False) is None      # parked
  vehicle.connected = False                                                 # nobody looks at the panel
  assert link.Vehicle.phone_light(vehicle, True) is None
  vehicle.connected, vehicle.memory = True, SimpleNamespace(get=lambda key: 1 / 0)
  assert link.Vehicle.phone_light(vehicle, True) is None


def test_without_its_map_the_comma_tells_all_else(monkeypatch):
  from types import SimpleNamespace
  from openpilot.selfdrive.carrot.road_marks import junctions
  vehicle = SimpleNamespace(map=None)
  assert link.Vehicle.junctions(vehicle, False) is None and vehicle.map is None      # nor is it looked for unasked

  class Broken:
    def read(self, wanted):
      raise MemoryError
  monkeypatch.setattr(junctions, 'Reader', Broken)
  assert link.Vehicle.junctions(vehicle, True) is None
  monkeypatch.setattr(junctions, 'Reader', None)
  assert link.Vehicle.junctions(SimpleNamespace(map=None), True) is None


class Can:
  """what comes on 'can', and how often somebody began to listen to it"""
  def __init__(self, monkeypatch):
    from openpilot.cereal import messaging
    monkeypatch.syspath_prepend(str(link.TOOLS.parents[1] / 'openpilot/selfdrive/carrot/cluster'))
    self.waiting, self.opened, self.read = [], [], 0
    monkeypatch.setattr(messaging, 'sub_sock', lambda name, **k: self.opened.append(name) or self, raising=False)
    monkeypatch.setattr(link, 'front_camera', link.FrontCamera())
    monkeypatch.setattr(link.time, 'monotonic', lambda: self.now)
    self.now = 50.

  def say(self, t, *frames):
    from openpilot.cereal import log
    event = log.Event.new_message(logMonoTime=round(t * 1e9))
    event.can = [{'address': a, 'dat': d, 'src': bus} for a, d, bus in frames]
    self.waiting.append(event.to_bytes())

  def receive(self, non_blocking):
    assert non_blocking
    self.read += 1
    return self.waiting.pop(0) if self.waiting else None


def gm(brand='gm', **k):
  return SimpleNamespace(**{'connected': True, 'brand': lambda: brand, **k})


def seen(vehicle, onroad=True):
  told = link.Vehicle.gm_camera(vehicle, onroad)
  return told and sorted((a, bytes.fromhex(d)[:1], round(t / 1e9, 2)) for a, d, t in told)


def test_the_comma_sends_what_a_gm_front_camera_sees(monkeypatch):
  can = Can(monkeypatch)
  can.say(49.8, (0x421, b'1' * 8, 1), (0x421, b'x' * 8, 0), (0x500, b'y' * 8, 1))
  can.say(49.9, (0x421, b'2' * 8, 1), (0x446, b'3' * 8, 1))
  assert seen(gm()) == [(0x421, b'2', 49.9), (0x446, b'3', 49.9)] and can.opened == ['can']
  can.now += .3
  can.say(50.2, (0x446, b'4' * 8, 1))
  assert len(seen(gm())) == 2
  can.now += .3                                     # one is not there any more
  assert seen(gm()) == [(0x446, b'4', 50.2)]
  assert seen(gm(), False) is None and seen(gm('hyundai')) is None and seen(gm(connected=False)) is None      # there it would be something else
  monkeypatch.setattr(can, 'receive', None)
  assert seen(gm()) is None


def test_the_front_camera_is_listened_to_once_however_often_the_panel_comes_and_goes(monkeypatch):
  can = Can(monkeypatch)
  for n in range(50):
    seen(gm(connected=n % 2 == 0))
  assert can.opened == ['can']


def test_what_nobody_read_for_long_goes_by_and_takes_no_time(monkeypatch):
  can = Can(monkeypatch)
  for n in range(1200):
    can.say(38 + n / 100, (0x421, bytes([n % 256]) * 8, 1))
  counts, picker = [], None
  for _ in range(3):
    can.read = 0
    told = seen(gm())
    counts.append(can.read)
    if picker is None:
      picker, fast = link.front_camera.picker, link.front_camera.picker.pick_fast
      monkeypatch.setattr(picker, 'pick_fast', lambda raws, fast=fast: counts.append(-len(raws)) or fast(raws))
      monkeypatch.setattr(picker, 'pick_capnp', None)
  assert max(counts) <= link.FrontCamera.READ and min(counts) >= -link.FrontCamera.LOOK and told == [(0x421, bytes([1199 % 256]), 49.99)]


def test_an_older_or_a_broken_frame_takes_no_newer_ones_place(monkeypatch):
  can = Can(monkeypatch)
  can.say(49.9, (0x421, b'1' * 8, 1))
  can.say(48., (0x421, b'2' * 8, 1), (0x422, b'2' * 8, 1))
  can.say(49.95, (0x421, b'33', 1))
  can.waiting.append(b'no message')
  can.say(60., (0x423, b'4' * 8, 1), (0x421, b'4' * 8, 1))        # of no time that has been
  assert seen(gm()) == [(0x421, b'1', 49.9)]
  can.say(49.95, (0x421, b'5' * 8, 1), (0x421, b'6' * 8, 1))      # two at once: in the order they came
  assert seen(gm()) == [(0x421, b'6', 49.95)]
  can.now += .6
  assert seen(gm()) == []


def test_the_brand_is_known_before_the_car_says_it_again(monkeypatch):
  from openpilot.cereal import car
  saved = base64.b64encode(car.CarParams.new_message(brand='gm').to_bytes()).decode()
  vehicle = SimpleNamespace(sm={'carParams': SimpleNamespace(brand='')}, settings={}, car=(None, ''))
  assert link.Vehicle.brand(vehicle) == ''
  vehicle.settings['CarParams'] = saved
  assert link.Vehicle.brand(vehicle) == 'gm' and vehicle.car[0] is saved
  vehicle.sm['carParams'].brand = 'hyundai'
  assert link.Vehicle.brand(vehicle) == 'hyundai'


@pytest.mark.parametrize('before', [None, 'here', 'nap'])
@pytest.mark.parametrize('said,held', [
  ([{'errand': True}, {'errand': True}, {'driver': True}, {'driver': True}, {'driver': True}], 1),  # unlocked in the middle of the work
  ([{'errand': True}, {'errand': True}, {}, {}, {}], 0),  # The comma's program has just been started anew, and does not know yet.
  ([{'errand': True}, {'driver': True}, {'driver': True}, {'errand': True}, {'driver': True}], 2),
  ([{'driver': True}] * 5, 0)])  # awake for a driver anyway
def test_a_driver_who_comes_during_an_errand_is_welcomed(panel, monkeypatch, tmp_path, said, held, before):
  """before: this program ended with the errand's welcome and was started anew since, or the Jetson slept since."""
  from types import SimpleNamespace
  module, screens, did = panel.module, panel.screens, []
  monkeypatch.setattr(module, 'RUN', tmp_path)
  monkeypatch.setattr(module, 'ALONE', tmp_path / 'alone')
  (tmp_path / 'boot-seen').touch()
  if before:
    (tmp_path / 'alone').touch()
  values = {'ClusterHud': 1, 'ClusterHudDisplayMode': 3, 'ClusterHudFps': 30}
  monkeypatch.setattr(module, 'Params', lambda: SimpleNamespace(get_int=lambda key: values.get(key, 0), get_bool=lambda key: False))
  data, told = iter(said), iter([before == 'nap'])
  monkeypatch.setattr(module, 'take_back', lambda *args: None)
  monkeypatch.setattr(module, 'since_nap', lambda woke: {'door': False, **next(data)})
  monkeypatch.setattr(module.time, 'monotonic', lambda: 100., raising=False)
  monkeypatch.setattr(module.time, 'sleep', lambda seconds: None, raising=False)
  monkeypatch.setattr(module, 'woken', lambda: 100. if next(told, False) else None)
  for name, value in {'read_quiet': lambda: False, 'write_quiet': lambda until: None, 'read_hold': lambda: None, 'WELCOME_S': 9.,
                      'write_hold': lambda kind, until: did.append(kind)}.items():
    monkeypatch.setattr(screens, name, value, raising=False)
  allowed = iter([False] * (len(said) - 1) + [True])
  cluster = SimpleNamespace(ClusterHudOutputGateParamReader=lambda: SimpleNamespace(allowed=lambda: next(allowed)), warm_up=lambda: None,
                            product_id_for_hud_mode=lambda mode: 1, find_supported_usb_product=lambda product: product, main=lambda **_: None)
  monkeypatch.setattr(sys, 'argv', [])
  module.start(cluster)
  assert did == ['welcome'] * (held + (said[0].get('driver') is True and before is not None))


@pytest.mark.parametrize('back,woken,data,switched', [
  (3.8, None, None, []),                               # it is there soon enough by itself
  (7., None, None, [4]),
  (300., None, None, [4, 15, 60]),                     # none is plugged in
  (100., 30., None, [4, 15, 34, 45, 90]),              # the comma woke this Jetson: from the beginning
  (100., 30., (30., 100.), [4, 15]),                   # it did, but says nothing after that: only what it said before is known
  (100., 30., (31., 100.), [4, 15]),                   # nor does it after 1 s
  (100., None, (20., 25.), [4, 15, 29, 40, 85]),       # so it is after the comma was away
  ((7., 50., 58.), None, None, [4, 54]),               # it was there, and hangs again before anything is shown
  (12., None, 3.95, [7.95]),                           # the comma's data stopped for a moment that is too short to be seen here
  (4.1, None, 3.95, []),                               # and the panel was only late (Codex review 9)
])
def test_a_panel_that_is_not_there_loses_its_power_for_a_moment(panel, monkeypatch, tmp_path, back, woken, data, switched):
  """It hung on 2026-12-26, for a whole drive and a restart of the Jetson before it."""
  from types import SimpleNamespace
  module, screens, now, times = panel.module, panel.screens, [0.], []
  monkeypatch.setattr(module, 'RUN', tmp_path)
  monkeypatch.setattr(module, 'ALONE', tmp_path / 'alone')
  (tmp_path / 'boot-seen').touch()
  values = {'ClusterHud': 1, 'ClusterHudFps': 30}
  monkeypatch.setattr(module, 'Params', lambda: SimpleNamespace(get_int=lambda key: values.get(key, 0), get_bool=lambda key: False))
  away = data if isinstance(data, tuple) else (0., 0.)
  monkeypatch.setattr(module, 'since', lambda: data if isinstance(data, float) and now[0] >= data else 0.)
  monkeypatch.setattr(module, 'since_nap', lambda woke: {} if away[0] <= now[0] < away[1] else {'door': False})
  monkeypatch.setattr(module, 'recent', lambda: {'door': False} if woken else {})
  monkeypatch.setattr(module, 'take_back', lambda *args: None)
  mark = [woken]

  def was_woken():
    if mark[0] is None or now[0] < mark[0]:
      return None
    mark[0] = None
    return now[0]
  monkeypatch.setattr(module, 'woken', was_woken)
  monkeypatch.setattr(module.time, 'monotonic', lambda: now[0], raising=False)
  monkeypatch.setattr(module.time, 'sleep', lambda seconds: now.__setitem__(0, now[0] + seconds), raising=False)

  def cycle():
    times.append(now[0])
    if len(times) == 2:
      raise OSError('busy')
    return ['1-2.4', '2-1.4']
  monkeypatch.setattr(module.socket_power, 'cycle', cycle)
  monkeypatch.setattr(module.socket_power, 'LEFT_OFF', tmp_path / 'sockets-off')
  for name, value in {'read_quiet': lambda: False, 'write_quiet': lambda until: None, 'read_hold': lambda: None, 'WELCOME_S': 9.,
                      'write_hold': lambda *hold: None}.items():
    monkeypatch.setattr(screens, name, value, raising=False)
  first, gone, last = back if isinstance(back, tuple) else (back, 1000., back)
  kept = []
  monkeypatch.setattr(module, 'keep_on_trying', lambda: kept.append(now[0]))
  monkeypatch.setattr(module, 'threading', SimpleNamespace(Thread=lambda target, **_: SimpleNamespace(start=target)))

  def there():
    return first <= now[0] < gone or now[0] >= last
  cluster = SimpleNamespace(ClusterHudOutputGateParamReader=lambda: SimpleNamespace(allowed=lambda: now[0] >= last), warm_up=lambda: None,
                            product_id_for_hud_mode=lambda mode: 1, find_supported_usb_product=lambda product: product if there() else None,
                            main=lambda **_: None)
  monkeypatch.setattr(sys, 'argv', [])
  module.start(cluster)
  assert times == [pytest.approx(at, abs=.4) for at in switched] and len(kept) == 1


def test_sockets_that_were_left_off_get_their_power_without_the_comma(panel, monkeypatch, tmp_path):
  """The program was ended while they were off, or the hub did not take it (Codex review 8)."""
  from types import SimpleNamespace
  module, now, times = panel.module, [0.], []
  monkeypatch.setattr(module, 'RUN', tmp_path)
  monkeypatch.setattr(module, 'Params', lambda: SimpleNamespace(get_int=lambda key: 1, get_bool=lambda key: False))
  monkeypatch.setattr(module, 'since_nap', lambda woke: {})
  monkeypatch.setattr(module, 'recent', dict)
  monkeypatch.setattr(module, 'woken', lambda: None)
  monkeypatch.setattr(module.time, 'monotonic', lambda: now[0], raising=False)

  class Over(Exception):
    pass

  def sleep(seconds):
    now[0] += seconds
    if now[0] > 60:
      raise Over
  monkeypatch.setattr(module.time, 'sleep', sleep, raising=False)
  left = tmp_path / 'sockets-off'
  left.touch()
  monkeypatch.setattr(module.socket_power, 'LEFT_OFF', left)

  def switch_on():
    times.append(now[0])
    if len(times) == 1:
      raise OSError('gone')
    if len(times) == 3:
      left.unlink()
    return len(times) == 3
  monkeypatch.setattr(module.socket_power, 'switch_on', switch_on)
  with pytest.raises(Over):
    module.start(SimpleNamespace(ClusterHudOutputGateParamReader=lambda: None, warm_up=lambda: None, product_id_for_hud_mode=lambda mode: 1))
  assert times == [pytest.approx(at, abs=.2) for at in (0, 5, 10)]
  del times[1:]
  now[0] = 0.
  left.touch()
  module.keep_on_trying()  # what start() leaves behind while the panel shows something
  assert len(times) == 3 and not left.exists()


def test_a_woken_jetson_goes_by_the_last_word_for_a_while(host, monkeypatch, tmp_path):
  module, now = host.module, host.now
  monkeypatch.setattr(module, 'WOKEN', tmp_path / 'woken')
  boot = [5000.]
  module.time.clock_gettime, module.time.CLOCK_BOOTTIME = lambda clock: boot[0], 7
  assert module.woken() is None
  module.WOKEN.write_text('4999.5')
  assert module.woken() == now[0] - .5 and module.recent() == {}  # It never heard from the comma: nothing to go by yet.
  assert module.woken() is None and module.WOKEN.exists()  # once, but the next program sees it, too
  host.say(ClusterHudDisplayMode=3)
  assert module.recent()
  now[0] += 8000
  boot[0] += 90000  # time asleep counts only here
  assert module.recent() == {}
  module.WOKEN.write_text(repr(boot[0] - 1))
  assert module.woken() == now[0] - 1 and module.recent()['params'] and module.woken() is None
  assert module.Params().get('ClusterHudDisplayMode') is not None
  now[0] += module.HOLD
  assert module.recent() == {}
  module.WOKEN.write_text(repr(boot[0] - 44))
  assert module.woken() == now[0] - 44
  for text in (repr(boot[0] - 46), repr(boot[0] + 5), 'x'):
    module.WOKEN.write_text(text)
    assert module.woken() is None


def test_the_receiver_notes_when_the_data_began_to_come_without_a_gap(monkeypatch, tmp_path):
  from types import SimpleNamespace
  now, noted = [100.], []
  monkeypatch.setattr(link, 'RUN', tmp_path)
  monkeypatch.setattr(link, 'PACKET', tmp_path / 'snapshot')
  monkeypatch.setattr(link.time, 'CLOCK_BOOTTIME', getattr(link.time, 'CLOCK_BOOTTIME', link.time.CLOCK_MONOTONIC), raising=False)
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', lambda *_, **__: SimpleNamespace(send=lambda *_: None, close=lambda: None))

  class Answers(BytesIO):
    def write(self, data):
      sent = link.hud.HEADER.unpack_from((tmp_path / 'snapshot').read_bytes())[0]
      noted.append((sent, float((tmp_path / 'since').read_text())))
      now[0] += waits.pop()
      return super().write(data)
  waits = [0., .1, .5, .49, .2]
  frame = link.SIZE.pack(1) + b'x'
  monkeypatch.setattr(link.time, 'monotonic', lambda: now[0])
  link.receive(BytesIO(frame * 5), Answers())
  monkeypatch.undo()
  assert [(round(sent, 2), round(since, 2)) for sent, since in noted] == [(100., 100.), (100.2, 100.), (100.69, 100.), (101.19, 101.19), (101.29, 101.19)]


def test_a_gap_in_the_data_does_not_end_the_panel_program(host):
  """A packet .5 s late and every new USB setup of the comma did (2026-12-26): the panel was dark for 6 s at best."""
  assert not host.gate.allowed()  # nothing has come yet
  host.say()
  assert host.gate.allowed()
  for wait in (.6, 5., 4.):
    host.now[0] += wait
    assert host.gate.allowed() and host.module.current() == {}  # what the car says is gone at once
  host.now[0] += 1.
  assert not host.gate.allowed() and host.gate.off_reason() == 'no data from the comma for 10 s'
  host.say()
  host.now[0] += .2
  assert host.gate.allowed()


@pytest.mark.parametrize('off', [{'IsOnroad': 0}, {'ClusterHud': 0}, {'ClusterHudOutput': 0}, {'ClusterHudDisplayMode': 0}])
def test_a_word_from_the_comma_turns_the_panel_off_at_once(host, off):
  host.say()
  assert host.gate.allowed()
  host.now[0] += .2
  host.say(**off)
  assert not host.gate.allowed() and host.gate.off_reason() == 'IsOnroad=0'


@pytest.mark.parametrize('answers, sent', [([b'0'], 1), ([b'2', b'2', b'0', b'2'], 3), ([b'2'] * 999, 75)])
def test_turning_the_cluster_off_is_told_to_the_jetson(monkeypatch, answers, sent):
  from types import SimpleNamespace
  now, frames, answers = [100.], [], iter(answers)
  monkeypatch.setattr(link, 'time', SimpleNamespace(monotonic=lambda: now[0], sleep=lambda s: now.__setitem__(0, now[0] + s)))
  vehicle = SimpleNamespace(next_params=200., ready=True)

  def packet():
    assert vehicle.next_params == 0.  # the settings as they are now, not up to a second old
    vehicle.ready = not vehicle.ready
    return None if vehicle.ready else b'frame'
  vehicle.packet = packet
  monkeypatch.setattr(link, 'send_frame', lambda proc, data, limit=0: frames.append(data) or next(answers))
  link.say_off(None, vehicle)
  assert len(frames) in (sent, sent + 1) and now[0] < 101.6


@pytest.mark.parametrize('off', [True, False])
def test_the_managers_sigint_does_not_cut_off_the_last_word(monkeypatch, off):
  import os
  import signal
  from types import SimpleNamespace
  said, on = [], [True]
  monkeypatch.setattr(link, 'stop', link.Stop())
  before = signal.signal(signal.SIGINT, link.stop)
  try:
    def packet():
      said.append('packet')
      on[0] = not off  # the manager has seen the setting already, or the comma restarts
      os.kill(os.getpid(), signal.SIGINT)
      return b'x'
    proc = SimpleNamespace(terminate=lambda: said.append('end'), wait=lambda timeout: None)
    params = SimpleNamespace(get_int=lambda key: 0, get_bool=lambda key: False, put_bool=lambda *a: None)
    monkeypatch.setattr(link.subprocess, 'Popen', lambda *a, **k: proc)
    monkeypatch.setattr(link, 'enabled', lambda params: on[0])
    monkeypatch.setattr(link, 'Vehicle', lambda: SimpleNamespace(packet=packet, close=lambda: said.append('close')))
    monkeypatch.setattr(link, 'send_frame', lambda proc, data, limit=0: b'1')
    monkeypatch.setattr(link, 'say_off', lambda proc, vehicle: said.append('off'))
    link.session([], params)
    assert said == ['packet', *(['off'] if off else []), 'end', 'close'] and link.stop.asked
    with pytest.raises(KeyboardInterrupt):  # nothing to say outside a session
      os.kill(os.getpid(), signal.SIGINT)
  finally:
    signal.signal(signal.SIGINT, before)


def test_a_session_that_ends_because_the_cluster_is_off_says_so(monkeypatch):
  from types import SimpleNamespace
  said, on = [], iter([True, True, False, False])
  proc = SimpleNamespace(terminate=lambda: said.append('end'), wait=lambda timeout: None)
  params = SimpleNamespace(get_int=lambda key: 0, get_bool=lambda key: False, put_bool=lambda *a: None)
  monkeypatch.setattr(link.subprocess, 'Popen', lambda *a, **k: proc)
  monkeypatch.setattr(link, 'enabled', lambda params: next(on))
  monkeypatch.setattr(link, 'Vehicle', lambda: SimpleNamespace(packet=lambda: b'x', close=lambda: said.append('close')))
  monkeypatch.setattr(link, 'send_frame', lambda proc, data, limit=0: said.append(data) or b'1')
  monkeypatch.setattr(link, 'say_off', lambda proc, vehicle: said.append('off'))
  link.session([], params)
  assert said == [b'', b'x', b'x', 'off', 'end', 'close']


GAP = """
import base64, json, sys, time, types
time.CLOCK_BOOTTIME = getattr(time, 'CLOCK_BOOTTIME', time.CLOCK_MONOTONIC)
for name in ('usb', 'usb.core', 'usb.util', 'usb.backend', 'usb.backend.libusb1'):
  module = sys.modules[name] = types.ModuleType(name)
  module.__path__, module.__getattr__ = [], lambda key: type(key, (Exception,), {})
sys.path[:0] = [sys.argv[1], sys.argv[1] + '/tools/jetlink/jetson_v3', sys.argv[1] + '/openpilot/selfdrive/carrot/cluster']
import cluster_host as host
snapshot, clock, began = [None], [0], [None]
host.since = lambda: began[0] if snapshot[0] else None
host.hud.read_snapshot = host.bridge.read_snapshot = lambda: snapshot[0]
cluster = host.configure()
from openpilot.cereal import log
import cluster_layout3 as L3
source = cluster.OpenpilotLiveSource(include_can=False, timeout_ms=0)

def say(stopped=(), **events):
  clock[0] += 1
  now = time.monotonic()
  began[0] = began[0] if snapshot[0] else now
  alive = {name: name in events and name not in stopped for name in host.bridge.SERVICES}
  raw = {name: base64.b64encode(log.Event.new_message(valid=True, logMonoTime=clock[0], **{name: value}).to_bytes()).decode()
         for name, value in events.items()}
  snapshot[0] = now, {'version': 1, 'sent': now, 'params': {}, 'valid': alive, 'alive': alive, 'events': raw,
                      'received': {name: now - 6 * (name in stopped) for name in events}, 'mono': dict.fromkeys(events, clock[0])}
  return show()

def show(source=source):
  state = source.update()
  return [L3.speed_text(state), state.steering_output, L3.cruise_on(state), state.lfa_active, source.parser.car_brand, state.ego_model,
          state.alert and state.alert.alert_type, state.speed_limit_kph, source.onroad_state()]

def gap():
  snapshot[0] = None
  return show()
started = {'deviceState': {'started': True}}
car = lambda speed, on: {'carState': {'vEgo': speed / 3.6, 'vEgoCluster': speed / 3.6, 'vCruise': 80, 'vCruiseCluster': 80,
                                      'cruiseState': {'enabled': on, 'available': True}}}
control = {'controlsState': {'lateralControlState': {'torqueState': {}}}, 'selfdriveState': {'enabled': True, 'active': True},
           'carControl': {'latActive': True, 'longActive': True}, 'carOutput': {'actuatorsOutput': {'torqueOutputCan': 111.}}}
who = {'carParams': {'brand': 'gm', 'carFingerprint': 'CHEVROLET_TRAVERSE'}}
navi = {'carrotNavi': {'schemaVersion': 1, 'generation': 9, 'connected': True, 'sessionId': 'A', 'speed': {
  'meta': {'present': True, 'receivedMonoTimeNanos': time.monotonic_ns()}, 'roadLimitValid': True, 'roadLimitKph': 100}}}
drive = say(**started, **car(79, True), **control, **who, **navi)
# The data is back. Its first packet may be an old one; a second later only the last one counts, as for a new program.
def back(name, **packet):
  seen[name + ' late'] = say(**started, **car(79, True), **control)
  began[0] -= host.SETTLE
  seen[name] = say(**packet)
  new[name] = show(cluster.OpenpilotLiveSource(include_can=False, timeout_ms=0))
  # the next gap is so short that no frame falls into it
  began[0] = time.monotonic()
  seen[name + ' gap'] = show()

seen, new = {'drive': drive, 'gap': gap()}, {}
back('empty')
back('ignition', **started)
back('off', **started, **car(54, False), **who)
back('on', **started, **car(50, True), **control, **who)
back('stopped', stopped=control, **started, **car(50, True), **control, **who)
back('manual', stopped=control, **started, **car(50, True), selfdriveState={'enabled': False}, **who)
back('limit', **started, **car(50, True), **control, **who, navInstruction={'speedLimit': 50 / 3.6})
say()
began[0] -= host.SETTLE
seen |= {'all': say(**started, **car(54, True), **control),
         'released': say(stopped=control, **started, **car(54, False), selfdriveState={'enabled': False}, carControl={'latActive': False}),
         'again': say(**started, **car(54, True), **control)}
known = {'messaging', 'log', 'services', 'sm', 'parser', 'timeout_ms', 'last_state', 'start_t', 'frames', 'params', 'params_memory', '_energy_gauge_label',
         '_max_lateral_accel', '_custom_steer_ratio', '_steer_actuator_delay_param_s', '_show_plot_mode', '_egpu_active', '_next_egpu_param_read_t',
         '_hud_debug_mode', '_live_debug_enabled', '_debug_plot_enabled', '_navi_debug_enabled', '_carrot_navi_media', '_standby_state',
         '_phone_media_reader', 'profile_enabled', '_profile_samples', 'blank'}
print(json.dumps([seen, new, sorted(set(vars(cluster.OpenpilotLiveSource(include_can=False, timeout_ms=0))) - known - set(host.MEMORY))]))
"""


def test_the_real_screen_state_through_a_gap():
  """The program's own live source and message reader, as on the Jetson."""
  root = str(HERE.parents[1])
  done = subprocess.run([sys.executable, '-B', '-c', GAP, root], capture_output=True, text=True, timeout=60)
  assert done.returncode == 0, done.stderr[-2000:]
  seen, new, unknown = json.loads(done.stdout.splitlines()[-1])
  assert not unknown  # a new one is either of the drive (cluster_host.MEMORY) or a setting
  model = seen['drive'][5]
  assert seen['drive'] == ['79', 111., True, True, 'gm', model, None, 100, True]
  for name, value in seen.items():
    if name in ('empty', 'ignition') or name.endswith(('gap', 'late')):
      assert value[:4] == ['--', None, False, None] and not value[6], name
      assert name in ('empty', 'ignition') or value[8] is None, name  # False would end the program as if the ignition were off
  for name, value in new.items():
    assert seen[name][:4] + seen[name][6:] == value[:4] + value[6:], name
  assert seen['off'][:3] == ['54', None, False] and not seen['off'][3]
  assert seen['on'][:4] == ['50', 111., True, True]
  assert seen['limit'][7] == 50 and seen['on'][7] is None  # not the 100 from before
  assert seen['stopped'][6] == 'clusterSelfdriveTimeout'  # openpilot was on as it stopped: take over
  assert not seen['manual'][2]
  assert seen['all'][:4] == seen['again'][:4] == ['54', 111., True, True]
  assert seen['released'][2:4] == [False, False]  # the last message before it stopped counts, however late
  assert {name: value[4:6] for name, value in seen.items()} == dict.fromkeys(seen, ['gm', model])
