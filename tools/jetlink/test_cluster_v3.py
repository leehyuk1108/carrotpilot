from io import BytesIO
import json
from pathlib import Path
import subprocess
import sys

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


HOLD = """import sys
from pathlib import Path
import subprocess
sys.path.insert(0, sys.argv[1])
import cluster_link as link
link.RUN, link.PACKET = Path(sys.argv[2]), Path(sys.argv[2]) / 'snapshot'
link.SILENT, link.STARTING = float(sys.argv[3]), float(sys.argv[4])
link.time.CLOCK_BOOTTIME = getattr(link.time, 'CLOCK_BOOTTIME', link.time.CLOCK_MONOTONIC)  # not on a Mac
link.hud_navi.HostForwarder = type('Forwarder', (), dict(send=lambda *_: None, close=lambda *_: None))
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
  monkeypatch.setitem(sys.modules, 'cluster_screens', SimpleNamespace())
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
  (tmp_path / 'boot-seen').touch()
  (tmp_path / 'WOKEN').touch()
  values = {'ClusterHud': 1, 'ClusterHudDisplayMode': 3, 'ClusterHudFps': 30}
  monkeypatch.setattr(module, 'Params', lambda: SimpleNamespace(get_int=lambda key: values.get(key, 0), get_bool=lambda key: False))
  doors, now = iter(doors), [100.]
  monkeypatch.setattr(module, 'current', lambda: {} if (door := next(doors)) is None else {'door': door})
  monkeypatch.setattr(module, 'recent', dict)
  monkeypatch.setattr(module.time, 'monotonic', lambda: now[0], raising=False)
  told = iter([woken])
  monkeypatch.setattr(module, 'woken', lambda: next(told, False))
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


def test_a_woken_jetson_goes_by_the_last_word_for_a_while(host, monkeypatch, tmp_path):
  module, now = host.module, host.now
  monkeypatch.setattr(module, 'WOKEN', tmp_path / 'woken')
  boot = [5000.]
  module.time.clock_gettime, module.time.CLOCK_BOOTTIME = lambda clock: boot[0], 7
  assert not module.woken()
  module.WOKEN.write_text('4999.5')
  assert module.woken() and not module.WOKEN.exists() and module.recent() == {}  # It never heard from the comma: nothing to go by yet.
  host.say(ClusterHudDisplayMode=3)
  assert module.recent()
  now[0] += 8000
  boot[0] += 90000  # time asleep counts only here
  assert module.recent() == {}
  module.WOKEN.write_text(repr(boot[0] - 1))
  assert module.woken() and module.recent()['params'] and not module.woken()
  assert module.Params().get('ClusterHudDisplayMode') is not None
  now[0] += module.HOLD
  assert module.recent() == {}
  for text in (repr(boot[0] - 6), repr(boot[0] + 5), 'x'):
    module.WOKEN.write_text(text)
    assert not module.woken()


def test_the_receiver_notes_when_the_data_began_to_come_without_a_gap(monkeypatch, tmp_path):
  from types import SimpleNamespace
  now, noted = [100.], []
  monkeypatch.setattr(link, 'RUN', tmp_path)
  monkeypatch.setattr(link, 'PACKET', tmp_path / 'snapshot')
  monkeypatch.setattr(link.time, 'CLOCK_BOOTTIME', getattr(link.time, 'CLOCK_BOOTTIME', link.time.CLOCK_MONOTONIC), raising=False)
  monkeypatch.setattr(link.hud_navi, 'HostForwarder', lambda: SimpleNamespace(send=lambda *_: None, close=lambda: None))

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


@pytest.mark.parametrize('answers, sent', [([b'0'], 1), ([b'2', b'2', b'0', b'2'], 3), ([b'2'] * 999, 100)])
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
  monkeypatch.setattr(link, 'send_frame', lambda proc, data: frames.append(data) or next(answers))
  link.say_off(None, vehicle)
  assert len(frames) in (sent, sent + 1) and now[0] < 102.1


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
    monkeypatch.setattr(link, 'send_frame', lambda proc, data: b'1')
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
  monkeypatch.setattr(link, 'send_frame', lambda proc, data: said.append(data) or b'1')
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
