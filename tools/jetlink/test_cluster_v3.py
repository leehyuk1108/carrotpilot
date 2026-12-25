from io import BytesIO
import json
from pathlib import Path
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
