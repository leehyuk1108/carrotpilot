"""ACC display-only integration and payload constraints."""
from io import BytesIO
import json
from types import SimpleNamespace

import pytest
from PIL import Image

from tools.jetlink.jetson_v3 import acc_sender as tx, welcome as nx  # noqa: TID251 - device tools


def test_receipt(monkeypatch, tmp_path):
  monkeypatch.setattr(nx, 'RUNTIME', tmp_path)
  monkeypatch.setattr(tx, 'PARAM', tmp_path)
  for name, val in [('ClusterHud', 1), ('ClusterHudDisplayMode', 3), ('ClusterHudOrientation', 2), ('ClusterHudBrightness', 135)]:
    (tmp_path / name).write_text(str(val))
  assert tx.enabled()
  payload = tx.snapshot('link')
  assert payload['brightness'] == 100 and payload['orientation'] == 2 and payload['ignition'] is None
  monkeypatch.setattr(nx.sys, 'stdin', SimpleNamespace(buffer=BytesIO(json.dumps(payload).encode())))
  nx.receive()
  assert json.loads((tmp_path / 'notice').read_text())['kind'] == 'link'
  (tmp_path / 'ClusterHud').write_text('0')
  assert not tx.enabled()


@pytest.mark.parametrize(('key', 'value'), [('kind','sleep'), ('kind','run'), ('brightness',-1), ('brightness',101),
                                            ('orientation',1), ('epoch',-1), ('ignition',1), ('brightness',True)])
def test_reject_invalid(key, value):
  packet = tx.snapshot('link')
  packet[key] = value
  with pytest.raises(ValueError):
    nx.validate(packet)


def test_portrait(monkeypatch):
  from pathlib import Path
  monkeypatch.setattr(nx, 'HOME', Path(__file__).resolve().parents[2] / 'openpilot/selfdrive/assets/fonts')
  pytest.importorskip('PIL')
  frames = [nx.render(), nx.render(1797869780, False)]
  for frame in frames:
    im = Image.open(BytesIO(frame))
    assert im.size == (462, 1920) and im.format == 'JPEG'
    assert im.getextrema()[0][1] > 200 and len(frame) < 256000
  assert frames[0] != frames[1]


def test_skip_replaced_cable(monkeypatch):
  monkeypatch.setattr(tx.v3_usb.net, 'cable', lambda: ('usb1', ['192.168.60.2']))
  monkeypatch.setattr(tx.v3_usb, 'connect', lambda *a, **kw: ('192.168.60.2', ['ssh']))
  monkeypatch.setattr(tx, 'link', lambda: ('usb1','2','6'))
  monkeypatch.setattr(tx.subprocess, 'run', lambda *a, **kw: pytest.fail('device changed'))
  assert not tx.notify('link', ('usb1','2','5'))


def test_door_baseline(tmp_path):
  source = tmp_path / 'event'
  source.write_bytes(b'1')
  reader = tx.DoorWake(source)
  assert not reader.poll(offroad=True)
  source.write_bytes(b'0')
  assert not reader.poll(offroad=True)
  source.write_bytes(b'1')
  assert reader.poll(offroad=True)
  assert not reader.poll(offroad=True)


def test_display_order():
  from unittest.mock import Mock  # noqa: TID251 - isolated USB test double
  screen = nx.Display.__new__(nx.Display)
  screen.panel = Mock(dev=None, _frame_error_count=0)
  screen.send(b'frame', 2, 25)
  assert [m[0] for m in screen.panel.method_calls] == ['_connect_device','_initialize_device','set_orientation','send_jpeg','set_brightness']
  screen.panel._frame_error_count = 1
  with pytest.raises(RuntimeError):
    screen.send(b'frame2', 2, 25)
  assert screen.panel.set_brightness.call_count == 1
