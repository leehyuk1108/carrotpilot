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
