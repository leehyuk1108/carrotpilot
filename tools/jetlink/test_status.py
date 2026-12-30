import json

import pytest

from openpilot.common import jetlink_status as status


@pytest.mark.parametrize(('peer', 'expected'), (
  ({'carrot_host': 'jetson'}, 'jetSON'), ({'carrot_host': 'mac'}, 'MAC'),
  ({'backend': 'trt', 'device': 'Orin-sm87'}, 'jetSON'),
  ({'protocol': 2, 'backend': 'ort', 'device': 'coreml-Apple-M1'}, 'MAC'),
  ({'protocol': 2, 'backend': 'ort', 'device': 'ane-Apple_M1_Pro'}, 'MAC'),
  ({'protocol': 3, 'backend': 'ort', 'device': 'ane-Apple_M4'}, 'MAC'),
  ({'protocol': 2, 'backend': 'ort', 'device': 'coreml-Apple_A17_Pro'}, 'Jetlink'),
  ({'backend': 'trt', 'device': 'RTX-sm89'}, 'Jetlink'),
  ({'carrot_host': 'untrusted text'}, 'Jetlink'), ({'carrot_host': []}, 'Jetlink'), (None, 'Jetlink'),
))
def test_host_identity_compatibility(peer, expected):
  assert status.host_label(peer) == expected


def test_phone_label_uses_explicit_transport_not_apple_m_chip_alone():
  ipad = {'protocol': 3, 'backend': 'ort', 'device': 'ane-whole-Apple_M4'}
  android = {'protocol': 3, 'backend': 'litert', 'device': 'gpu-Tensor_G4'}
  assert status.host_label(ipad, 'ios') == 'iOS'
  assert status.host_label(android, 'android') == 'Android'
  assert status.host_label(ipad) == 'MAC'
  assert status.host_label(android) == 'Jetlink'


def test_active_ready_and_expired_host_status(tmp_path, monkeypatch):
  link, model = tmp_path / 'link', tmp_path / 'model'
  monkeypatch.setattr(status, 'LINK_STATUS', link)
  monkeypatch.setattr(status, 'MODEL_STATUS', model)
  monkeypatch.setattr(status.time, 'monotonic', lambda: 10.)
  link.write_text(json.dumps({'updated': 9.9, 'state': 'ready', 'peer': {'carrot_host': 'mac'}}))
  assert status.badge() == ('MAC READY', 'ready')
  model.write_text(json.dumps({'updated': 9.9, 'active': True}))
  assert status.badge() == ('MAC', 'active')
  monkeypatch.setattr(status.time, 'monotonic', lambda: 14.)
  assert status.badge() == ('MAC ERROR', 'error')
  link.write_text('invalid')
  model.write_text('[]')
  assert status.badge() is None


def test_remote_badge_disappears_with_expired_snapshot(monkeypatch):
  import hud
  params = hud.DisplayParams()
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (10., {'external_compute_label': 'jetSON'}))
  assert params.external_compute_label() == 'jetSON'
  monkeypatch.setattr(hud, 'read_snapshot', lambda: None)
  assert params.external_compute_label() == ''


def test_a_sleeping_jetson_is_still_a_jetson(tmp_path, monkeypatch):
  link = tmp_path / 'link'
  monkeypatch.setattr(status, 'LINK_STATUS', link)
  monkeypatch.setattr(status, 'MODEL_STATUS', tmp_path / 'model')
  monkeypatch.setattr(status.time, 'monotonic', lambda: 20.)

  def report(**more):
    link.write_text(json.dumps({'updated': 20., 'transport': 'auto', 'peer': None, **more}))
    return status.web_status()['health'], status.badge()
  health, badge = report(state='waiting', slept=True, preparation={'stage': 'nap'})
  assert (health['label'], health['asleep'], health['severity'], badge) == ('jetSON', True, 'unknown', None)
  health, badge = report(state='connecting', slept=True)  # It wakes up and has not said who it is.
  assert (health['label'], health['severity'], badge) == ('jetSON', 'unknown', ('jetSON 연결 대기', 'loading')) and not health.get('asleep')
  assert report(state='waiting') == (None, None)  # nothing plugged in


def test_unplugged_optional_host_is_quiet_before_model_start_and_recovers_to_ready(tmp_path, monkeypatch):
  link, model = tmp_path / 'link', tmp_path / 'model'
  monkeypatch.setattr(status, 'LINK_STATUS', link)
  monkeypatch.setattr(status, 'MODEL_STATUS', model)
  monkeypatch.setattr(status.time, 'monotonic', lambda: 20.)
  link.write_text(json.dumps({'updated': 20., 'state': 'waiting', 'peer': {'carrot_host': 'jetson'}}))
  assert status.badge() is None
  assert status.diagnostics()['reason'] == 'Host not connected'
  for report in ({'updated': 20., 'active': False, 'error': ''},
                 {'updated': 10., 'active': False}):
    model.write_text(json.dumps(report))
    assert status.badge() is None
  for report in ({'updated': 20., 'active': False, 'error': 'inference timeout'},
                 {'updated': 20., 'active': True}):
    model.write_text(json.dumps(report))
    assert status.badge() == ('jetSON ERROR', 'error')
  model.unlink()
  link.write_text(json.dumps({'updated': 20., 'state': 'ready', 'peer': {'carrot_host': 'jetson'},
                             'telemetry_updated': 20., 'telemetry': {'carrot_health': {'age_s': 0., 'severity': 'ok'}}}))
  assert status.badge() == ('jetSON READY', 'ready')
  monkeypatch.setattr(status.time, 'monotonic', lambda: 24.)
  assert status.badge() == ('jetSON ERROR', 'error')


V3 = {'protocol': 3, 'ssikssik_n16': 1, 'backend': 'trt', 'device': 'Orin-sm87', 'loaded': 'a'}


@pytest.mark.parametrize(('temperature', 'expected', 'severity'), [
  (63.9, ('jetSON', 'active'), 'ok'), (93.9, ('jetSON', 'active'), 'ok'), (94., ('jetSON HOT', 'loading'), 'warning'),
  (99, ('jetSON ERROR', 'error'), 'error'), (0., ('jetSON DATA?', 'loading'), 'unknown'), (None, ('jetSON DATA?', 'loading'), 'unknown'),
  (True, ('jetSON DATA?', 'loading'), 'unknown'), (float('nan'), ('jetSON DATA?', 'loading'), 'unknown'),
])
def test_v3_server_temperature_is_host_health(tmp_path, monkeypatch, temperature, expected, severity):
  monkeypatch.setattr(status, 'LINK_STATUS', tmp_path / 'link')
  monkeypatch.setattr(status, 'MODEL_STATUS', tmp_path / 'model')
  monkeypatch.setattr(status.time, 'monotonic', lambda: 20.)
  link = {'updated': 20., 'state': 'ready', 'transport': 'usb', 'peer': V3, 'telemetry_updated': 19.3,
          'telemetry': {'temp_c': temperature, 'memory_temp_c': 62.7, 'power_w': 14.6}}
  status.LINK_STATUS.write_text(json.dumps(link))
  status.MODEL_STATUS.write_text(json.dumps({'updated': 20., 'active': True}))
  assert status.badge() == expected
  value = status.web_status()['health']
  assert value['severity'] == severity and value['fresh'] == (severity != 'unknown')
  assert value['temp_c'] == (temperature if severity != 'unknown' else None)
  # Old samples and other servers' unnamed readings still cannot vouch for health.
  status.LINK_STATUS.write_text(json.dumps({**link, 'telemetry_updated': 16.}))
  assert status.badge() == ('jetSON DATA?', 'loading')
  status.LINK_STATUS.write_text(json.dumps({**link, 'peer': {'carrot_host': 'jetson', 'protocol': 2}}))
  assert status.badge() == ('jetSON DATA?', 'loading')


def test_a_status_written_while_it_is_read_is_not_from_the_future(tmp_path, monkeypatch):
  """Codex 2026-12-31: a model was then taken for one that is not in use, and loaded anew."""
  clock = iter([10., 10.001, 10.002])
  monkeypatch.setattr(status.time, 'monotonic', lambda: next(clock))
  monkeypatch.setattr(status, '_read', lambda path: {'state': 'ready', 'updated': status.time.monotonic()})
  now, saved, link, model = status._snapshot()
  assert link == saved and link['state'] == 'ready' and model and now == 10.002
