import base64
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import hud_protocol as p
from hud_camera import preview_nv12, WIDTH, HEIGHT


def test_preview_preserves_full_camera_field_and_uv_order():
  width, height, stride = WIDTH * 2, HEIGHT * 2, WIDTH * 2 + 16
  y = np.arange(height * stride, dtype=np.uint8).reshape(height, stride)
  uv = np.zeros((height // 2, stride), np.uint8)
  uv[:, 0::2] = 71
  uv[:, 1::2] = 183
  frame = SimpleNamespace(width=width, height=height, stride=stride, uv_offset=height * stride,
                          data=y.tobytes() + uv.tobytes() + b'padding beyond NV12 planes')
  out = np.frombuffer(preview_nv12(frame), np.uint8)
  np.testing.assert_array_equal(out[:WIDTH * HEIGHT].reshape(HEIGHT, WIDTH), y[::2, :width:2])
  assert np.all(out[WIDTH * HEIGHT::2] == 71)
  assert np.all(out[WIDTH * HEIGHT + 1::2] == 183)


def test_stale_and_oversized_display_data_are_not_shown(tmp_path, monkeypatch):
  path = tmp_path / 'hud'
  monkeypatch.setattr(p, 'HUD_PACKET', path)
  monkeypatch.setattr(p.time, 'monotonic', lambda: 10.)
  for data in (p.HEADER.pack(9.) + b'{"version":1}', b'x' * (p.MAX_HUD_BYTES + 20), b'bad'):
    path.write_bytes(data)
    monkeypatch.setattr(p, '_next_snapshot_read', 0.)
    assert p.read_snapshot() is None
  path.write_bytes(p.HEADER.pack(9.9) + json.dumps({'version':1, 'params':{}}).encode())
  monkeypatch.setattr(p, '_next_snapshot_read', 0.)
  assert p.read_snapshot()[1]['version'] == 1


def test_publisher_does_not_replay_stale_or_duplicate_snapshots(tmp_path, monkeypatch):
  publisher = object.__new__(p.Publisher)
  publisher.path = tmp_path / 'publisher'
  publisher.last_sent = 0.
  monkeypatch.setattr(p.time, 'monotonic', lambda: 10.)
  assert publisher.packet() is None
  publisher.path.write_bytes(p.HEADER.pack(9.9) + b'latest')
  assert publisher.packet() == b'latest'
  assert publisher.packet() is None
  publisher.path.write_bytes(p.HEADER.pack(8.) + b'stale')
  assert publisher.packet() is None
  publisher.path.write_bytes(p.HEADER.pack(9.99) + b'x' * (96 * 1024 + 1))
  assert publisher.packet() is None


def test_drive_start_is_moved_to_the_clock_of_the_jetson(monkeypatch):
  from openpilot.cereal import log
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  event = log.Event.new_message(deviceState={'started': True, 'startedMonoTime': int(4990e9)})
  value = {'sent': 5000., 'valid': {'deviceState': True}, 'alive': {'deviceState': True}, 'received': {'deviceState': 5000.},
           'mono': {'deviceState': int(5000e9)}, 'events': {'deviceState': base64.b64encode(event.to_bytes()).decode()}}
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (1500., value))  # The Jetson booted 3500 s after the comma.
  sm = hud.RemoteSubMaster(['deviceState'])
  sm.update()
  assert sm['deviceState'].startedMonoTime == int(1490e9)
  assert sm.logMonoTime['deviceState'] == int(1500e9)
  assert p.clock.shift == -3500.  # the camera's pictures go by it (hud_road.py)


def test_the_front_cameras_objects_come_along(monkeypatch):
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  empty = {'valid': {}, 'alive': {}, 'received': {}, 'mono': {}, 'events': {}}
  good, now, old = '00' * 7 + 'ff', int(9.95e9), int(9.9e9)
  told = [[0x421, good, now], [0x422, 'zz', now], [0x423, '00', now], 3, [0x424, good, 1e999], [True, good, now], [0x140, good, now], [-1, good, now],
          [0x425, good, int(8.9e9)], [0x426, good, int(11.2e9)], [0x441, good, 10 ** 400], [0x421, '11' * 8, old]]
  snapshot = [(10., {'sent': 10., **empty, 'gm_camera': told})]
  monkeypatch.setattr(hud, 'read_snapshot', lambda: snapshot[0])
  sm = hud.RemoteSubMaster(['carState'])
  assert sm.gm_camera_frames() == []
  sm.update()
  assert sm.gm_camera_frames() == [(0x421, bytes(7) + b'\xff', now)]
  told.reverse()                                    # in whatever order: the newest one counts
  snapshot[0] = 10.1, dict(snapshot[0][1])
  sm.update()
  assert sm.gm_camera_frames() == [(0x421, bytes(7) + b'\xff', now)]
  for other in (None, (11., {'sent': None}), (12., {'sent': 12., **empty}), (13., {'sent': 13., **empty, 'gm_camera': 'no'})):
    sm.objects, snapshot[0] = [1], other
    sm.update()
    assert sm.gm_camera_frames() == []


def test_the_front_cameras_addresses_are_those_of_the_cluster(monkeypatch):
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  monkeypatch.syspath_prepend(str(hud.ROOT / 'openpilot/selfdrive/carrot/cluster'))
  from cluster_gm_camera import GM_CAMERA_OBJECT_ADDRS
  assert hud.GM_CAMERA == GM_CAMERA_OBJECT_ADDRS


@pytest.mark.parametrize('name,time', [('sent', 1e300), ('sent', 10 ** 350), ('sent', -5.), ('mono', 10 ** 350), ('mono', -1), ('received', 1e200)])
def test_a_time_that_is_none_stops_only_its_own_service(monkeypatch, capsys, name, time):
  from openpilot.cereal import log
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  names = {'modelV2': True, 'carState': True}
  events = {'carState': {'vEgo': 12.}, 'modelV2': {}}
  value = {'sent': 10., 'valid': names, 'alive': names, 'received': dict.fromkeys(names, 10.), 'mono': dict.fromkeys(names, int(10e9)),
           'events': {k: base64.b64encode(log.Event.new_message(**{k: v}).to_bytes()).decode() for k, v in events.items()}}
  if name == 'sent':
    value['sent'] = time
  else:
    value[name]['modelV2'] = time
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (20., value))
  clock = p.Clock()
  monkeypatch.setattr(hud, 'clock', clock)
  sm = hud.RemoteSubMaster(['modelV2', 'carState'])
  sm.update()
  if name == 'sent':
    assert clock.shift is None and not any(sm.alive.values())
  else:
    assert clock.shift == 10. and not sm.alive['modelV2'] and sm.alive['carState'] and sm['carState'].vEgo == 12


def test_after_a_gap_only_what_the_comma_still_says_is_there(monkeypatch):
  from openpilot.cereal import log
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools

  def packet(received, **events):
    names = {'carState': 'carState' in events, 'carOutput': 'carOutput' in events}
    raw = {name: base64.b64encode(log.Event.new_message(**{name: value}).to_bytes()).decode() for name, value in events.items()}
    return received, {'sent': received, 'valid': names, 'alive': names, 'received': dict.fromkeys(events, received),
                      'mono': dict.fromkeys(events, int(7e9)), 'events': raw}
  told = packet(10., carState={'vEgo': 22.}, carOutput={'actuatorsOutput': {'torque': .5}})
  snapshot = [told]
  monkeypatch.setattr(hud, 'read_snapshot', lambda: snapshot[0])
  sm = hud.RemoteSubMaster(['carState', 'carOutput'])
  sm.update()
  assert sm['carOutput'].actuatorsOutput.torque == .5
  snapshot[0] = None
  sm.update()
  sm.forget()
  assert not any(sm.alive.values()) and sm['carOutput'].actuatorsOutput.torque == sm['carState'].vEgo == 0
  snapshot[0] = packet(12., carState={'vEgo': 15.})  # a new connection, which has not heard carOutput yet
  sm.update()
  assert sm['carState'].vEgo == 15 and sm.updated['carState'] and sm['carOutput'].actuatorsOutput.torque == 0
  sm.forget()
  snapshot[0] = told  # the same connection only late: its packet has the messages from before as well
  sm.update()
  assert sm['carState'].vEgo == 22 and sm['carOutput'].actuatorsOutput.torque == .5


def test_the_junctions_go_first_when_there_is_too_much_to_send(monkeypatch):
  """They are for the drawing alone; the car's data are not."""
  monkeypatch.setattr(p, 'SERVICES', ())
  monkeypatch.setitem(sys.modules, 'openpilot.common.jetlink_status', SimpleNamespace(badge=lambda: None))
  empty = SimpleNamespace(read=lambda: None, rhythm=lambda: None, address=lambda: '', encode=lambda media: None)
  sm = SimpleNamespace(update=lambda timeout: None, recv_time={}, logMonoTime={}, valid={}, alive={})

  class Builder(p.SnapshotBuilder):
    keys, limit, junctions, objects = (), 4000, 0, 0

    def __init__(self):
      self.sm, self.cached, self.settings, self.host_release = sm, {'navRoute': 'n' * 1000, 'carState': 'c' * 1000}, {}, None
      self.next_params = self.next_send = 0.
      self.network = self.phone_media = self.phone_encoder = self.lamps = self.rear = empty

    def camera_previews(self):
      return {'road': 'r' * 500}

    def extend(self, record):
      record['junctions'] = {'t': 1., 'at': [[50., [[1.57, 9., 2]], 0.]] * self.junctions}
      record['gm_camera'] = [[0x421, '00' * 8, 7]] * self.objects

  for junctions, objects, left in ((1, 1, (True, True)), (500, 1, (False, True)), (1, 500, (False, False))):
    builder = Builder()
    builder.junctions, builder.objects = junctions, objects
    record = json.loads(builder.packet())
    assert ('junctions' in record, 'gm_camera' in record) == left and set(record['events']) == {'navRoute', 'carState'} and record['cameras']

  monkeypatch.setattr(p.time, 'monotonic', lambda: 100.)       # else the time itself may be longer than that before
  full = Builder()
  full.extend = lambda record: None
  size = len(full.packet())
  for limit in range(size, size + 60):              # and nothing of them is left that would push the car's data out
    builder = Builder()
    builder.limit = limit
    record = json.loads(builder.packet())
    assert set(record['events']) == {'navRoute', 'carState'} and record['cameras']


@pytest.mark.parametrize('broken', [{'sent': None}, {'sent': 'now'}, {'sent': 1e999}, {'valid': 3}, {'alive': None}, {'events': []}, {'mono': 'x'},
                                    {'received': [1.]}])
def test_a_broken_snapshot_is_none_of_the_cars(monkeypatch, capsys, broken):
  import time
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  value = {'sent': 1., 'valid': {'carState': True}, 'alive': {'carState': True}, 'received': {'carState': 1.}, 'mono': {'carState': 5}, 'events': {}}
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (time.monotonic(), {**value, **broken}))
  monkeypatch.setattr(hud, 'clock', SimpleNamespace(shift=0., heard=lambda shift: None))
  sm = hud.RemoteSubMaster(['carState'])
  for _ in range(3):
    sm.update()
  assert not sm.alive['carState'] and not sm.valid['carState'] and capsys.readouterr().err.count('snapshot') == 1


@pytest.mark.parametrize('name, odd', [('received', 'x'), ('received', None), ('mono', 1e999), ('mono', [5])])
def test_a_broken_time_of_one_service_is_not_that_of_the_others(monkeypatch, name, odd):
  import time
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  both = {'carState': True, 'modelV2': True}
  value = {'sent': 1., 'valid': both, 'alive': both, 'received': {'carState': 1., 'modelV2': 1.}, 'mono': {'carState': 5, 'modelV2': 5}, 'events': {}}
  value[name] = {**value[name], 'modelV2': odd}
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (time.monotonic(), value))
  monkeypatch.setattr(hud, 'clock', SimpleNamespace(shift=0., heard=lambda shift: None))
  sm = hud.RemoteSubMaster(['modelV2', 'carState'])
  sm.update()
  assert sm.alive['carState'] and sm.valid['carState'] and not sm.alive['modelV2'] and not sm.valid['modelV2']


@pytest.mark.parametrize('ahead', [0., 10., -10., 3500., -3500.])
@pytest.mark.parametrize('seconds', [15, 0])
def test_a_light_that_the_navigation_tells_of_is_as_old_as_by_the_commas_clock(monkeypatch, ahead, seconds):
  """The panel at the Jetson takes it for as new as the comma does (cluster_live._navigation_signal), whatever its own clock shows."""
  from openpilot.cereal import log
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  monkeypatch.syspath_prepend(str(hud.ROOT / 'openpilot/selfdrive/carrot/cluster'))
  from cluster_live import OpenpilotLiveSource
  names = ['carrotMan', 'carrotNavi', 'longitudinalPlan']
  snapshot = [None]

  def comma(sent, way, told):
    light = {'meta': {'present': True, 'receivedMonoTimeNanos': round(told * 1e9)}, 'visible': True, 'distanceM': 50,
             'redValid': True, 'redOn': True, 'redRemainSec': seconds}
    says = {'carrotMan': {'externalNavigationSource': 'network', 'externalNavigationActive': True},
            'carrotNavi': {'schemaVersion': 1, 'connected': True, 'trafficSignal': light}, 'longitudinalPlan': {'trafficState': 2, 'signalObservationColor': 2}}
    snapshot[0] = sent + ahead + way, {
      'sent': sent, 'valid': dict.fromkeys(names, True), 'alive': dict.fromkeys(names, True), 'received': dict.fromkeys(names, sent - .01),
      'mono': dict.fromkeys(names, round((sent - .02) * 1e9)),
      'events': {k: base64.b64encode(log.Event.new_message(logMonoTime=round((sent - .02) * 1e9), **{k: v}).to_bytes()).decode() for k, v in says.items()}}
  monkeypatch.setattr(hud, 'read_snapshot', lambda: snapshot[0])
  monkeypatch.setattr(hud, 'clock', p.Clock())
  live = object.__new__(OpenpilotLiveSource)
  live.sm, live.params_memory, live._nav_signal, live._next_signal_read = hud.RemoteSubMaster(names), None, None, 0.
  live.road_marks_mode, times = True, set()
  for k, way in enumerate((.03, .005, .08, .01, .04)):                    # each of them some other time on its way
    comma(5000. + k * .1, way, 4999.9)
    live.sm.update()
    now = snapshot[0][0] + .01
    signal = live._navigation_signal(live.sm['carrotMan'], live.sm['carrotNavi'], True, now)
    assert signal is not None and signal.lamp == 'red' and signal.remaining(now) == seconds
    times.add(signal.said_at)
  assert len(times) == 1 and times.pop() == pytest.approx(4999.9)          # by which it is told from what was said before and after it
  comma(5002.45, .02, 4999.9)
  live.sm.update()
  assert live._navigation_signal(live.sm['carrotMan'], live.sm['carrotNavi'], True, snapshot[0][0]) is None


@pytest.mark.parametrize('ahead', [0., 10., -10., 3500., -3500.])
def test_the_light_of_the_phone_is_shown_at_the_jetson_as_at_the_comma(monkeypatch, ahead):
  """The comma sends what the phone said as it is (jetson_v3/cluster_link.phone_light), with the time by its own clock."""
  from openpilot.cereal import log
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  monkeypatch.syspath_prepend(str(hud.ROOT / 'openpilot/selfdrive/carrot/cluster'))
  from cluster_live import OpenpilotLiveSource
  names, snapshot, now = ['carrotMan', 'longitudinalPlan'], [None], [0.]

  def comma(sent, way, light):
    says = {'carrotMan': {'externalNavigationSource': 'navdy', 'externalNavigationActive': True}, 'longitudinalPlan': {}}
    snapshot[0] = sent + ahead + way, {
      'sent': sent, 'valid': dict.fromkeys(names, True), 'alive': dict.fromkeys(names, True), 'received': dict.fromkeys(names, sent - .01),
      'mono': dict.fromkeys(names, round((sent - .02) * 1e9)),
      'params': {'TrafficLight': base64.b64encode(json.dumps(light).encode()).decode()} if light else {},
      'events': {k: base64.b64encode(log.Event.new_message(logMonoTime=round((sent - .02) * 1e9), **{k: v}).to_bytes()).decode() for k, v in says.items()}}
    now[0] = snapshot[0][0] + .01
    live.sm.update()
    return live._navigation_signal(live.sm['carrotMan'], None, False, now[0])
  monkeypatch.setattr(hud, 'read_snapshot', lambda: snapshot[0])
  monkeypatch.setattr(hud, 'clock', p.Clock())
  monkeypatch.setattr(hud.time, 'monotonic', lambda: now[0] or 5000. + ahead)
  live = object.__new__(OpenpilotLiveSource)
  live.sm, live.params_memory, live._nav_signal, live._next_signal_read = hud.RemoteSubMaster(names), hud.DisplayParams('/dev/shm/params'), None, 0.
  live.params_memory.next_read = live._next_signal_read = -1e9
  for k, way in enumerate((.03, .005, .08, .01, .04)):
    signal = comma(5000. + k * .2, way, {'source': 'navdy', 'lamp': 'left', 'remain': 20, 'distance': 40, 'ts': 5000.})
  assert signal.lamp == 'left' and signal.remaining(now[0]) == 20 and signal.said_at == 5000.
  assert comma(5001.5, .01, {'source': 'navdy', 'lamp': 'left', 'remain': 20, 'distance': 40, 'ts': 5000.}).remaining(now[0]) == 19
  assert comma(5001.8, .01, None) is None                                   # it is gone at the comma
  assert comma(5002., .01, {'source': 'navdy', 'lamp': 'red', 'remain': 9, 'ts': 5002.}).lamp == 'red'
  assert comma(5005., .01, {'source': 'navdy', 'lamp': 'red', 'remain': 9, 'ts': 5002.}) is None       # nobody has told of it for 3 s


@pytest.mark.parametrize('ahead', [0., .4, -.4, 40., -40., 9000., -9000.])
def test_what_the_navigation_tells_lasts_as_long_as_at_the_comma(monkeypatch, ahead):
  """A comma that has started again while the Jetson went on: its clock is far behind. The next turn is shown all the same, and goes
  when the navigation has told nothing of it for 6 s, also while the rest of what it says goes on."""
  from openpilot.cereal import log
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  monkeypatch.syspath_prepend(str(hud.ROOT / 'openpilot/selfdrive/carrot/cluster'))
  import cluster_live
  snapshot, now = [None], [0.]

  def comma(sent, way, told, generation):
    turn = {'meta': {'present': True, 'sequence': 3, 'receivedMonoTimeNanos': round(told * 1e9)}, 'distanceM': 120, 'mainText': 'A'}
    says = {'schemaVersion': 1, 'connected': True, 'generation': generation, 'guidanceCurrent': turn}
    event = log.Event.new_message(logMonoTime=round((sent - .02) * 1e9), carrotNavi=says)
    snapshot[0] = sent + ahead + way, {'sent': sent, 'valid': {'carrotNavi': True}, 'alive': {'carrotNavi': True}, 'received': {'carrotNavi': sent - .01},
                                       'mono': {'carrotNavi': round((sent - .02) * 1e9)}, 'events': {'carrotNavi': base64.b64encode(event.to_bytes()).decode()}}
    now[0] = snapshot[0][0] + .01
    live.sm.update()
    live._update_carrot_navi(live.sm['carrotNavi'])
    return live._current_carrot_navi(now[0])
  monkeypatch.setattr(hud, 'read_snapshot', lambda: snapshot[0])
  monkeypatch.setattr(hud, 'clock', p.Clock())
  monkeypatch.setattr(cluster_live.time, 'monotonic', lambda: now[0])
  live = object.__new__(cluster_live.OpenpilotLiveSource)
  live.sm, live._carrot_navi, live._carrot_navi_generation, live._carrot_navi_next_expiry_s = hud.RemoteSubMaster(['carrotNavi']), None, -1, 0.
  shown = {round(k * .5, 1): comma(10000. + k * .5, .005 + .03 * (k % 2), 9999.9, k) for k in range(15)}
  assert all(shown[t] is not None and shown[t].current is not None and shown[t].current.distance_m == 120 for t in shown if t < 5.5)
  assert all(shown[t] is None or shown[t].current is None for t in shown if t > 6.4)
  # it goes at the same time as at the comma
  live._carrot_navi, live._carrot_navi_generation = None, -1
  comma(11000., .005, 11000., 99)
  assert live._current_carrot_navi(11000. + ahead + 5.98).current is not None
  assert live._current_carrot_navi(11000. + ahead + 6.05) is None
  # also when the first packet was slow
  live._carrot_navi, live._carrot_navi_generation, live._carrot_navi_ahead = None, -1, None
  monkeypatch.setattr(hud, 'clock', p.Clock())
  comma(12000., .35, 12000., 100)
  comma(12001., .005, 12001., 101)
  assert live._current_carrot_navi(12001. + ahead + 6.05) is None


def test_a_link_that_gets_slower_does_not_keep_a_light_on(monkeypatch):
  from openpilot.cereal import log
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  monkeypatch.syspath_prepend(str(hud.ROOT / 'openpilot/selfdrive/carrot/cluster'))
  from cluster_live import OpenpilotLiveSource
  light = {'meta': {'present': True, 'receivedMonoTimeNanos': round(99.95e9)}, 'visible': True, 'distanceM': 50, 'greenValid': True, 'greenOn': True}
  says = {'carrotMan': {'externalNavigationSource': 'network', 'externalNavigationActive': True},
          'carrotNavi': {'schemaVersion': 1, 'connected': True, 'trafficSignal': light}, 'longitudinalPlan': {'trafficState': 2}}
  snapshot, lit = [None], []
  monkeypatch.setattr(hud, 'read_snapshot', lambda: snapshot[0])
  monkeypatch.setattr(hud, 'clock', p.Clock())
  live = object.__new__(OpenpilotLiveSource)
  live.sm, live.params_memory, live._nav_signal, live._next_signal_read, live.road_marks_mode = hud.RemoteSubMaster(list(says)), None, None, 0., True
  for k in range(40):
    sent, way = 100. + k * .1, min(.01 + k * .05, .7)
    snapshot[0] = sent + 10 + way, {
      'sent': sent, 'valid': dict.fromkeys(says, True), 'alive': dict.fromkeys(says, True),
      'received': dict.fromkeys(says, sent - .01), 'mono': dict.fromkeys(says, round(sent * 1e9)),
      'events': {n: base64.b64encode(log.Event.new_message(logMonoTime=round(sent * 1e9), **{n: v}).to_bytes()).decode() for n, v in says.items()}}
    live.sm.update()
    now = sent + 10 + way
    lit.append((now - 109.96, live._navigation_signal(live.sm['carrotMan'], live.sm['carrotNavi'], True, now) is not None))
  assert all(on == (age < 2.5) for age, on in lit if abs(age - 2.5) > .02) and any(age > 3 for age, _ in lit)
