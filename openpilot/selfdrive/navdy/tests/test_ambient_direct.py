"""AmbientDirect's BLE side against a fake BlueZ: the HUD's v154 delivery rules (one write at a time, FF to module
frames, reconnect on a negative reply or an unanswered OFF) and the name/address choice of the module."""
import json
import queue
import threading
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.navdy import ambient_direct
from openpilot.selfdrive.navdy.ambient_direct import (ADAPTER, DEVICE, GATT_CHAR, GATT_SERVICE, NOTIFY_UUID, SERVICES,
                                                      WRITE_UUID, AmbientDirect, CameraBrightness, answers, auto_brightness,
                                                      response)
from openpilot.selfdrive.navdy.ambient_scene import ACK, OFF, ORANGE, START, brightness_packet, color_packet, packet

ADDRESS = '02:00:5E:10:00:AA'   # locally administered, not a real module
DEV = '/org/bluez/hci0/dev_02_00_5E_10_00_AA'
WRITE = DEV + '/service0010/char0011'
NOTIFY = DEV + '/service0010/char0013'
DRIVE = {'displayPower': 'onroad', 'onroad': True, 'gear': 'drive', 'doorOpen': False, 'vEgoKph': 40.0}
LOOKALIKE = '02:00:5E:10:00:CC'   # a stronger device whose name passes the filter, without the module's service
LOOKALIKE_DEV = '/org/bluez/hci0/dev_02_00_5E_10_00_CC'
STATUS = packet(0x7c, [0x01, 0x00])   # a module status frame (2E 7C ...)


class FakeBus:
  """BlueZ with one Pocket Link module; `reply(packet)` gives the module's notifications for each write."""
  def __init__(self, world):
    self.world = world
    self.queue = None
    world.buses.append(self)

  def objects(self):
    objects = {'/org/bluez/hci0': {ADAPTER: {'Powered': self.world.powered}}}
    if self.world.lookalike:
      objects[LOOKALIKE_DEV] = {DEVICE: {'Address': LOOKALIKE, 'Name': 'Pocket Lamp', 'RSSI': -40}}
    if self.world.visible:
      objects[DEV] = {DEVICE: {'Address': ADDRESS, 'Name': self.world.name, 'RSSI': -60}}
      objects[DEV + '/service0010'] = {GATT_SERVICE: {'UUID': SERVICES[0]}}
      objects[WRITE] = {GATT_CHAR: {'UUID': WRITE_UUID, 'Service': DEV + '/service0010', 'Flags': list(self.world.flags)}}
      objects[NOTIFY] = {GATT_CHAR: {'UUID': NOTIFY_UUID, 'Service': DEV + '/service0010', 'Flags': ['notify']}}
    return objects

  def call(self, path, interface, method, signature=None, body=(), timeout=None):
    self.world.calls.append(method)
    self.world.timeouts.append((method, timeout))
    if method == 'StartDiscovery':
      self.world.visible = True
    elif method == 'Connect':
      self.world.connects.append(path)
      gate, self.world.gate = self.world.gate, None
      if gate is not None:
        gate.wait(5)   # a slow connection attempt
      self.world.connected.add(path)
    elif method == 'Disconnect':
      self.world.trace.append(('disconnect', None))
      time.sleep(self.world.slow_cleanup)
      self.world.connected.discard(path)
      self.world.disconnects.append(path)
    elif method == 'WriteValue':
      value, options = body
      if self.world.slow_write:
        delay = self.world.slow_write(bytes(value))   # BlueZ slow to answer the write
        if timeout is not None and delay > timeout:
          time.sleep(timeout)
          raise TimeoutError('WriteValue')   # as jeepney does
        time.sleep(delay)
      self.world.trace.append(('write', bytes(value)))
      self.world.writes.append((bytes(value), options['type'][1]))
      for note in self.world.reply(bytes(value)):
        self.queue.put((NOTIFY, GATT_CHAR, {'Value': note}))
      if self.world.drop_after_off and bytes(value) == OFF:
        self.world.connected.discard(DEV)
        self.queue.put((DEV, DEVICE, {'Connected': False}))
    return ()

  def get(self, path, interface, name):
    connected = path in self.world.connected
    return {'Connected': connected, 'ServicesResolved': connected and self.world.resolves,
            'Notifying': self.world.notifying}[name]

  def subscribe(self, device):
    assert device == DEV
    self.queue = queue.Queue()
    return NS(queue=self.queue, close=lambda: None)

  @staticmethod
  def signal(message):
    return message

  def close(self):
    self.world.closed += 1


def world(**changes):
  values = {'notifying': True, 'powered': True, 'visible': True, 'name': 'Pocket Link CTH2-12',
            'flags': ('read', 'write-without-response', 'write'), 'connected': set(), 'calls': [], 'writes': [],
            'buses': [], 'closed': 0, 'logs': [], 'reply': lambda value: [] if value == ACK else [ACK],
            'lookalike': False, 'resolves': True, 'drop_after_off': False, 'disconnects': [], 'connects': [],
            'gate': None, 'slow_cleanup': 0.0, 'timeouts': [], 'slow_write': None, 'trace': []}
  values.update(changes)
  return NS(**values)


def wait_for(condition, timeout=4.0):
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    if condition():
      return True
    time.sleep(0.01)
  return False


@pytest.fixture
def make(tmp_path, monkeypatch):
  monkeypatch.setattr(ambient_direct, 'RETRY_S', (0.05,))
  monkeypatch.setattr(ambient_direct, 'OFF_REPLY_S', 0.2)
  made = []

  def build(w, **kwargs):
    kwargs.setdefault('link_lock', threading.Lock())   # each test its own module, unless it shares one on purpose
    direct = AmbientDirect(config=tmp_path / 'ambient.json', profile_path=tmp_path / 'profile.json',
                           bus_factory=lambda: FakeBus(w), log=lambda kind, **fields: w.logs.append((kind, fields)),
                           **kwargs)
    made.append(direct)
    return direct
  yield build
  for direct in made:
    direct.stop_event.set()
    direct.retry_wake.set()


def written(w):
  return [value for value, _ in w.writes]


def test_reply_parsing_follows_the_hud():
  assert response(ACK) == ACK and response(STATUS) == STATUS and response(ACK + STATUS) == STATUS
  assert response(STATUS[:-1] + bytes([STATUS[-1] ^ 1])) is None, 'bad checksum'
  assert response(b'\x2e\x7c\x05\x00') is None, 'length does not match'
  assert answers(ACK, OFF) and answers(packet(0x8d, [0x00, 0x00]), OFF) and not answers(packet(0x8d, [0x01]), OFF)


def test_auto_brightness_from_the_car_then_the_sun():
  noon, midnight = 1_796_785_200, 1_796_752_800   # 2026-12-09 12:00 and 03:00 KST
  assert auto_brightness(True, noon) == 2 and auto_brightness(False, midnight) == 50
  assert auto_brightness(None, noon) == 50 and auto_brightness(None, midnight) == 2
  assert auto_brightness(None, 0) == 50, 'no clock: daylight'


def feed(camera, exposures, start, step=0.1):
  """Feeds (seconds, exposure) runs at `step` from `start`; returns the last value and the time after the last run."""
  now, value = start, None
  for seconds, exposure in exposures:
    end = now + seconds
    while now < end - 1e-9:
      value = camera.update(exposure, now)
      now = round(now + step, 6)
  return value, now


def test_camera_brightness_follows_the_hud_fit():
  for exposure, zone1 in ((0.0, 50), (0.5, 50), (0.8, 40), (1.0, 32), (4.0, 8), (11.0, 3), (12.0, 3), (16.0, 2),
                          (30.0, 1), (100.0, 1)):
    value, _ = feed(CameraBrightness(), [(6, exposure)], 0.0)
    assert value == zone1, (exposure, value)


def test_camera_brightness_takes_the_cluster_hud_curve_in_steps():
  # The 9.2" HUD's automatic brightness: 90 / exposure %, within 2-100, in steps of 5, of 1 below 10 (carrot/cluster/main.py).
  def hud():
    return CameraBrightness(k=90.0, low=2, high=100, hysteresis=5, step=5, fine_below=10)
  for exposure, percent in ((0.0, 100), (1.0, 90), (1.5, 60), (2.4, 40), (4.8, 20), (8.0, 10), (11.0, 8), (13.0, 7),
                            (18.0, 5), (24.0, 4), (30.0, 3), (45.0, 2), (60.0, 2)):
    value, _ = feed(hud(), [(6, exposure)], 0.0)
    assert value == percent, (exposure, value)
  camera = hud()
  value, now = feed(camera, [(6, 9.0)], 0.0)
  assert value == 10
  value, now = feed(camera, [(10, 7.2)], now)    # 12.5 %: within the hysteresis of 10
  assert value == 10
  value, now = feed(camera, [(10, 5.6)], now)    # 16 %: a step up
  assert value == 15


def test_camera_brightness_settles_on_the_nearest_fine_step_at_night():
  # An unlit motorway at 22:00 on 2026-12-18 read 21-37 % (median 30): the driver wanted 3 %, not the old floor of 5 %.
  camera = CameraBrightness(k=90.0, low=2, high=100, hysteresis=5, step=5, fine_below=10)
  value, now = feed(camera, [(6, 9.0), (10, 30.0)], 0.0)
  assert value == 3, 'coming down from 10 % it reaches 3 %, not 4 %'
  for exposure in (26.0, 35.0, 38.0):            # 3.5 %, 2.6 %, 2.4 %: inside the 0.75 hysteresis of 3
    value, now = feed(camera, [(10, exposure)], now)
    assert value == 3, exposure
  value, now = feed(camera, [(10, 23.0)], now)   # 3.9 %
  assert value == 4
  value, now = feed(camera, [(10, 42.0)], now)   # 2.1 %
  assert value == 2


def test_camera_brightness_skips_the_exposure_settling_after_a_start():
  camera = CameraBrightness()
  # camerad at night: 0.02 %, 0.25 %, about 5 %, then an overshoot to the dark side (12/06-12/09 drives)
  value, now = feed(camera, [(1, 0.02), (1, 0.25), (1, 5.0), (1, 25.0), (0.9, 40.0)], 100.0)
  assert value is None, 'no daylight flash before the exposure settles: the car sensor or the sun decides'
  value, now = feed(camera, [(0.2, 40.0)], now)
  assert value == 1
  value, now = feed(camera, [(10, 10.0)], now)
  assert value == 3


def test_camera_brightness_through_a_daylight_tunnel():
  camera = CameraBrightness()
  value, now = feed(camera, [(6, 0.6)], 0.0)
  assert value == 50
  seen = []
  for _ in range(100):   # 10 s into a lit tunnel (11 %)
    seen.append(camera.update(11.0, now))
    now = round(now + 0.1, 6)
  assert seen[9] > 10, 'a second in: still well above the tunnel level (2 s filter)'
  assert seen[59] <= 4 and seen[-1] == 3, 'dim within about 6 s'
  value, now = feed(camera, [(8, 0.6)], now)
  assert value == 50, 'bright again after the exit'


def test_camera_brightness_does_not_flip_on_small_changes():
  camera = CameraBrightness()
  value, now = feed(camera, [(10, 32 / 2.8)], 0.0)   # 2.8 -> 3
  assert value == 3
  value, now = feed(camera, [(10, 32 / 2.4)], now)
  assert value == 3, 'rounds to 2 but is within 0.8 of 3'
  value, now = feed(camera, [(10, 32 / 2.1)], now)
  assert value == 2
  values = set()
  for i in range(200):   # a night street: exposure swinging 10-14 % every half second
    values.add(camera.update(10.0 if (i // 5) % 2 else 14.0, now))
    now = round(now + 0.1, 6)
  assert len(values) == 1, values


def test_camera_brightness_holds_then_gives_way_to_the_car_sensor():
  camera = CameraBrightness()
  value, now = feed(camera, [(10, 12.0)], 0.0)
  assert value == 3
  assert camera.update(None, now + 9.9) == 3, 'a short camera gap keeps the camera value'
  assert camera.update(float('nan'), now + 9.9) == 3 and camera.update(True, now + 9.9) == 3
  assert camera.update(None, now + 10.1) is None, 'then the car sensor or the sun'
  # camerad back after 7 s: a new session, whose first seconds and the old value are both unreliable
  assert camera.update(0.02, now + 7.0) is None, 'settling: the car sensor, not the last camera value (Codex review 5)'
  assert camera.update(0.02, now + 9.0) is None
  assert camera.update(12.0, now + 12.0) == 3, 'settled: the camera again'


def test_a_quick_camerad_restart_is_caught_by_its_frame_ids():
  """Codex review 5: camerad back within CAMERA_GAP_S (2 s) went straight on with its daylight-like first exposures."""
  camera = CameraBrightness()
  now, frame, value = 0.0, 0, None
  for _ in range(100):   # 10 s at night, 20 Hz frames sampled every 100 ms
    value = camera.update(12.0, now, frame)
    now, frame = round(now + 0.1, 6), frame + 2
  assert value == 3
  assert camera.update(None, now + 1.0) == 3, 'a short stall keeps the value'
  now, frame, seen = now + 2.0, 1, []
  for exposure in [0.02] * 10 + [0.25] * 10 + [5.0] * 10 + [25.0] * 20 + [12.0] * 30:   # the new session settling
    seen.append(camera.update(exposure, now, frame))
    now, frame = round(now + 0.1, 6), frame + 2
  assert set(seen[:50]) == {None}, 'the first 5 s of the new session: the car sensor or the sun, never 50 %'
  assert seen[-1] in (2, 3) and max(v for v in seen if v is not None) <= 3
  # the same session pausing for 2 s goes on where it was
  stalled = camera.update(12.0, now + 2.0, frame + 40)
  assert stalled in (2, 3)


def test_a_restart_right_after_a_start_is_caught_though_its_frame_ids_do_not_go_back():
  """Codex review 6: the bridge saw id 2 of a session that restarted at once; the new one's first id seen was 2 again."""
  camera = CameraBrightness()
  assert camera.update(0.02, 0.0, 2) is None
  seen = [camera.update(0.02, 4.8, 2), camera.update(0.02, 5.0, 6), camera.update(0.25, 6.0, 26), camera.update(5.0, 7.0, 46)]
  assert seen == [None] * 4, 'a new session settling: never 50 % at night'
  now, frame = 7.0, 46
  for _ in range(60):
    now, frame = round(now + 0.1, 6), frame + 2
    value = camera.update(12.0, now, frame)
  assert value in (2, 3)


def test_zone1_brightness_comes_from_the_camera_once_it_settles(make):
  w = world()
  clock = NS(now=1000.0)
  direct = make(w, monotonic=lambda: clock.now)
  for _ in range(20):   # 4 s
    direct.update(DRIVE, dark=True, camera_limit=0, exposure=0.6)
    clock.now += 0.2
  assert direct.status()['brightnessSource'] == 'car' and direct.scene.brightness == 2, 'settling: the car sensor'
  for i in range(10):
    direct.update(DRIVE, dark=True, camera_limit=0, exposure=0.6, frame=100 + i)
    clock.now += 0.2
  status = direct.status()
  assert status['brightnessSource'] == 'camera' and direct.scene.brightness == 50 and status['cameraExposure'] == 0.6
  for _ in range(60):
    direct.update(DRIVE, dark=None, camera_limit=0, exposure=None)
    clock.now += 0.2
  assert direct.status()['brightnessSource'] == 'sun', 'no camera for 12 s and no car sensor'


def test_connects_lights_up_and_leaves_it_dark(make, tmp_path):
  w = world()
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  assert w.calls[:2] == ['Connect', 'StartNotify'] and all(kind == 'command' for _, kind in w.writes)
  assert json.loads((tmp_path / 'ambient.json').read_text()) == {'address': ADDRESS}, 'remembered once it answered'
  deadline = time.monotonic() + 8
  while time.monotonic() < deadline and not {color_packet(ORANGE, ORANGE), brightness_packet(True, 50, 60)} <= set(written(w)):
    direct.update(DRIVE, dark=False, camera_limit=0)
    time.sleep(0.05)
  assert color_packet(ORANGE, ORANGE) in written(w) and brightness_packet(True, 50, 60) in written(w)
  assert direct.status()['state'] == 'connected' and direct.status()['scene']['zones'] == [50, 60]
  direct.close()
  assert written(w)[-1] == OFF and 'Disconnect' in w.calls and w.closed == len(w.buses)
  assert direct.status()['shutdownOff'] == 'confirmed'
  assert ('ambient_link_connected', {}) in w.logs
  assert ('ambient_link_dropped', {'reason': 'stopped', 'shutdownOff': 'confirmed'}) in w.logs


def test_scans_for_an_unknown_module_and_writes_with_response_when_it_must(make):
  w = world(visible=False, flags=('read', 'write'))
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  assert w.calls[:3] == ['SetDiscoveryFilter', 'StartDiscovery', 'StopDiscovery']
  assert {kind for _, kind in w.writes} == {'request'}
  direct.close()


def test_answers_module_frames_and_reconnects_on_a_nack(make):
  nacked = []

  def reply(value):
    if value == START:
      return [ACK, STATUS]
    if value == OFF and not nacked:
      nacked.append(value)
      return [b'\xfc']
    return [] if value == ACK else [ACK]
  w = world(reply=reply)
  direct = make(w)
  direct.start()
  assert wait_for(lambda: ('ambient_link_dropped', {'reason': 'ambient_nack'}) in w.logs)
  assert written(w)[:3] == [START, ACK, OFF], 'FF for the status frame before the next command'
  assert wait_for(lambda: written(w).count(START) == 2), 'a new connection starts over'
  direct.close()


def test_an_unanswered_off_is_a_reconnect(make):
  w = world(reply=lambda value: [] if value == OFF else [ACK])
  direct = make(w)
  direct.start()
  assert wait_for(lambda: ('ambient_link_dropped', {'reason': 'ambient_off_unanswered'}) in w.logs)
  assert direct.status()['unanswered'] >= 1
  direct.close()


def test_what_it_will_not_connect_to(make, tmp_path, monkeypatch):
  monkeypatch.setattr(ambient_direct, 'SCAN_S', 0.6)
  monkeypatch.setattr(ambient_direct, 'RETRY_S', (5.0,))   # keep the reason on screen
  off = world(powered=False)
  adapter_off = make(off)
  adapter_off.start()
  assert wait_for(lambda: adapter_off.status()['reason'] == 'ambient_adapter_off' and off.closed == 1)
  assert off.calls == [] and not off.writes, 'no scan with the radio off (and a fresh bus next time)'
  slave = world(name='RZ-Slave Pocket')
  direct = make(slave)
  direct.start()
  assert wait_for(lambda: direct.status()['reason'] == 'ambient_not_found', timeout=3)
  assert not slave.writes, 'a sub-module never answers for the main one'
  other = world()
  (tmp_path / 'ambient.json').write_text(json.dumps({'address': '02:00:5E:10:00:BB'}))
  remembered = make(other)
  remembered.start()
  assert wait_for(lambda: remembered.status()['reason'] == 'ambient_not_found', timeout=3)
  assert not other.writes, 'the remembered module only, not whichever one answers to the name'


def test_a_wayon_profile_survives_a_restart(make, tmp_path):
  w = world()
  direct = make(w)
  profile = {'enabled': True, 'driving': {'zone1': {'rgb': [0, 0, 255], 'brightness': 10, 'automaticBrightness': False},
                                          'zone2': {'rgb': [0, 255, 0], 'brightness': 30}}}
  direct.update({**DRIVE, 'ambientOverride': {'mode': 'profile', 'profile': profile}}, dark=None, camera_limit=0)
  assert json.loads((tmp_path / 'profile.json').read_text()) == profile
  assert make(world()).scene.profile == profile


def test_close_without_a_module_returns_quickly(make):
  w = world(visible=False)
  direct = make(w)
  direct.start()
  time.sleep(0.1)
  started = time.monotonic()
  direct.close()
  assert time.monotonic() - started < 1.5 and not w.writes
  assert not direct.alive() and direct.status()['state'] == 'stopped' and 'StopDiscovery' in w.calls


def test_a_link_that_never_got_ready_is_disconnected(make, monkeypatch):
  w = world(resolves=False)
  direct = make(w)
  direct.start()
  assert wait_for(lambda: direct.status()['state'] == 'connecting' and DEV in w.connected)
  direct.close()
  assert not direct.alive() and w.disconnects == [DEV], 'Connect went through: let go of the module, not only the thread'
  monkeypatch.setattr(ambient_direct, 'RESOLVE_S', 0.1)
  monkeypatch.setattr(ambient_direct, 'SCAN_S', 0.3)   # the one module failed: a short look for another first
  failing = world(resolves=False)
  retrying = make(failing)
  retrying.start()
  assert wait_for(lambda: failing.disconnects.count(DEV) >= 2), 'every failed attempt disconnects'
  assert not failing.writes and retrying.status()['reason'] in ('ambient_services_timeout', '')


def test_a_lookalike_that_fails_gives_way_to_the_real_module(make, tmp_path):
  w = world(lookalike=True)
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  assert w.disconnects[:1] == [LOOKALIKE_DEV], 'the stronger lookalike first, then let go'
  assert json.loads((tmp_path / 'ambient.json').read_text()) == {'address': ADDRESS}
  assert direct.status()['skippedModules'] == 1
  direct.close()


def test_a_mode_change_does_not_wait_and_the_next_one_waits_for_the_module(make):
  mute, link = [], threading.Lock()
  w = world(reply=lambda value: [] if value == ACK or (value == OFF and mute) else [ACK])
  old = make(w, link_lock=link)
  old.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  mute.append(True)   # the final OFF goes unanswered: the old worker waits OFF_REPLY_S before it lets go
  started = time.monotonic()
  old.close(wait=0)
  assert time.monotonic() - started < 0.1, 'the bridge loop goes on'
  new = make(w, link_lock=link)
  new.start()
  assert wait_for(lambda: w.calls.count('Connect') == 2)
  assert w.calls.index('Disconnect') < len(w.calls) - 1 - w.calls[::-1].index('Connect'), \
    'the old worker sent its OFF and let go before the new one connected'
  assert not old.alive() and written(w).count(OFF) >= 2
  assert old.status()['reason'] == 'ambient_off_unanswered' and old.status()['shutdownOff'] == 'unconfirmed'
  new.close()


def test_a_worker_never_takes_the_module_before_every_earlier_one_let_go(make):
  link, gate = threading.Lock(), threading.Event()
  w = world(gate=gate)   # A's connection attempt hangs
  a = make(w, link_lock=link)
  a.start()
  assert wait_for(lambda: w.connects == [DEV])
  a.close(wait=0)
  b = make(w, link_lock=link)
  b.start()
  time.sleep(0.3)
  b.close(wait=0)   # B gives up while still waiting
  c = make(w, link_lock=link)
  c.start()
  time.sleep(0.5)
  assert w.connects == [DEV] and not w.writes, 'nobody else connects while A may still hold the link'
  gate.set()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  assert w.disconnects[:1] == [DEV] and w.connects == [DEV, DEV], 'A let go first; B never connected; then C'
  assert not a.alive() and not b.alive()
  c.close()


def test_a_device_that_was_already_connected_is_left_alone(make):
  w = world(lookalike=True)
  w.connected.add(LOOKALIKE_DEV)   # connected for something else before mode 3 started
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  assert LOOKALIKE_DEV not in w.disconnects and LOOKALIKE_DEV in w.connected and w.connects == [DEV]
  direct.close()


def test_a_nack_to_the_final_off_is_kept_as_the_reason(make):
  mute = []
  w = world(reply=lambda value: [b'\xfc'] if value == OFF and mute else ([] if value == ACK else [ACK]))
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  mute.append(True)
  direct.close()
  status = direct.status()
  assert (status['state'], status['reason'], status['shutdownOff']) == ('stopped', 'ambient_nack', 'unconfirmed')
  assert ('ambient_link_dropped', {'reason': 'ambient_nack', 'shutdownOff': 'unconfirmed'}) in w.logs


def test_the_drop_is_logged_before_a_slow_disconnect(make):
  w = world(slow_cleanup=3.0)   # BlueZ takes longer to disconnect than the bridge waits at exit
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  started = time.monotonic()
  direct.close()
  assert time.monotonic() - started < 2.9 and direct.alive(), 'close() gave up waiting; the worker still disconnects'
  assert ('ambient_link_dropped', {'reason': 'stopped', 'shutdownOff': 'confirmed'}) in w.logs, \
    'already queued for the bridge to record before it stops'
  w.slow_cleanup = 0.0


def test_an_answered_shutdown_off_stays_confirmed_when_the_link_drops_right_after(make):
  w = world()
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  w.drop_after_off = True   # FF to the final OFF, then Connected=False already queued behind it
  direct.close()
  status = direct.status()
  assert (status['shutdownOff'], status['reason']) == ('confirmed', 'ambient_disconnected')
  assert ('ambient_link_dropped', {'reason': 'ambient_disconnected', 'shutdownOff': 'confirmed'}) in w.logs


def test_a_system_stop_turns_it_off_and_disconnects_within_its_budget(make, monkeypatch):
  # `sudo reboot` (12/16): systemd SIGKILLs the bridge 1 s after SIGTERM, while the real OFF wait alone is 1.5 s
  monkeypatch.setattr(ambient_direct, 'OFF_REPLY_S', 1.5)
  mute = threading.Event()
  w = world(reply=lambda value: [] if value == ACK or (mute.is_set() and value == OFF) else [ACK])
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF] and direct.status()['state'] == 'connected')
  mute.set()   # the module no longer answers: the hurried close does not wait for it
  calls = len(w.calls)
  started = time.monotonic()
  direct.close(hurry=True)
  assert time.monotonic() - started < ambient_direct.HURRY_S + 0.15 and not direct.alive()
  assert written(w)[-1] == OFF
  assert 'Disconnect' in w.calls[calls:] and 'StopNotify' not in w.calls[calls:], 'the Disconnect alone, no time to spare'
  budget = [timeout for method, timeout in w.timeouts if method == 'Disconnect'][-1]
  assert 0 < budget <= ambient_direct.HURRY_DISCONNECT_S + 0.05
  assert ('ambient_link_dropped', {'reason': 'ambient_off_unanswered', 'shutdownOff': 'unconfirmed',
                                   'hurried': True}) in w.logs


def test_a_system_stop_cuts_a_reply_wait_already_running(make, monkeypatch):
  monkeypatch.setattr(ambient_direct, 'SILENCE_GRACE_S', 5.0)
  monkeypatch.setattr(ambient_direct, 'REPLY_WAIT_S', 5.0)
  quiet = threading.Event()
  w = world(reply=lambda value: [] if value == ACK or quiet.is_set() else [ACK])
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF] and direct.status()['state'] == 'connected')
  quiet.set()
  count = len(w.writes)
  direct.update(DRIVE, dark=False, camera_limit=0)   # a frame the module will not answer: a 5 s wait begins
  assert wait_for(lambda: len(w.writes) > count)
  started = time.monotonic()
  direct.close(hurry=True)
  assert time.monotonic() - started < ambient_direct.HURRY_S + 0.15 and 'Disconnect' in w.calls


def test_a_system_stop_disconnects_even_while_a_write_hangs(make):
  slow = threading.Event()
  w = world(slow_write=lambda value: 1.1 if value == OFF and slow.is_set() else 0)
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF] and direct.status()['state'] == 'connected')
  slow.set()
  started = time.monotonic()
  direct.close(hurry=True)
  took = time.monotonic() - started
  assert took < ambient_direct.HURRY_S + 0.15 and 'Disconnect' in w.calls, 'the bridge thread sends it itself'
  assert w.disconnects and [t for m, t in w.timeouts if m == 'WriteValue'][-1] < ambient_direct.HURRY_S


def test_a_system_stop_still_turns_it_off_when_an_earlier_write_hangs(make, monkeypatch):
  monkeypatch.setattr(ambient_direct, 'REPLY_WAIT_S', 5.0)
  slow = threading.Event()
  w = world(slow_write=lambda value: 0.55 if value not in (OFF, ACK) and slow.is_set() else 0)
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF] and direct.status()['state'] == 'connected')
  slow.set()
  calls = w.calls.count('WriteValue')
  direct.update(DRIVE, dark=False, camera_limit=0)
  assert wait_for(lambda: w.calls.count('WriteValue') > calls)   # a frame's write is stuck in BlueZ
  mark = len(w.trace)
  direct.close(hurry=True)
  after = w.trace[mark:]
  assert ('disconnect', None) in after and ('write', OFF) in after
  assert after.index(('write', OFF)) < after.index(('disconnect', None)), 'dark first, then let go'


def test_a_late_ff_for_a_cut_wait_does_not_answer_the_off(make, monkeypatch):
  monkeypatch.setattr(ambient_direct, 'REPLY_WAIT_S', 5.0)
  quiet = threading.Event()
  # the module stays silent, then one FF arrives right after the OFF: the answer to the earlier frame, not the OFF
  w = world(reply=lambda value: ([] if value == ACK or (quiet.is_set() and value != OFF) else [ACK]))
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF] and direct.status()['state'] == 'connected')
  quiet.set()
  count = len(w.writes)
  direct.update(DRIVE, dark=False, camera_limit=0)
  assert wait_for(lambda: len(w.writes) > count)
  direct.close(hurry=True)
  assert direct.status()['shutdownOff'] == 'unconfirmed'


def test_a_system_stop_sends_the_off_before_anything_queued(make):
  quiet = threading.Event()
  w = world(reply=lambda value: [] if value == ACK or quiet.is_set() else [ACK])
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF] and direct.status()['state'] == 'connected')
  quiet.set()
  shutdown = direct.scene.shutdown

  def busy_shutdown():   # frames still waiting when the stop comes, put there under close()'s own lock
    direct.scene.queue[:] = [color_packet(ORANGE, ORANGE), brightness_packet(True, 50, 60)]
    shutdown()
  direct.scene.shutdown = busy_shutdown
  count = len(w.writes)
  direct.close(hurry=True)
  assert written(w)[count:] == [OFF]


def test_a_second_hurried_close_keeps_the_first_deadline(make):
  direct = make(world(visible=False))
  direct.close(wait=0, hurry=True)
  first = direct.hurry_by
  time.sleep(0.05)
  direct.close(hurry=True)
  assert direct.hurry_by == first, 'the bridge starts every worker at once, then waits: they share HURRY_S'


def test_an_ordinary_close_still_stops_notifications_before_disconnecting(make):
  w = world()
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF] and direct.status()['state'] == 'connected')
  calls = len(w.calls)
  direct.close()
  assert w.calls[calls:][-2:] == ['StopNotify', 'Disconnect'] and direct.hurry_by is None
  assert ('ambient_link_dropped', {'reason': 'stopped', 'shutdownOff': 'confirmed'}) in w.logs


def test_any_valid_module_frame_ends_the_run_of_failures(make):
  direct = make(world())
  direct.failures = 3
  sent = []
  assert direct._handle(NS(write=sent.append), STATUS, OFF) is False
  assert direct.failures == 0 and sent == [ACK], 'not an answer to OFF, but the module is there'


def test_retry_delay_starts_over_after_a_good_session(make, monkeypatch):
  monkeypatch.setattr(ambient_direct, 'RETRY_S', (0.05, 30.0))
  w = world(drop_after_off=True)   # answers START and OFF, then the link drops, again and again
  direct = make(w)
  direct.start()
  assert wait_for(lambda: w.calls.count('Connect') >= 4), 'each drop after answers retries after the shortest delay'
  assert direct.status()['failures'] <= 1
  direct.close()


def test_cached_address_is_refreshed_only_after_failure(make, tmp_path, monkeypatch):
  from openpilot.selfdrive.navdy.journal import sanitize
  (tmp_path / 'ambient.json').write_text(json.dumps({'address': ADDRESS}))
  w = world(lookalike=True)
  direct = make(w)
  calls = []
  original = FakeBus.call

  def call(self, path, interface, method, *args, **kwargs):
    if method == 'Connect':
      calls.append((path, kwargs['timeout']))
      if len(calls) == 1:
        raise TimeoutError('private address ' + ADDRESS)
    return original(self, path, interface, method, *args, **kwargs)

  monkeypatch.setattr(FakeBus, 'call', call)
  direct.start()
  assert wait_for(lambda: direct.status()['replies'] >= 2)
  assert calls == [(DEV, ambient_direct.CONNECT_S), (DEV, ambient_direct.RECONNECT_S)]
  assert w.calls.count('StartDiscovery') == w.calls.count('StopDiscovery') == 1
  assert w.disconnects == [DEV] and w.connects == [DEV]
  kind, data = w.logs[0]
  assert kind == 'connect_failed' and data['local_only']
  assert sanitize(data)['reason'] == 'ambient_connect_timeout' and ADDRESS not in str(data)
  assert direct.status()['lastRssi'] == -60 and direct.status()['failures'] == 0
  direct.close()


@pytest.mark.parametrize('wake', [{'onroad': True}, {'doorOpen': True}])
def test_new_drive_or_door_wakes_a_long_retry(make, monkeypatch, wake):
  monkeypatch.setattr(ambient_direct, 'RETRY_S', (60.,))
  w = world(powered=False)
  direct = make(w)
  direct.start()
  assert wait_for(lambda: (direct.status()['retryIn'] or 0) > 50)
  w.powered = True
  direct.update(wake, dark=False, camera_limit=0)
  assert wait_for(lambda: direct.status()['replies'] >= 1, timeout=2)
  direct.close()


@pytest.mark.parametrize('lost', ['notify', 'link'])
def test_idle_session_recovers_without_a_disconnect_signal(make, monkeypatch, lost):
  monkeypatch.setattr(ambient_direct, 'HEALTH_S', 0.15)
  w = world()
  direct = make(w)
  direct.start()
  assert wait_for(lambda: direct.status()['replies'] >= 2)
  if lost == 'link':
    w.connected.clear()
  else:
    w.notifying = False
  expected = 'ambient_disconnected' if lost == 'link' else 'ambient_notify_lost'
  assert wait_for(lambda: ('ambient_link_dropped', {'reason': expected}) in w.logs)
  w.notifying = True
  assert wait_for(lambda: written(w).count(START) >= 2)
  direct.close()


def test_silent_module_recovers_before_commands_queue_forever(make):
  w = world(reply=lambda value: [ACK] if value in (START, OFF) else [])
  direct = make(w)
  direct.update(DRIVE, dark=False, camera_limit=0)
  direct.start()
  assert wait_for(lambda: ('ambient_link_dropped', {'reason': 'ambient_no_replies'}) in w.logs)
  assert direct.status()['unanswered'] >= 3
  direct.close()


def test_aborted_handshake_is_distinct_and_no_private_data_leaks():
  error = type('DBusErrorResponse', (Exception,), {})
  assert ambient_direct._reason(error('le-connection-abort-by-local ' + ADDRESS)) == 'ambient_connect_aborted'
  assert ambient_direct._reason(error(ADDRESS)) == 'ambient_bluez_error'


def test_retry_budget_depends_on_visibility_and_vehicle_activity(make, monkeypatch):
  monkeypatch.setattr(ambient_direct, 'RETRY_S', (60.,))
  direct = make(world())
  direct.failures = 10
  assert direct._retry_delay() == 60.
  direct.seen_rssi = -58
  direct.update(dict(DRIVE, displayPower='offroad'), dark=False, camera_limit=0)
  assert direct._retry_delay() == 20.
  direct.update(DRIVE, dark=False, camera_limit=0)
  assert direct._retry_delay() == 6.
  direct.seen_rssi = None
  assert direct._retry_delay() == 60.


def test_late_reply_does_not_drop_a_live_module(make):
  w = world(reply=lambda value: [ACK] if value in (START, OFF) else [])
  direct = make(w)
  direct.update(DRIVE, dark=False, camera_limit=0)
  direct.start()
  assert wait_for(lambda: len(w.writes) >= 4)
  time.sleep(0.2)  # third reply comes later than the ordinary 150 ms wait
  w.reply = lambda value: [ACK]
  w.buses[0].queue.put((NOTIFY, GATT_CHAR, {'Value': ACK}))
  assert wait_for(lambda: direct.status()['replies'] >= 2)
  assert direct.status()['unanswered'] == 2 and not w.disconnects
  direct.close()


def test_busy_discovery_does_not_cancel_another_scan_or_forget_address(make, monkeypatch, tmp_path):
  (tmp_path / 'ambient.json').write_text(json.dumps({'address': ADDRESS}))
  w = world(lookalike=True)
  direct = make(w)
  direct.failures = 1
  original = FakeBus.call

  def call(self, path, interface, method, *args, **kwargs):
    if method == 'StartDiscovery':
      raise RuntimeError('InProgress')
    return original(self, path, interface, method, *args, **kwargs)

  monkeypatch.setattr(FakeBus, 'call', call)
  direct.start()
  assert wait_for(lambda: direct.status()['replies'] >= 2)
  assert w.connects == [DEV] and 'StopDiscovery' not in w.calls
  assert direct.status()['lastRssi'] is None
  direct.close()
