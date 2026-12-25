"""parking_floor: 경사로를 세어 지하 몇 층에 세웠는지. 높이는 12/22~12/24 주행 기록에서 나온 것."""
import asyncio
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import obd_control, parking_floor
from openpilot.selfdrive.carrot.parking_floor import FloorCounter, Motion, ParkingFloor, Store, b1_alerts_counts, floors, parked

DEG = 9.0


class Trip:
  def __init__(self, level=None):
    self.t, self.c = 100.0, FloorCounter(level)

  def go(self, meters, pitch=0.0, gps=False, speed=4.0):
    for _ in range(round(meters / abs(speed) / 0.1)):
      self.t += 0.1
      self.c.update(self.t, speed, pitch, gps)
    return self

  def drop(self, height, gps=False, speed=4.0):
    """높이만큼 오르내린다(내려가면 음수)."""
    pitch = math.copysign(DEG, height) * math.copysign(1, speed)
    return self.go(abs(height) / math.sin(math.radians(DEG)), pitch, gps, speed)

  def street(self):
    return self.go(200, gps=True)


@pytest.mark.parametrize('heights, level', [
  ([-7.4, -6.6, -4.4], -3), ([-4.2], -1), ([4.3, 12.8], 3), ([], 0),
  ([-1.6, -1.6, -1.6, -1.6], -2),   # 반 층씩 내려가는 주차장
  ([-1.6], 0), ([-1.6, 1.6, -4.0], -1), ([-10.5], -2), ([-4.0, -4.0, 4.0], -1)])
def test_ramps_become_floors(heights, level):
  assert floors(heights) == level


def test_the_evening_on_the_third_basement():
  trip = Trip().street()
  for h in (-7.4, -6.6, -4.4):
    trip.drop(h).go(60)
  assert trip.c.park() == -3


def test_the_gps_may_fade_only_at_the_bottom_of_the_entry_ramp():
  assert Trip().street().drop(-4.2, gps=True).go(40).c.park() == -1


def test_a_hill_on_the_street_is_not_a_floor():
  assert Trip().street().drop(-18.5, gps=True).street().c.park() == 0
  assert Trip().street().drop(-18.5, gps=True).c.park() == 0          # 비탈에 세웠다
  assert Trip().street().drop(-18.5, gps=True).street().drop(-4.2).go(30).c.park() == -1


def test_a_tunnel_ends_at_the_next_gps():
  assert Trip().street().drop(-6).go(500).drop(5).street().c.park() == 0


def test_a_short_fix_underground_is_not_the_street():
  assert Trip().street().drop(-4).go(20).go(8, gps=True).go(20).drop(-4).go(20).c.park() == -2


def test_the_next_drive_starts_from_the_parked_floor():
  trip = Trip(-3)
  assert trip.drop(4.4).go(20).c.park() == -2     # 한 층 올라가 다시 세웠다
  trip.t += 3600
  assert trip.go(30).c.park() == -2
  assert trip.drop(4.4).drop(6).street().c.park() == 0
  assert Trip().go(30).drop(-4).go(10).c.park() is None   # 처음 켰는데 아직 땅 위를 못 봤다


def test_backing_down_a_ramp_counts_the_same_way():
  assert Trip().street().drop(-4.2, speed=-2.0).go(10).c.park() == -1


def test_bumps_braking_and_missing_pitch_are_not_ramps():
  trip = Trip().street()
  for _ in range(20):
    trip.go(1.5, 5).go(6).go(1.5, -5).go(6).go(10, -2)
  trip.go(50, None)
  assert trip.c.park() == 0


def test_a_gap_in_the_data_is_not_travelled():
  trip = Trip().street().go(4, -DEG)
  trip.t += 60
  assert trip.go(4, -DEG).go(10).c.park() == 0


class Road:
  """콤마 메시지 대신."""
  def __init__(self):
    self.on, self.now, self.sm = None, (0.0, None, False), NS(update=lambda ms: None)

  def onroad(self):
    return self.on

  def read(self):
    return self.now


def underground(road, floor, t):
  """시동을 켜고 길에서 지하 1층으로 내려가 시동을 끈다."""
  road.on = True
  for seconds, *now in ((20, 10.0, 0.0, True), (9, 4.0, -DEG, False), (5, 4.0, 0.0, False)):
    road.now = tuple(now)
    for _ in range(round(seconds / 0.1)):
      t[0] += 0.1
      floor.step(lambda s: None)


def test_the_floor_is_kept_and_forgotten_with_the_drive(tmp_path):
  road, t, store, said = Road(), [0.0], Store(tmp_path / 'floor.json'), []
  floor = ParkingFloor(road, store, clock=lambda: t[0], wall=lambda: 1798020126.0)
  assert floor.step(said.append) == 1.0 and store.load() is None and parked(store) is None
  underground(road, floor, t)
  assert floor.step(said.append) == 0.1 and store.load() is None and not said
  road.on = False
  assert floor.step(said.append) == 1.0 and parked(store) == {'level': -1, 'at': 1798020126000} and len(said) == 1
  assert ParkingFloor(road, store).counter.base == -1   # 콤마를 다시 켜도 안다
  road.on = True
  floor.step(said.append)
  assert store.load() is None and ParkingFloor(road, store).counter.base is None   # 달리다 콤마가 꺼지면 옛 층을 보이지 않는다


def test_only_a_basement_is_told_to_the_phone(tmp_path):
  store = Store(tmp_path / 'floor.json')
  for level, told in ((-3, True), (0, False), (2, False)):
    store.save({'level': level, 'at': 5})
    assert parked(store) == ({'level': level, 'at': 5} if told else None)
  for broken in ('', 'null', '[]', '{"level": "x", "at": 1}', '{"level": -1}'):
    store.path.write_text(broken)
    assert parked(store) is None


def test_a_failure_does_not_stop_the_watch(tmp_path):
  road, said, naps = Road(), [], []
  road.onroad = lambda: 1 / 0

  async def nap(s):
    naps.append(s)
    if len(naps) == 3:
      raise asyncio.CancelledError

  with pytest.raises(asyncio.CancelledError):
    asyncio.run(ParkingFloor(road, Store(tmp_path / 'floor.json')).watch(said.append, nap))
  assert naps == [1.0] * 3 and said == ['parking_floor: ZeroDivisionError'] * 3


class SM(dict):
  def __init__(self, gear='drive', pose=(0.0, -0.139626, 0.0), fix=True, off=3.0, started=True):
    super().__init__(carState=NS(vEgo=3.0, gearShifter=gear), carControl=NS(orientationNED=pose), deviceState=NS(started=started),
                     gpsLocationExternal=NS(hasFix=fix, horizontalAccuracy=off), gpsLocation=NS(hasFix=False, horizontalAccuracy=0.0))
    self.alive, self.recv_frame = dict.fromkeys(self, True), dict.fromkeys(self, 1)

  def update(self, ms):
    pass


def test_motion_reads_speed_tilt_and_a_trustworthy_fix():
  assert Motion(SM()).read() == (3.0, pytest.approx(-8, abs=1e-3), True)
  assert Motion(SM('reverse', fix=False)).read() == (-3.0, pytest.approx(-8, abs=1e-3), False)
  assert Motion(SM(pose=(), off=400.0)).read() == (3.0, None, False)
  stale = SM()
  stale.alive['carControl'] = False
  assert Motion(stale).read()[1] is None
  stale.recv_frame['deviceState'] = 0
  assert Motion(SM()).onroad() is True and Motion(SM(started=False)).onroad() is False and Motion(stale).onroad() is None


@pytest.mark.parametrize('key, dongle, car, there', [
  (True, False, 'CHEVROLET_TRAVERSE', True), (False, True, 'CHEVROLET_TRAVERSE', True), (True, False, None, True),
  (False, False, 'CHEVROLET_TRAVERSE', False), (False, False, None, False), (True, True, 'HYUNDAI_IONIQ_5', False)])
def test_who_counts_in_which_car(tmp_path, monkeypatch, key, dongle, car, there):
  monkeypatch.setattr(obd_control, 'is_gm', lambda model: model.startswith('CHEVROLET'))
  for made, name in ((key, 'key'), (dongle, 'dongle')):
    if made:
      (tmp_path / name).touch()
  for name in (car, car and car.encode()):
    assert b1_alerts_counts(NS(get=lambda k, name=name: name), tmp_path / 'key', tmp_path / 'dongle') is there


def test_a_car_without_the_board_counts_in_the_uploader(tmp_path, monkeypatch):
  """메시지는 이 프로그램이 셀 때만 듣는다. 달리는 동안에는 바꾸지 않는다."""
  monkeypatch.setattr(parking_floor, 'PATH', tmp_path / 'floor.json')
  sm, there, made, naps, asked = SM(started=False), [True], [], [], []

  def nap(s):
    naps.append(s)
    if len(naps) == 40:
      assert not made                       # 보드가 있는 차
      there[0] = False
    if len(naps) == 80:
      assert made == [parking_floor.SERVICES]
      sm['deviceState'].started = True
    if len(naps) == 90:
      there[0] = True                       # 달리는 중에 등록했다
      asked.clear()
    if len(naps) == 600:
      assert not asked and naps[-1] == 0.1
      sm['deviceState'].started = False
    if len(naps) == 700:
      raise KeyboardInterrupt

  def elsewhere(params):
    asked.append(1)
    return there[0]

  with pytest.raises(KeyboardInterrupt):
    parking_floor.watch_everywhere(None, lambda s: None, lambda services: (made.append(services), sm)[1], elsewhere, nap)
  assert len(made) == 1 and asked


def test_the_uploader_keeps_trying_when_messages_cannot_be_opened():
  said, naps = [], []

  def nap(s):
    naps.append(s)
    if len(naps) == 65:
      raise KeyboardInterrupt

  with pytest.raises(KeyboardInterrupt):
    parking_floor.watch_everywhere(None, said.append, lambda services: 1 / 0, lambda params: False, nap)
  assert said == ['parking_floor: ZeroDivisionError'] * 3 and set(naps) == {1.0}
