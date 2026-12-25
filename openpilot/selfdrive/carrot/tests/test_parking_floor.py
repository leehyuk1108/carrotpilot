"""parking_floor: 경사로를 세어 지하 몇 층에 세웠는지. 높이는 12/22~12/24 주행 기록에서 나온 것."""
import asyncio
import math
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot.b1_alerts import Inputs
from openpilot.selfdrive.carrot.b1_remote import CarState
from openpilot.selfdrive.carrot.parking_floor import FloorCounter, ParkingFloor, floors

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

  def motion(self):
    return self.now


def test_the_floor_is_kept_and_forgotten_with_the_drive(tmp_path):
  road, t = Road(), [0.0]
  car = CarState(tmp_path / 'car.json')
  floor = ParkingFloor(road, car, clock=lambda: t[0], wall=lambda: 1798020126.0)

  def go(seconds, *now):
    road.now = now
    for _ in range(round(seconds / 0.1)):
      t[0] += 0.1
      floor.tick()

  assert floor.tick() == 1.0 and car.floor is None
  road.on = True
  go(20, 10.0, 0.0, True)
  go(9, 4.0, -DEG, False)
  go(5, 4.0, 0.0, False)
  assert floor.tick() == 0.1 and car.floor is None
  road.on = False
  assert floor.tick() == 1.0 and car.floor == {'level': -1, 'at': 1798020126000}
  again = CarState(tmp_path / 'car.json')
  assert again.floor == car.floor and ParkingFloor(road, again).counter.base == -1   # 콤마를 다시 켜도 안다
  road.on = True
  floor.tick()
  assert CarState(tmp_path / 'car.json').floor is None   # 달리다 콤마가 꺼지면 옛 층을 보이지 않는다


def test_a_failure_does_not_stop_the_watch(tmp_path):
  road, said, naps = Road(), [], []
  road.onroad = lambda: 1 / 0

  async def nap(s):
    naps.append(s)
    if len(naps) == 3:
      raise asyncio.CancelledError

  with pytest.raises(asyncio.CancelledError):
    asyncio.run(ParkingFloor(road, CarState(tmp_path / 'car.json')).watch(said.append, nap))
  assert naps == [1.0] * 3 and said == ['parking_floor: ZeroDivisionError'] * 3


def test_motion_reads_speed_tilt_and_a_trustworthy_fix():
  class SM(dict):
    def __init__(self, gear='drive', pose=(0.0, -0.139626, 0.0), fix=True, off=3.0):
      gps = NS(hasFix=fix, horizontalAccuracy=off)
      super().__init__(carState=NS(vEgo=3.0, gearShifter=gear), carControl=NS(orientationNED=pose), gpsLocationExternal=gps,
                       gpsLocation=NS(hasFix=False, horizontalAccuracy=0.0))
      self.alive, self.recv_frame = dict.fromkeys(self, True), dict.fromkeys(self, 1)

  inputs = Inputs.__new__(Inputs)
  inputs.sm = SM()
  assert inputs.motion() == (3.0, pytest.approx(-8, abs=1e-3), True)
  inputs.sm = SM('reverse', fix=False)
  assert inputs.motion() == (-3.0, pytest.approx(-8, abs=1e-3), False)
  inputs.sm = SM(pose=(), off=400.0)
  assert inputs.motion() == (3.0, None, False)
  inputs.sm = SM()
  inputs.sm.alive['carControl'] = False
  assert inputs.motion()[1] is None
