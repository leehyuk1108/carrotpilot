"""b1_alerts: 언제 어느 쪽 시트가 울리는지, 계기판 깜빡이를 언제 알리는지, 보드와의 고리."""
import asyncio
import json
import os
import time

import pytest

from openpilot.selfdrive.carrot import b1_alerts as b1
from openpilot.selfdrive.carrot.b1_alerts import BOTH, LEFT, RIGHT, Lock, SeatRules, SignalSender

OFF = (False, False)
L, R = (True, False), (False, True)


class Road:
  def __init__(self):
    self.t, self.rules = 1000., SeatRules()

  def go(self, seconds=0.05, alert='', shown=True, blink=OFF, near=OFF, depart=OFF, lane_side=0):
    out, end = [], self.t + seconds
    while self.t < end - 1e-6:
      self.t += 0.05
      if side := self.rules.update(self.t, alert, shown and bool(alert), blink, near, depart, lane_side):
        out.append(side)
    return out


def test_every_alert_on_the_screen_shakes_both_sides_once():
  r = Road()
  assert r.go(3) == []
  assert r.go(5, 'belowSteerSpeed/warning') == [BOTH]
  assert r.go(1) == [] and r.go(1, 'greenLight/permanent') == [BOTH]
  assert r.go(1, 'trafficStopping/warning') == [BOTH]          # 다른 알림으로 바뀌면 또
  assert r.go(1) + r.go(1, 'trafficStopping/warning') == []    # 깜빡 사라졌다 다시 뜬 같은 알림
  assert r.go(4) + r.go(1, 'trafficStopping/warning') == [BOTH]
  assert r.go(5, 'gasPressedOverride/overrideLongitudinal', shown=False) == []


@pytest.mark.parametrize('side, code', [(L, LEFT), (R, RIGHT)])
def test_car_beside_with_that_blinker(side, code):
  other = side[::-1]
  r = Road()
  assert r.go(3, near=side) == [] and r.go(3, blink=side) == []
  assert r.go(3, blink=other, near=side) == []                 # 반대쪽 깜빡이
  assert r.go(5, blink=side, near=side) == [code]              # 켜져 있는 동안 한 번
  assert r.go(1, blink=side) + r.go(1, blink=side, near=side) == []
  assert r.go(3, blink=side) + r.go(1, blink=side, near=side) == [code]


def test_blocked_lane_change_alert_does_not_shake_twice():
  r = Road()
  assert r.go(.1, blink=L, near=L) + r.go(3, 'laneChangeBlocked/warning', blink=L, near=L) == [LEFT]
  r = Road()
  assert r.go(3, 'laneChangeBlocked/warning', blink=L, near=L) == [LEFT]
  r = Road()                                                    # 옆 차 신호 없이 알림만: 깜빡이 쪽
  assert r.go(1, 'laneChangeFastCar/permanent', blink=R) == [RIGHT]
  assert Road().go(1, 'laneChangeBsmAbort/warning') == [BOTH]   # 쪽을 모르면 양쪽
  r = Road()                                                    # 상관없는 알림은 방향 진동 뒤에도 울린다
  assert r.go(.5, blink=L, near=L) + r.go(1, 'fcw/permanent', blink=L, near=L) == [LEFT, BOTH]


def test_lane_departure():
  r = Road()
  assert r.go(1, depart=L) == [LEFT] and r.go(3) == [] and r.go(1, depart=R) == [RIGHT]
  r = Road()
  assert r.go(3, 'ldw/permanent', depart=R) == [RIGHT]
  r = Road()
  assert r.go(1, 'lowSpeedLaneDeparture/permanent', lane_side=LEFT) == [LEFT]
  assert Road().go(1, 'lowSpeedLaneDeparture/permanent') == [BOTH]
  assert Road().go(1, blink=L, near=L, depart=R) == [BOTH]      # 양쪽 일이 한꺼번에


def test_low_speed_side_is_the_nearer_line_the_model_sees():
  class Line:
    def __init__(self, y):
      self.y = [y]

  class Model:
    def __init__(self, left, right, probs=(0, .9, .9, 0)):
      self.laneLines, self.laneLineProbs = [Line(-5), Line(left), Line(right), Line(5)], probs
  assert b1.near_line(Model(-1.1, 1.9)) == LEFT and b1.near_line(Model(-1.9, 1.0)) == RIGHT
  assert b1.near_line(Model(-1.9, 1.9)) == 0 and b1.near_line(Model(-1.1, 1.9, (0, .2, .9, 0))) == 0


def test_cluster_arrow_follows_the_lamp_and_is_refreshed():
  s = SignalSender()
  assert s.update(0, None, False) is None
  assert s.update(1, 'left', True) == b'\x01\x01\xb0\x04'
  assert s.update(1.3, 'left', True) is None and s.update(1.4, 'left', False) == b'\x01\x00\xb0\x04'
  assert s.update(1.95, 'left', False) == b'\x01\x00\xb0\x04'    # 유효 시간(1.2초) 전에 다시
  assert s.update(2, 'right', True)[:2] == b'\x02\x01' and s.update(2.1, None, False)[:2] == b'\0\0'
  assert s.update(9, None, False) is None
  assert s.update(10, 'hazard', True)[:2] == b'\x03\x01' and s.update(10.4, 'hazard', False)[:2] == b'\x03\0' and s.update(11, None, False)[:2] == b'\0\0'


class Clock:
  t = 0.

  def __call__(self):
    return self.t

  async def sleep(self, s):
    self.t += s
    await asyncio.sleep(0)


class Board:
  def __init__(self, firmware='tx13-20261222', state='connected', fail=()):
    self.firmware, self.state, self.sent, self.fail = firmware, state, [], list(fail)

  async def send(self, op, body):
    if self.fail and self.fail.pop(0):
      raise ConnectionError
    self.sent.append((op, bytes(body)))


class Script:
  """시각에 따라 정한 값을 돌려주는 입력."""
  def __init__(self, clock, steps):
    self.clock, self.steps = clock, steps

  def read(self):
    v = dict(alert='', shown=False, blink=OFF, near=OFF, depart=OFF, lane_side=0)
    turn = (None, False)
    for start, end, change, t in self.steps:
      if start <= self.clock.t < end:
        v.update(change)
        turn = t or turn
    return v, *turn


def play(board, steps, until, **more):
  clock = Clock()
  log = []
  why = asyncio.run(b1.drive(board, Script(clock, steps), lambda: clock.t >= until, log.append, clock, clock.sleep, **more))
  return why, clock.t, log


def test_loop_sends_seat_and_arrow():
  b = Board()
  why, _, _ = play(b, [(1, 2, dict(blink=L, near=L), None), (3, 3.4, {}, ('left', True)), (3.4, 3.8, {}, ('left', False))], 6)
  assert why == 'wanted' and b.sent[0] == (b1.OP_SEAT, bytes([LEFT]))
  assert [s[1][:2] for s in b.sent[1:]] == [b'\1\1', b'\1\0', b'\0\0'] and {s[0] for s in b.sent[1:]} == {b1.OP_SIGNAL}


def test_loop_with_an_old_board_sends_nothing():
  b = Board('tx12-20261222')
  assert play(b, [(0, 9, dict(blink=L, near=L), ('left', True))], 5)[0] == 'old firmware' and not b.sent


def test_loop_gives_up_when_the_board_is_not_there_and_does_not_replay():
  b = Board(state='connecting')
  why, t, _ = play(b, [(0, 200, dict(blink=L, near=L), None)], 1e9)
  assert why == 'not found' and b1.CONNECT_S < t < b1.CONNECT_S + 1 and not b.sent


def test_loop_survives_a_failed_send():
  b = Board(fail=[True])
  why, _, log = play(b, [(1, 2, dict(depart=L), None), (4, 5, dict(depart=R), None)], 7)
  assert why == 'wanted' and b.sent == [(b1.OP_SEAT, bytes([RIGHT]))] and any('못 보냄' in x for x in log)


def test_lock_yields_to_the_b1_command(tmp_path):
  a, b = Lock(tmp_path), Lock(tmp_path)
  assert a.take() and not b.take() and not a.wanted()
  (tmp_path / 'want').touch()
  assert a.wanted()
  a.free()
  assert b.take()
  os.utime(tmp_path / 'want', (time.time() - 60,) * 2)
  assert not b.wanted()


@pytest.mark.parametrize('name, ok', [('tx13-20261222', True), ('tx20', True), ('tx12-20261222', False), ('ble3-20261222', False), ('', False), (None, False)])
def test_firmware(name, ok):
  assert b1.new_enough(name) is ok


class Remote:
  """b1_remote 대신: 세워 둔 차와 앱 명령."""
  def __init__(self, busy_until, clock):
    self.onroad, self.until, self.clock, self.test = None, busy_until, clock, (None, False)

  def set_onroad(self, value):
    self.onroad = value

  def blinking(self, t):
    return self.test

  @property
  def busy(self):
    return self.clock.t < self.until


@pytest.mark.parametrize('state, busy_until, why, ends', [
  ('connected', 0, 'wanted', 3), ('connected', 10, 'wanted', 10),            # 앱 명령을 하는 동안에는 b1 명령에 비켜 주지 않는다
  ('connecting', 0, 'not found', b1.PARKED_CONNECT_S), ('connecting', 40, 'not found', 40)])
def test_parked_loop_only_keeps_the_link(state, busy_until, why, ends):
  clock = Clock()
  board = Board(state=state)
  script = Script(clock, [])
  script.onroad = lambda: False
  script.still = lambda: True
  wanted = lambda: state == 'connected' and clock.t >= 3  # noqa: E731
  got = asyncio.run(b1.drive(board, script, wanted, lambda s: None, clock, clock.sleep, Remote(busy_until, clock)))
  assert got == why and ends <= clock.t <= ends + 1.5 and not board.sent


def test_seat_switch_does_not_stop_the_cluster_arrow():
  b = Board()
  play(b, [(1, 2, dict(depart=L), ('left', True))], 3, seat_on=lambda: False)
  assert b.sent and {op for op, _ in b.sent} == {b1.OP_SIGNAL}


def test_switch_is_on_until_the_build_knows_it():
  clock = Clock()

  class Params:
    value = KeyError()

    def get_bool(self, name):
      if isinstance(self.value, Exception):
        raise self.value
      return self.value
  p = Params()
  s = b1.Switch(p, 'LowCanSeatAlerts', clock)
  assert s() is True
  p.value = False
  assert s() is True          # 1초에 한 번만 읽는다
  clock.t += 1.1
  assert s() is False


def test_link_state_is_told_for_the_settings_page(tmp_path, monkeypatch):
  monkeypatch.setattr(b1, 'STATUS', str(tmp_path / 's.json'))
  board = Board()
  board.found = '02:00:00:00:00:01'
  play(board, [], 3)
  told = json.loads((tmp_path / 's.json').read_text())
  assert told['state'] == 'connected' and told['address'] == board.found and told['firmware'].startswith('tx')
  why, _, _ = play(Board(state='wrong key'), [], 1e9)
  assert why == 'wrong key' and json.loads((tmp_path / 's.json').read_text())['state'] == 'wrong key'


def test_the_registered_board_address(tmp_path):
  assert b1.saved_address(tmp_path) is None
  (tmp_path / 'board.json').write_text('{"address": "02:00:00:00:00:01"}')
  assert b1.saved_address(tmp_path) == '02:00:00:00:00:01'


def test_cluster_test_goes_out_and_yields_to_a_real_signal():
  clock, board = Clock(), Board('tx15-20261223')
  script = Script(clock, [(2, 4, {}, ('left', True))])
  script.onroad = script.still = lambda: True
  remote = Remote(0, clock)
  remote.test = ('hazard', True)
  asyncio.run(b1.drive(board, script, lambda: clock.t >= 3, lambda s: None, clock, clock.sleep, remote))
  sides = [body[0] for op, body in board.sent if op == b1.OP_SIGNAL]
  assert sides[0] == 3 and sides[-1] == 1 and sides == sorted(sides, reverse=True) and not [1 for op, _ in board.sent if op == b1.OP_SEAT]
