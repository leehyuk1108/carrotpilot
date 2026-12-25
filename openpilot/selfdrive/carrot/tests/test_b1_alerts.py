"""b1_alerts: 언제 어느 쪽 시트가 울리는지, 계기판 깜빡이를 언제 알리는지, 보드와의 고리."""
import asyncio
import json
import os
import time
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import b1_alerts as b1
from openpilot.selfdrive.carrot.b1_alerts import BOTH, LEFT, RIGHT, Lock, SeatRules, SignalSender

OFF = (False, False)
L, R = (True, False), (False, True)


class Road:
  def __init__(self):
    self.t, self.rules = 1000., SeatRules()

  def go(self, seconds=0.05, alert='', shown=True, blink=OFF, near=OFF, depart=OFF, lane_side=0, colored=False):
    out, end = [], self.t + seconds
    while self.t < end - 1e-6:
      self.t += 0.05
      if side := self.rules.update(self.t, alert, shown and bool(alert), blink, near, depart, lane_side, colored):
        out.append(side)
    return out


# 12/23~12/24 주행에서 실제로 뜬 안내들. 모두 울렸더니 정신없다고 한 것(차 주인, 2026-12-25)
CALM = ['reverseGear/permanent', 'trafficStopping/warning', 'preLaneChangeRight/warning', 'preLaneChangeLeft/warning',
        'torqueNNLoad/permanent', 'driverUnresponsive1/permanent', 'alwaysLateralOn/permanent', 'alwaysLateralOff/permanent',
        'steerSensorsWaiting/permanent']


@pytest.mark.parametrize('alert', CALM)
def test_notices_do_not_shake_the_seat(alert):
  assert Road().go(5, alert) == []


@pytest.mark.parametrize(('alert', 'colored'), [
  ('fcw/permanent', True), ('accFaulted/immediateDisable', True), ('steerTempUnavailable/softDisable', True),
  ('phoneLeadClosing/warning', True), ('driverDistracted2/permanent', True), ('somethingNew/permanent', True),
  ('radarStationaryLead/warning', False), ('leadDeparting/permanent', False), ('greenLight/permanent', False)])   # 색 없이 떠도 울리는 것
def test_colored_and_go_alerts_shake_both_sides_once(alert, colored):
  r = Road()
  assert r.go(3) == [] and r.go(5, alert, colored=colored) == [BOTH]
  assert r.go(1) + r.go(1, alert, colored=colored) == []            # 깜빡 사라졌다 다시 뜬 같은 알림
  assert r.go(4) + r.go(1, alert, colored=colored) == [BOTH]
  assert Road().go(5, alert, shown=False, colored=colored) == []


@pytest.mark.parametrize(('lane_side', 'shake'), [(LEFT, LEFT), (RIGHT, RIGHT), (0, BOTH)])
def test_too_slow_to_steer_is_quiet_until_the_car_nears_a_line(lane_side, shake):
  """조향이 꺼졌다는 알림에는 조용하고, 그대로 차선을 벗어나려 하면 그쪽(모르면 양쪽)이 한 번 울린다."""
  r = Road()
  slow, line = dict(alert='belowSteerSpeed/warning', colored=True), dict(alert='lowSpeedLaneDeparture/permanent', colored=True)
  assert r.go(20, **slow) == []
  assert r.go(1.5, **line, lane_side=lane_side) == [shake]
  assert r.go(20, **slow) == []
  assert r.go(1.5, **line, lane_side=lane_side) == [shake]


@pytest.mark.parametrize(('status', 'colored'), [('normal', False), ('userPrompt', True), ('critical', True)])
def test_the_color_comes_from_the_alert_on_the_screen(status, colored):
  """화면이 색을 고르는 값(alertStatus)을 진짜 메시지에서 읽는다."""
  from openpilot.cereal import messaging
  names = ['selfdriveState', 'carState', 'driverAssistance', 'modelV2']
  data = {n: getattr(messaging.new_message(n), n) for n in names}
  ss = data['selfdriveState']
  ss.alertType, ss.alertSize, ss.alertStatus = 'x/warning', 'mid', status

  class Sub(dict):
    alive, recv_frame = dict.fromkeys(names, True), dict.fromkeys(names, 1)
    def update(self, _):
      pass

  inputs = object.__new__(b1.Inputs)
  inputs.sm, inputs.turn = Sub(data), NS(read=lambda: ('', False))
  values, _, _ = inputs.read()
  assert values['shown'] and values['colored'] is colored
  inputs.sm.alive = dict.fromkeys(names, False)                     # 메시지가 끊기면 색도 없다
  assert not inputs.read()[0]['colored']


def test_the_names_exist_in_openpilot():
  """이름이 바뀌면 조용히 안 울리게 되므로, 알림 목록에 정말 있는 이름인지 본다."""
  events = (Path(b1.__file__).parents[1] / 'selfdrived' / 'events.py').read_text(encoding='utf-8')
  for name in b1.ALSO_ALERTS | b1.QUIET_ALERTS | b1.SIDE_ALERTS:
    assert f'EventName.{name}: {{' in events, name


@pytest.mark.parametrize('side, code', [(L, LEFT), (R, RIGHT)])
def test_car_beside_with_that_blinker(side, code):
  """그쪽만 한 번. 시트가 한 번에 스스로 세 번쯤 떨므로 되풀이해 보내지 않는다."""
  other = side[::-1]
  r = Road()
  assert r.go(3, near=side) == [] and r.go(3, blink=side) == []
  assert r.go(3, blink=other, near=side) == []                 # 반대쪽 깜빡이
  assert r.go(8, blink=side, near=side) == [code]              # 켜져 있는 동안 한 번
  assert r.go(1, blink=side) + r.go(1, blink=side, near=side) == []
  assert r.go(3, blink=side) + r.go(1, blink=side, near=side) == [code]


def test_hazard_lights_beside_a_car_do_not_shake():
  assert Road().go(5, blink=(True, True), near=(True, True)) == []


def test_blocked_lane_change_alert_does_not_shake_twice():
  r = Road()
  assert r.go(.1, blink=L, near=L) + r.go(3, 'laneChangeBlocked/warning', blink=L, near=L) == [LEFT]
  assert Road().go(3, 'laneChangeBlocked/warning', blink=L, near=L) == [LEFT]
  assert Road().go(3, 'laneChangeFastCar/permanent', blink=R) == [RIGHT]   # 옆 차 신호 없이 알림만: 깜빡이 쪽
  assert Road().go(3, 'laneChangeBsmAbort/warning') == [BOTH]              # 쪽을 모르면 양쪽


def test_an_urgent_alert_is_not_lost_to_the_car_beside():
  r = Road()
  assert r.go(.5, blink=L, near=L) + r.go(4, 'fcw/permanent', blink=L, near=L, colored=True) == [LEFT, BOTH]
  assert Road().go(4, 'fcw/permanent', blink=L, near=L, colored=True) == [BOTH]   # 한꺼번에


def test_lane_departure_shakes_that_side_once():
  r = Road()
  assert r.go(3, depart=L) == [LEFT] and r.go(3) == [] and r.go(3, depart=R) == [RIGHT]
  assert Road().go(3, 'ldw/permanent', depart=R) == [RIGHT]
  assert Road().go(3, 'lowSpeedLaneDeparture/permanent', lane_side=LEFT) == [LEFT]
  assert Road().go(3, 'lowSpeedLaneDeparture/permanent') == [BOTH]
  assert Road().go(4, blink=L, near=L, depart=R) == [BOTH]                 # 양쪽 일이 한꺼번에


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
  assert s.update(1, 'left', True) == (b1.OP_SIGNAL, b'\x01\x01\xb0\x04')
  assert s.update(1.3, 'left', True) is None and s.update(1.4, 'left', False)[1] == b'\x01\x00\xb0\x04'
  assert s.update(1.95, 'left', False)[1] == b'\x01\x00\xb0\x04'    # 유효 시간(1.2초) 전에 다시
  assert s.update(2, 'right', True)[1][:2] == b'\x02\x01' and s.update(2.1, None, False)[1][:2] == b'\0\0'
  assert s.update(9, None, False, take='left') is None   # 스스로 깜빡이지 못하는 보드에는 준비를 알리지 않는다
  assert s.update(10, 'hazard', True, beat=10)[1][:2] == b'\x03\x01' and s.update(10.4, 'hazard', False, beat=10)[1][:2] == b'\x03\0'
  assert s.update(11, None, False)[1][:2] == b'\0\0'


def beat(message):
  """보드가 읽는 그대로: (쪽, 준비, 유효 시간, 보낸 때, 바깥 등이 켜지는 때)"""
  op, b = message
  assert op == b1.OP_BEAT and len(b) == 12
  return b[0], b[1], int.from_bytes(b[2:4], 'little'), int.from_bytes(b[4:8], 'little'), int.from_bytes(b[8:], 'little')


def test_a_board_that_flashes_by_itself_is_told_the_rhythm_only():
  s = SignalSender(beats=True)
  assert s.update(0, None, False) is None
  assert beat(s.update(1, None, False, take='left')) == (1, 1, 1200, 1000, 0)          # 곧 이어받는다
  assert s.update(1.4, None, False, take='left') is None and beat(s.update(1.5, None, False, take='left'))[:2] == (1, 1)
  assert beat(s.update(1.6, 'left', False, beat=1.61)) == (1, 0, 1200, 1600, 1610)
  # 켜고 끄는 때마다 알리지 않는다. 유효 시간 안에 다시 알릴 뿐이다
  told = [t for n in range(400) if (t := 1.605 + n / 100) and s.update(t, 'left', (t - 1.61) % .75 < .4, beat=1.61 + .75 * ((t - 1.26) // .75))]
  assert len(told) == 7 and all(.5 <= b - a < .52 for a, b in zip(told, told[1:]))
  # 바깥 등이 켜지는 때가 움직이면 바로 알린다
  assert beat(s.update(told[-1] + .1, 'left', True, beat=1.61 + 750 + .05))[4] == 751660
  assert beat(s.update(9, None, False)) == (0, 0, 1200, 9000, 0) and s.update(20, None, False) is None


def test_a_lamp_out_of_its_rhythm_is_followed_edge_by_edge():
  """바깥 등이 박자를 놓치면(명령 실패, 늦은 답) 보드가 혼자 깜빡이지 않게 켜고 끄는 때를 하나씩 알린다."""
  s = SignalSender(beats=True)
  assert beat(s.update(1, 'right', True, beat=1))[:2] == (2, 0)
  assert s.update(1.4, 'right', True) == (b1.OP_SIGNAL, b'\2\1\xb0\x04') and s.update(1.6, 'right', False)[1][:2] == b'\2\0'
  assert beat(s.update(2, 'right', True, beat=2))[4] == 2000 and beat(s.update(2.2, None, False))[0] == 0


def test_the_boards_clock_numbers_wrap():
  s = SignalSender(beats=True)
  assert beat(s.update(2 ** 32 / 1000 + 5, 'left', True, beat=2 ** 32 / 1000 + 4))[3:] == (5000, 4000)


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
        turn = t if t and t not in ('armed', 'R') else turn
    return v, *turn

  def lamps(self):
    return self.read()[1:]

  def reversing(self):
    return any(start <= self.clock.t < end and t == 'R' for start, end, _, t in self.steps)

  def armed(self):
    return any(start <= self.clock.t < end and t == 'armed' for start, end, _, t in self.steps)

  def rhythm(self):
    return None, 'left' if self.armed() else None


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


def test_loop_follows_the_lamps_closely_only_while_they_flash():
  """바깥 등이 바뀐 뒤 몇 천분의 1초 안에 계기판으로 나간다. 깜빡이지 않는 동안에는 전처럼 느긋하게 돈다."""
  clock, sent, naps = Clock(), [], []

  class Timed(Board):
    async def send(self, op, body):
      sent.append((clock.t, bytes(body[:2])))

  async def sleep(s):
    naps.append((clock.t, s))
    await clock.sleep(s)
  edges = [2.013, 2.413, 2.763, 3.163]
  steps = [(2, 2.013, {}, ('left', False)), (2.013, 2.413, {}, ('left', True)), (2.413, 2.763, {}, ('left', False)), (2.763, 3.163, {}, ('left', True))]
  asyncio.run(b1.drive(Timed(), Script(clock, steps), lambda: clock.t >= 4, lambda s: None, clock, sleep))
  went = [t for a, b in zip(sent, sent[1:]) for t in [b[0]] if a[1] != b[1]]
  assert [b for _, b in sent][-1] == b'\0\0' and len(went) == len(edges)
  assert all(0 <= t - e <= b1.FOLLOW_S + 1e-6 for t, e in zip(went[1:], edges[1:]))
  assert {s for t, s in naps if t < 1.9 or t > 3.3} == {b1.LOOP_S} and b1.FOLLOW_S in {s for t, s in naps if 2.1 < t < 3.1}


def test_loop_looks_closely_before_the_comma_takes_the_lever_over():
  """운전자의 깜빡이가 꺼지는 순간 이어지는 첫 번째 불도 늦지 않게 계기판으로 간다."""
  clock, sent = Clock(), []

  class Timed(Board):
    async def send(self, op, body):
      sent.append((clock.t, bytes(body[:2])))
  steps = [(1, 3.013, dict(blink=L), 'armed'), (3.013, 3.4, {}, ('left', True))]
  asyncio.run(b1.drive(Timed(), Script(clock, steps), lambda: clock.t >= 4, lambda s: None, clock, clock.sleep))
  assert sent[0][1] == b'\1\1' and 0 <= sent[0][0] - 3.013 <= b1.FOLLOW_S + b1.LOOP_S / 5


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
    self.onroad, self.until, self.clock, self.shown = None, busy_until, clock, []

  def set_onroad(self, value):
    self.onroad = value

  def signalled(self, side, lit):
    self.shown.append((side, lit))

  async def follow_reverse(self, reversing):
    self.reversing = reversing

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


# ── 후진 비상등(보드 tx25부터 바깥 등과 계기판을 보드가 같이) ──
NEW = 'tx25-20261225'
ON, END = (b1.OP_HAZARD, bytes([2, 0xB0, 4])), (b1.OP_HAZARD, bytes([0, 0xB0, 4]))


def hazard_times(steps, until, firmware=NEW, **more):
  clock, sent = Clock(), []

  class Timed(Board):
    async def send(self, op, body):
      await super().send(op, body)
      sent.append((round(clock.t, 2), op, bytes(body)))
  board = Timed(firmware, fail=more.pop('fail', ()))
  asyncio.run(b1.drive(board, Script(clock, steps), lambda: clock.t >= until, lambda s: None, clock, clock.sleep, **{'reverse': lambda: 2, **more}))
  return sent


def test_hazards_flash_while_reversing():
  """R에 0.5초 머문 뒤 켜고, 유효 시간(1.2초)이 지나기 전에 계속 다시 알리고, R에서 나오면 바로 끈다."""
  got = hazard_times([(1, 6, {}, 'R')], 9)
  assert {(op, body) for _, op, body in got} == {ON, END}
  on = [t for t, *m in got if tuple(m) == ON]
  assert 1.5 <= on[0] <= 1.6 and max(b - a for a, b in zip(on, on[1:], strict=False)) <= .6
  assert got[-1][1:] == END and 6 <= got[-1][0] <= 6.1 and [m for _, *m in got].count(list(END)) == 1


def test_passing_through_reverse_does_not_flash():
  assert hazard_times([(1, 1.4, {}, 'R'), (3, 3.45, {}, 'R')], 6) == []


@pytest.mark.parametrize('more', [{'reverse': lambda: 0}, {'firmware': 'tx24-20261224'}])
def test_no_hazards_when_switched_off_or_the_board_is_older(more):
  assert hazard_times([(1, 6, {}, 'R')], 8, **more) == []


def test_switching_off_in_reverse_ends_the_hazards():
  on = [2]
  clock, b = Clock(), Board(NEW)

  def wanted():
    on[0] = 2 if clock.t < 3 else 0
    return clock.t >= 5
  asyncio.run(b1.drive(b, Script(clock, [(1, 5, {}, 'R')]), wanted, lambda s: None, clock, clock.sleep, reverse=lambda: on[0]))
  assert b.sent[0] == ON and b.sent[-1] == END and b.sent.count(END) == 1


def test_the_commas_own_turn_signal_goes_before_the_reverse_hazards():
  """콤마가 동글로 바깥 등을 켜는 동안에는 보드에 비상등을 시키지 않는다. 두 길이 같은 등을 다른 박자로 켜지 않게."""
  got = hazard_times([(1, 6, {}, 'R'), (2.5, 4, {}, ('hazard', True))], 8)
  hazard = [(t, body[0]) for t, op, body in got if op == b1.OP_HAZARD]
  assert [on for t, on in hazard if 2.5 <= t < 4.4] == [0] and any(on and t >= 4.4 for t, on in hazard)


def hud_hazard(steps, until, lit=2, how=lambda: 2, gone=None):
  """외장 계기판에 알린 것 [(때, since)]. lit 보드가 켜졌다고 알리는 때, gone 연결이 끊기는 때."""
  clock, b, told = Clock(), Board(NEW), []
  b.hazard_lit = None

  def wanted():
    if lit <= clock.t and b.hazard_lit is None and gone is None:
      b.hazard_lit = b1.hazard_lit('[live] HAZARD lit gear=2 ms=93', lit, None)
    return clock.t >= until

  class Told(b1.HazardTold):
    def update(self, t, since):
      before = self.at
      super().update(t, since)
      if self.at != before:
        told.append((round(t, 2), since, json.loads(open(self.path).read())['since']))
  original, b1.HazardTold = b1.HazardTold, Told
  try:
    asyncio.run(b1.drive(b, Script(clock, steps), wanted, lambda s: None, clock, clock.sleep, reverse=how))
  finally:
    b1.HazardTold = original
  assert all(since == written for _, since, written in told)
  return [(t, since) for t, since, _ in told]


def test_the_outer_cluster_hears_of_the_reverse_hazards():
  """보드가 켜졌다고 한 때부터, 유효 시간이 지나기 전에 다시 알리고, R에서 나오면 바로 끝을 알린다."""
  got = hud_hazard([(1, 6, {}, 'R')], 8)
  assert 2 <= got[0][0] <= 2.6 and {since for _, since in got[:-1]} == {2}
  assert max(b[0] - a[0] for a, b in zip(got, got[1:], strict=False)) <= .6 and got[-1][1] is None and 6 <= got[-1][0] <= 6.1


@pytest.mark.parametrize('more', [{'how': lambda: 1}, {'how': lambda: 0}, {'lit': 99}])
def test_the_outer_cluster_stays_dark_when_the_cars_own_would(more):
  """외부만 고른 때, 끈 때, 차가 받아 주지 않아 등이 켜지지 않은 때."""
  assert hud_hazard([(1, 6, {}, 'R')], 8, **more) == []


def test_what_the_board_says_about_the_hazards():
  lit = lambda text, before=5.: b1.hazard_lit('[live] HAZARD ' + text, 7., before)  # noqa: E731
  assert lit('lit gear=2 ms=93') == 7 and lit('plain light=00C0261501') == 5
  assert lit('off sent=14 seen=14') is lit('no_reaction gear=2 ms=900') is lit('stopped gear=2 ms=9') is None


def test_reverse_hazards_come_back_after_a_failed_send():
  got = hazard_times([(1, 6, {}, 'R')], 8, fail=[True])
  assert got[0][1:] == ON and got[0][0] <= 2.2 and got[-1][1:] == END


def test_outside_lamps_only_and_a_change_of_mind_in_reverse():
  """웹설정에서 고른 그대로(1 외부만, 2 내외부) 보드에 알리고, 후진 중에 바꾸면 끄지 않고 바로 따라간다."""
  assert {body[0] for _, _, body in hazard_times([(1, 6, {}, 'R')], 8, reverse=lambda: 1)} == {1, 0}
  clock, b, how = Clock(), Board(NEW), [1]

  def wanted():
    how[0] = 1 if clock.t < 3 else 2
    return clock.t >= 7
  asyncio.run(b1.drive(b, Script(clock, [(1, 5, {}, 'R')]), wanted, lambda s: None, clock, clock.sleep, reverse=lambda: how[0]))
  modes = [body[0] for _, body in b.sent]
  assert modes == sorted(modes[:-1]) + [0] and set(modes) == {0, 1, 2}


@pytest.mark.parametrize(('stored', 'how'), [(0, 0), (1, 1), (2, 2), (3, 0), (-1, 0), (KeyError(), 0)])
def test_the_reverse_choice_of_the_settings_page(stored, how):
  class Params:
    def get_int(self, name):
      assert name == 'LowCanReverseHazard'
      if isinstance(stored, Exception):
        raise stored
      return stored
  assert b1.ReverseChoice(Params(), Clock())() == how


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


def test_what_went_to_the_cluster_is_told():
  clock, board = Clock(), Board('tx15-20261223')
  script = Script(clock, [(1, 2, {}, ('left', True))])
  script.onroad = lambda: True
  remote = Remote(0, clock)
  asyncio.run(b1.drive(board, script, lambda: clock.t >= 3, lambda s: None, clock, clock.sleep, remote))
  sent = [(body[0], bool(body[1])) for op, body in board.sent if op == b1.OP_SIGNAL]
  assert sent[0] == (1, True) and sent[-1] == (0, False) and remote.shown == [(1, True), (0, False)]


def test_a_board_that_flashes_by_itself_hears_of_start_and_end_only():
  """켜고 끄는 때마다 보내지 않아도, 깜빡이 연동 시험은 깜빡인 횟수를 그대로 듣는다."""
  clock, board = Clock(), Board('tx24-20261224')
  flashes = [(3 + n * .75, 3.4 + n * .75, {}, ('left', True)) for n in range(4)]
  script = Script(clock, [(1, 3, dict(blink=L), 'armed'), (3, 6, {}, ('left', False)), *flashes])
  script.rhythm = lambda: (3.0 if 3 <= clock.t < 6 else None, 'left' if clock.t < 3 and clock.t >= 1 else None)
  script.onroad = lambda: True
  remote = Remote(0, clock)
  asyncio.run(b1.drive(board, script, lambda: clock.t >= 7, lambda s: None, clock, clock.sleep, remote))
  went = [beat(m) for m in board.sent]
  assert [k for n, k in enumerate(w[:2] for w in went) if not n or went[n - 1][:2] != k] == [(1, 1), (1, 0), (0, 0)]
  assert len(went) <= 13 and all(w[4] == 3000 for w in went if w[:2] == (1, 0)) and went[-1][0] == 0
  assert sum(lit for _, lit in remote.shown) == 4 and remote.shown[-1] == (0, False)


def test_a_failed_beat_is_sent_again():
  clock, board = Clock(), Board('tx24-20261224', fail=[True])
  script = Script(clock, [(1, 1.4, {}, ('left', True))])
  script.rhythm = lambda: (1.0, None)
  asyncio.run(b1.drive(board, script, lambda: clock.t >= 1.3, lambda s: None, clock, clock.sleep))
  kind, _, _, sent, on = beat(board.sent[0])
  assert kind == 1 and on == 1000 and 1000 < sent <= 1000 + 1000 * (b1.LOOP_S + b1.FOLLOW_S) * 2


# ── 이 콤마로 앱이 쓸 수 있는 길 ──
class Settings(dict):
  def get(self, name):
    return super().get(name)

  def get_bool(self, name):
    return self[name]


@pytest.mark.parametrize('board', [True, False])
@pytest.mark.parametrize('dongle', [True, False])
def test_links_tell_what_is_registered(tmp_path, monkeypatch, board, dongle):
  from openpilot.selfdrive.carrot import obd_control as oc
  monkeypatch.setattr(b1, 'HOME', tmp_path)
  monkeypatch.setattr(oc, 'ADDRESS_PATH', str(tmp_path / 'dongle'))
  monkeypatch.setattr(oc, '_gm_models', lambda: {'CHEVROLET_TRAVERSE', 'CHEVROLET_BOLT_EUV'})
  if board:
    (tmp_path / 'key').write_text('00' * 16)
  if dongle:
    (tmp_path / 'dongle').write_text('AA:BB:CC:DD:EE:FF')
  on = Settings(CarName='CHEVROLET_TRAVERSE', LowCanPhone=True)
  assert b1.links(on) == {'lowCan': board, 'obd': dongle} == b1.links(Settings(LowCanPhone=True)) == b1.links(Settings(CarName=b'CHEVROLET_BOLT_EUV', LowCanPhone=True))
  assert b1.links(Settings(CarName='HYUNDAI_IONIQ_5', LowCanPhone=True)) == {'lowCan': False, 'obd': False}
  assert b1.links(Settings(CarName='CHEVROLET_TRAVERSE', LowCanPhone=False)) == {'lowCan': False, 'obd': False}


def test_a_broken_key_is_no_board(tmp_path):
  assert b1.read_key(tmp_path) is None
  for text in ('', 'xyz'):
    (tmp_path / 'key').write_text(text)
    assert b1.read_key(tmp_path) is None
  (tmp_path / 'key').write_text('0a0b\n')
  assert b1.read_key(tmp_path) == b'\n\x0b'


def test_without_a_board_it_waits_until_one_is_registered(tmp_path, monkeypatch):
  monkeypatch.setattr(b1, 'HOME', tmp_path)
  told, turns = [], []

  async def sleep(s):
    turns.append(s)
    if len(turns) == 3:
      (tmp_path / 'key').write_text('0a0b')
  inputs = NS(sm=NS(update=lambda t: None), onroad=lambda: len(turns) == 2)
  asyncio.run(b1.without_board(NS(set_onroad=told.append), inputs, sleep))
  assert told == [False, False, True]
