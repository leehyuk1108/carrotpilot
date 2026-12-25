#!/usr/bin/env python3
"""운전석 시트 진동과 계기판 깜빡이 표시를 Carrot-B1 보드에 시킨다 (차 주인 요청, 2026-12-22).

시트 진동:
- 양쪽은 화면에 주황색이나 빨간색으로 뜨는 경고(alertStatus userPrompt, critical)와 ALSO_ALERTS(전방 물체, 앞차 출발, 초록불)에 울린다.
  느려서 조향이 꺼졌다는 주황색 알림(QUIET_ALERTS)만 뺀다. 그때 차선을 벗어나려 하면 저속 차선 알림이 울린다.
  후진, 신호 정지, 차선 변경 대기 같은 색 없는 안내는 울리지 않는다. 모두 울렸더니 정신없다고 했다(차 주인, 2026-12-25).
- 차선 이탈(driverAssistance, 저속 차선 알림)과, 옆 차가 감지되는데 그쪽 깜빡이가 켜진 때는 그쪽만 울린다. 비상등은 치지 않는다.
  같은 일로 뜨는 화면 알림(ldw, laneChangeBlocked 등)이 또 울리지 않는다.
- 한 번 보내면 시트가 스스로 세 번쯤 이어서 떤다(차 주인이 앱 버튼으로 느낀 것, 같은 신호). 여러 번 보내지 않는다.
계기판 깜빡이: obd_control이 OBD 동글로 바깥 등만 깜빡이는 동안(차 스스로는 모른다) 같은 박자로 계기판 화살표를 켠다.
보드 tx24부터는 보드가 스스로 깜빡인다. 여기서는 준비(곧 운전자의 깜빡이를 이어받는다)·시작·끝과 바깥 등이 켜지는 때만 알린다.
블루투스가 늦어도 박자가 흔들리지 않는다. 바깥 등이 박자를 놓치면(명령 실패, 늦은 답) 그동안은 앞 판처럼 켜고 끄는 때를 하나씩 알린다.
후진 비상등(차 주인 요청, 2026-12-25): R에 있는 동안 보드(tx25 이상)가 바깥 비상등을 스스로 깜빡인다. 계기판까지 켤지는 차 주인이 웹설정에서 고른다
(LowCanReverseHazard: 0 꺼짐, 1 외부만, 2 내외부). 여기서는 고른 것과 끄기만 알린다.
원격 요청(온스타) 신호를 쓰므로 OBD 동글이 없어도 되고, 운전자가 레버나 비상등을 쓰면 보드가 바로 물러난다.
내외부를 고르면 외장 계기판(콤마나 젯슨이 그리는 것)에도 알린다(HazardTold).
바깥 등과 계기판은 늘 한 세트다(차 주인 규칙, AGENTS.md). 차로 변경, 웹 리모컨의 좌·우 단추와 비상등이 모두 이 길을 탄다.
차체 제어기의 깜빡이 상태(0x140)는 그대로라서 carState에는 나타나지 않고, 차로 변경 판단에 되돌아오지 않는다
(2026-12-22 20:11 주행 기록에서 확인).

보드(펌웨어 tx13 이상)는 이것들을 정해진 신호로만 만들고, 여기서 소식이 끊기면 표시를 스스로 끈다. 조향·가감속에는 쓰지 않는다.
진동과 깜빡이는 주행 중에만 한다. 세워 둔 동안에는 같은 연결로 휴대폰 앱의 차량 명령을 하고 차 상태를 올린다(b1_remote).
보드 키(/data/carrot-b1/key)가 있는 GM 차에서 돈다. 키는 당근웹 설정 → 외부 연결 기기에서 보드를 등록하면 생긴다(server/features/lowcan.py).
보드 없이 OBD 동글과 wayon key만 있으면, 동글로 되는 앱 명령(창문·썬루프·경적)과 상태만 맡는다(without_board).
같은 콤마의 b1 명령이나 그 등록 화면이 보드를 쓰려 하면(want 파일) 비켜 준다.
지하 몇 층에 세웠는지도 여기서 센다(parking_floor). 이 프로그램이 돌지 않는 차에서는 wayon_cloud_uploader가 센다.
세워 둔 동안 보드 펌웨어가 저장소에 든 것보다 낮으면 같은 연결로 저절로 올린다(b1_update).
설정: LowCanSeatAlerts(시트 진동), LowCanPhone(휴대폰 앱), LowCanReverseHazard(후진 비상등 0~2, 기본 꺼짐).
계기판 깜빡이를 따로 끄는 설정은 없다. 바깥 등과 한 세트이기 때문이다.
"""
import asyncio
import fcntl
import json
import os
import re
import time
from contextlib import suppress
from functools import partial
from pathlib import Path

from openpilot.selfdrive.carrot.parking_floor import GPS, Motion, ParkingFloor

HOME = Path('/data/carrot-b1')
STATUS = '/dev/shm/b1-board.json'   # 당근웹 설정 화면이 읽는 연결 상태
HUD_HAZARD = '/dev/shm/b1-hazard.json'   # 외장 계기판이 읽는 후진 비상등(cluster_obd_turn.BoardHazardReader)
LEFT, RIGHT, BOTH = 1, 2, 3
SIDES = {'left': LEFT, 'right': RIGHT, 'hazard': BOTH}   # obd_control이 알리는 이름. 비상등은 보드 tx15부터(앞 판은 받지 않는다)
OP_SIGNAL, OP_SEAT, OP_BEAT, MIN_FIRMWARE, BEAT_FIRMWARE = 0x32, 0x33, 0x34, 13, 24
OP_HAZARD, HAZARD_FIRMWARE = 0x35, 25   # 바깥 비상등(고르면 계기판도)을 보드가 스스로
SIGNAL_TTL_MS, SIGNAL_REFRESH_S = 1200, 0.5
REVERSE_AFTER_S = 0.5   # P에서 D로 갈 때 R을 스쳐 지나가는 동안에는 깜빡이지 않는다
BEAT_S, BEAT_MOVED_S = 0.75, 0.02   # 바깥 등의 박자(obd_control의 BLINK_ON_S + BLINK_OFF_S). 이만큼 움직였으면 바로 다시 알린다
LOOP_S, PARKED_LOOP_S = 0.05, 0.5
FOLLOW_S = 0.005     # 콤마가 깜빡이를 켜는 동안 등이 바뀌는 때를 이만큼마다 본다. 늦으면 계기판이 바깥 등과 어긋나 보인다(12/23 차에서)
REARM_S = 2.0        # 이탈·옆 차가 이만큼 사라졌다 다시 나타나야 새 일로 친다
SAME_ALERT_S = 3.0   # 같은 알림이 깜빡이듯 다시 뜨면 한 번으로 친다
SAME_CAUSE_S = 1.5   # 방향 진동 뒤 이 안에 같은 까닭의 화면 알림이 뜨면 또 울리지 않는다
CONNECT_S, PAUSE_S, WANT_S = 75, 60, 20   # 보드가 안 보이면 이만큼 찾고 쉰다(계속 훑으면 다른 블루투스에 방해된다)
PARKED_CONNECT_S, PARKED_PAUSE_S = 25, 300   # 세워 둔 동안. 폰 거리 재기를 방해하지 않게 짧게 찾고, 명령이 오면 바로 다시 찾는다
# 방향이 있는 화면 알림. 왼쪽·오른쪽 어느 쪽인지 알 수 있으면 그쪽만 울린다.
LANE_ALERTS = {'ldw', 'lowSpeedLaneDeparture'}
SIDE_ALERTS = LANE_ALERTS | {'laneChangeBlocked', 'laneChangeFastCar', 'laneChangeBsmAbort'}
# 색 없이 떠도 양쪽을 울릴 알림. 앞차 출발과 초록불은 정차 한 번에 한 번만 뜬다(selfdrived stop_depart_notice). 차 주인 요청, 2026-12-25
ALSO_ALERTS = {'radarStationaryLead', 'leadDeparting', 'greenLight'}
QUIET_ALERTS = {'belowSteerSpeed'}   # 막히는 길에서 느려질 때마다 뜬다(차 주인 요청, 2026-12-25)


class SeatRules:
  """언제 어느 쪽을 울릴지. 시각과 값만 받는 계산이라 기록으로 그대로 되짚을 수 있다."""

  def __init__(self):
    self.seen = {}              # (까닭, 쪽) → 마지막으로 그랬던 때
    self.alert, self.alert_at = '', {}
    self.sided_at = -1e9

  def _new(self, t, key, active):
    """이제 막 시작됐는가."""
    if not active:
      return False
    before, self.seen[key] = self.seen.get(key, -1e9), t
    return t - before > REARM_S

  def update(self, t, alert, shown, blink, near, depart, lane_side=0, colored=False):
    """alert 알림 이름(alertType), shown 화면에 뜨는가, colored 주황색이나 빨간색인가, blink·near·depart (왼쪽, 오른쪽),
    lane_side 저속 때 가까운 차선 쪽. 울릴 쪽을 돌려준다(0 없음)."""
    blink = (False, False) if all(blink) else blink   # 비상등은 옆으로 가겠다는 뜻이 아니다
    side = 0
    for n, bit in enumerate((LEFT, RIGHT)):
      if self._new(t, ('near', bit), blink[n] and near[n]) | self._new(t, ('depart', bit), depart[n]):
        side |= bit
    alert = alert if shown else ''
    fresh = alert != self.alert and alert and t - self.alert_at.get(alert, -1e9) > SAME_ALERT_S
    self.alert = alert
    if alert:
      self.alert_at[alert] = t
    name = alert.split('/')[0]
    if fresh and name not in SIDE_ALERTS | QUIET_ALERTS and (colored or name in ALSO_ALERTS):
      return BOTH
    if not side and fresh and name in SIDE_ALERTS and t - self.sided_at > SAME_CAUSE_S:
      sides = [depart, (lane_side == LEFT, lane_side == RIGHT)] if name in LANE_ALERTS else [(blink[0] and near[0], blink[1] and near[1]), blink]
      side = next((LEFT if left else RIGHT for left, right in sides if left != right), 0)
      if not side:
        return BOTH
    if side:
      self.sided_at = t
    return side


class SignalSender:
  """계기판 깜빡이: 바뀐 때 바로, 켜져 있는 동안은 유효 시간이 지나기 전에 다시 알린다. (명령, 내용)을 돌려주고, 보낼 것이 없으면 None.
  beats: 보드가 스스로 깜빡인다(tx24부터). 그때는 쪽과 바깥 등이 켜지는 때만 알린다."""

  def __init__(self, beats=False):
    self.beats = beats
    self.last, self.at, self.beat = (0, False), -1e9, 0.0

  def update(self, t, side, lit, beat=None, take=None):
    """beat 바깥 등이 켜지는 때(박자를 놓쳤으면 None), take 곧 이어받을 쪽. 시각은 모두 time.monotonic."""
    side = SIDES.get(side, 0)
    if not self.beats or side and beat is None:
      now, beat = (side, bool(side and lit)), None
    else:
      now = (side, 'beat') if side else (SIDES[take], 'take') if take else (0, False)
    moved = abs((beat - self.beat + BEAT_S / 2) % BEAT_S - BEAT_S / 2) > BEAT_MOVED_S if now[1] == 'beat' else False
    if now == self.last and not moved and not (now[0] and t - self.at >= SIGNAL_REFRESH_S):
      return None
    self.last, self.at, self.beat = now, t, beat or 0.0
    ttl = SIGNAL_TTL_MS.to_bytes(2, 'little')
    if not self.beats or now[1] in (True, False) and now[0]:
      return OP_SIGNAL, bytes([now[0], now[1]]) + ttl
    ms = lambda s: (int(s * 1000) & 0xffffffff).to_bytes(4, 'little')  # noqa: E731
    return OP_BEAT, bytes([now[0], now[1] == 'take']) + ttl + ms(t) + ms(self.beat)


class ReverseHazard:
  """후진 비상등: 켜져 있는 동안은 유효 시간이 지나기 전에 다시 알린다. (명령, 내용)을 돌려주고, 보낼 것이 없으면 None.
  박자와 바깥 등·계기판 맞추기, 운전자에게 물러나기는 보드가 한다. 소식이 끊기면 보드가 스스로 끈다."""

  def __init__(self):
    self.since, self.now, self.at = None, 0, -1e9

  def update(self, t, how):
    """how 0 하지 않음, 1 바깥 비상등만, 2 계기판도 같이."""
    self.since = None if not how else t if self.since is None else self.since
    now = how if how and t - self.since >= REVERSE_AFTER_S else 0
    if now == self.now and not (now and t - self.at >= SIGNAL_REFRESH_S):
      return None
    self.now, self.at = now, t
    return OP_HAZARD, bytes([now]) + SIGNAL_TTL_MS.to_bytes(2, 'little')


class HazardTold:
  """후진 비상등을 외장 계기판에도 보이게 파일로 알린다. 차는 이 비상등을 carState에 알리지 않는다. 보드가 처음 켜졌다고 알린 때(since)를 적으면
  외장 계기판이 그때부터 같은 박자로 그린다. 바뀐 때 바로, 켜져 있는 동안은 유효 시간이 지나기 전에 다시 적는다."""

  def __init__(self, path=None):
    self.path, self.since, self.at = path or HUD_HAZARD, None, -1e9

  def update(self, t, since):
    if since == self.since and (since is None or t - self.at < SIGNAL_REFRESH_S):
      return
    self.since, self.at = since, t
    with suppress(OSError):
      with open(self.path + '.tmp', 'w') as f:
        json.dump({'mono': t, 'since': since}, f)
      os.replace(self.path + '.tmp', self.path)


def hazard_lit(text, t, before):
  """보드의 소식([live] HAZARD …)으로 아는, 후진 비상등이 처음 켜진 때. 꺼졌거나 차가 받아 주지 않으면 None."""
  what = text.removeprefix('[live] HAZARD ').split(' ')[0]
  return t if what == 'lit' else before if what == 'plain' else None


def near_line(model, limit=1.3):
  """저속 차선 알림에는 방향이 없다. 모델이 본 두 차선 가운데 더 가까운 쪽."""
  from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET
  lines, probs = model.laneLines, model.laneLineProbs
  if len(lines) < 3 or len(probs) < 3 or not len(lines[1].y) or not len(lines[2].y):
    return 0
  left = -(lines[1].y[0] + CAMERA_OFFSET) if probs[1] > .5 else 99
  right = lines[2].y[0] + CAMERA_OFFSET if probs[2] > .5 else 99
  return 0 if min(left, right) > limit or left == right else LEFT if left < right else RIGHT


def new_enough(firmware, least=MIN_FIRMWARE):
  m = re.match(r'tx(\d+)', firmware or '')
  return bool(m) and int(m[1]) >= least


class Switch:
  """웹설정 스위치. 1초마다 다시 읽는다. 아직 이 설정을 모르는 빌드(재부팅해 다시 빌드되기 전)에서는 기본값(unknown)으로 친다."""

  def __init__(self, params, name, clock=time.monotonic, unknown=True):
    self.params, self.name, self.clock, self.unknown, self.on, self.at = params, name, clock, unknown, unknown, -1e9

  def read(self):
    return bool(self.params.get_bool(self.name))

  def __call__(self):
    if self.clock() - self.at >= 1:
      self.at = self.clock()
      try:
        self.on = self.read()
      except Exception:
        self.on = self.unknown
    return self.on


class ReverseChoice(Switch):
  """웹설정의 후진 비상등: 0 꺼짐, 1 외부만, 2 내외부. 모르는 값이나 아직 이 설정을 모르는 빌드에서는 꺼짐."""

  def __init__(self, params, clock=time.monotonic):
    super().__init__(params, 'LowCanReverseHazard', clock, unknown=0)

  def read(self):
    value = int(self.params.get_int(self.name))
    return value if value in (1, 2) else 0


def read_key(home=None):
  """등록한 보드의 키. 없으면 None."""
  try:
    return bytes.fromhex(((home or HOME) / 'key').read_text().strip()) or None
  except (OSError, ValueError):
    return None


def links(params):
  """이 콤마로 휴대폰 앱이 쓸 수 있는 길. 앱은 이것을 보고 되는 기능만 보인다. 등록했는지만 보고, 지금 붙어 있는지는 따지지 않는다."""
  from openpilot.selfdrive.carrot.obd_control import ADDRESS_PATH, is_gm, saved_address
  model = params.get('CarName')
  model = model.decode('utf-8', 'replace') if isinstance(model, bytes) else model
  usable = (not model or is_gm(model)) and Switch(params, 'LowCanPhone')()
  return {'lowCan': usable and read_key() is not None, 'obd': usable and saved_address(ADDRESS_PATH) is not None}


def tell(state, firmware=None, address=None, path=None, **more):
  """설정 화면에 보이는 연결 상태. 붙어 있거나 찾는 동안에는 1초쯤마다 다시 쓴다."""
  path = path or STATUS
  with suppress(OSError):
    with open(path + '.tmp', 'w') as f:
      json.dump({'mono': time.monotonic(), 'state': state, 'firmware': firmware, 'address': address, **more}, f)
    os.replace(path + '.tmp', path)


class Lock:
  """b1 명령과 같은 잠금 파일. 같은 콤마에서는 한 번에 하나만 보드에 붙는다."""

  def __init__(self, home=HOME):
    self.home, self.file = home, None

  def take(self):
    f = open(self.home / 'lock', 'w')
    try:
      fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      f.close()
      return False
    self.file = f
    return True

  def free(self):
    if self.file:
      self.file.close()
      self.file = None

  def wanted(self, now=None):
    try:
      return 0 <= (now or time.time()) - os.stat(self.home / 'want').st_mtime < WANT_S
    except OSError:
      return False


class Inputs:
  """콤마 메시지에서 규칙에 넣을 값만 꺼낸다."""

  def __init__(self):
    from openpilot.cereal import messaging
    from openpilot.selfdrive.carrot.cluster.cluster_obd_turn import ObdTurnReader
    self.sm = messaging.SubMaster(['selfdriveState', 'carState', 'driverAssistance', 'modelV2', 'deviceState', 'carControl', *GPS])
    self.turn = ObdTurnReader(sides=tuple(SIDES), read_s=0)

  def lamps(self):
    """콤마가 깜빡이는 쪽과 지금 켜진 순간인지."""
    return self.turn.read()

  def armed(self):
    """콤마가 곧 운전자의 깜빡이를 이어받는가."""
    return self.turn.armed

  def rhythm(self):
    """바깥 등이 켜지는 때와, 곧 이어받을 준비가 된 쪽."""
    return self.turn.beat, self.turn.take

  def reversing(self):
    """기어가 R인가."""
    return bool(self.sm.alive['carState'] and self.sm.recv_frame['carState'] > 0 and str(self.sm['carState'].gearShifter) == 'reverse')

  def onroad(self):
    """시동이 켜져 있나. 아직 모르면 None."""
    return bool(self.sm['deviceState'].started) if self.sm.recv_frame['deviceState'] > 0 else None

  def read(self):
    self.sm.update(0)
    fresh = lambda name: self.sm.alive[name] and self.sm.recv_frame[name] > 0  # noqa: E731
    ss, cs, da = self.sm['selfdriveState'], self.sm['carState'], self.sm['driverAssistance']
    side, lit = self.lamps()
    car, state = fresh('carState'), fresh('selfdriveState')
    alert = ss.alertType if state else ''
    return dict(
      alert=alert, shown=state and str(ss.alertSize) != 'none',
      colored=state and str(ss.alertStatus) in ('userPrompt', 'critical'),
      blink=(car and cs.leftBlinker or side == 'left', car and cs.rightBlinker or side == 'right'),
      near=(car and cs.leftBlindspot, car and cs.rightBlindspot),
      depart=(da.leftLaneDeparture, da.rightLaneDeparture) if fresh('driverAssistance') else (False, False),
      lane_side=near_line(self.sm['modelV2']) if alert.startswith('lowSpeedLaneDeparture') and fresh('modelV2') else 0,
    ), side, lit


async def rest(inputs, lamps, seconds, clock, sleep):
  """고리가 한 번 쉬는 동안. 깜빡이는 중이거나 곧 이어받을 참이면 등이 바뀌자마자 깬다."""
  if not lamps[0] and not inputs.armed():
    return await sleep(seconds)
  end = clock() + seconds
  while clock() < end:
    await sleep(FOLLOW_S)
    if inputs.lamps() != lamps:
      return


async def drive(board, inputs, wanted, log, clock=time.monotonic, sleep=asyncio.sleep, remote=None, seat_on=lambda: True, updater=None,
                reverse=lambda: 0):
  """붙어 있는 동안 도는 고리. b1 명령이 보드를 원하거나 너무 오래 못 붙으면 끝난다(까닭을 돌려준다).
  remote가 있고 세워 둔 동안에는 천천히 돌며 연결만 지킨다. 앱 명령을 하는 중에는 끝까지 연결을 놓지 않는다."""
  rules, signal, hazard, lost, ready, tick, told, refused, old = SeatRules(), SignalSender(), ReverseHazard(), clock(), False, 0, None, False, False
  shown = 0, False   # 계기판에 보이는 것(쪽, 켜진 순간)
  hud = HazardTold()
  while True:
    t = clock()
    refused = board.state != 'connected' and (refused or board.state == 'wrong key')
    state = ('connected' if ready else 'old firmware' if old else 'searching') if board.state == 'connected' else 'wrong key' if refused else 'searching'
    if told is None or told[0] != state or t - told[1] >= 1:
      told = state, t
      tell(state, getattr(board, 'firmware', None), getattr(board, 'found', None), **(updater.told() if updater else {}))
    values, side, lit = inputs.read()
    if remote:
      remote.set_onroad(inputs.onroad())
      remote.calm = lambda: not inputs.lamps()[0] and not inputs.armed()   # 깜빡이를 켜는 동안에는 상태를 읽지 않는다
    parked = remote is not None and remote.onroad is False
    seat = rules.update(t, **values)            # 못 붙은 동안의 일은 지나간 것으로 친다. 붙자마자 몰아 울리지 않는다
    if board.state == 'connected':
      lost = t
      if not ready and not old and getattr(board, 'firmware', None) is not None:
        ready = new_enough(board.firmware)
        log(f"b1_alerts: 보드 {board.firmware} {'준비됨' if ready else '펌웨어가 낮아 쓰지 않음'}")
        old = not ready
        if old and not (updater and updater.newer):   # 올릴 새 펌웨어가 있으면 붙어서 때를 기다린다
          return 'old firmware'
      if updater and board.firmware is not None:
        updater.tick(parked, bool(remote and remote.busy))
      if ready:
        try:
          if remote:
            await remote.follow_reverse(inputs.reversing())
          if seat and seat_on():
            await board.send(OP_SEAT, bytes([seat]))
          signal.beats = new_enough(board.firmware, BEAT_FIRMWARE)
          if (message := signal.update(clock(), side, lit, *inputs.rhythm())) is not None:
            await board.send(*message)
          # 콤마가 동글로 깜빡이는 동안(차로 변경, 웹 비상등)에는 그쪽이 먼저다
          if new_enough(board.firmware, HAZARD_FIRMWARE) and (message := hazard.update(clock(), reverse() if inputs.reversing() and not side else 0)) is not None:
            await board.send(*message)
          if shown != (shown := (SIDES.get(side, 0), bool(side and lit))) and remote:
            remote.signalled(*shown)
        except Exception as e:   # 끊김은 Board가 다시 붙인다. 놓친 진동은 다시 보내지 않는다
          log(f'b1_alerts: 못 보냄 {type(e).__name__}')
          signal, hazard, shown = SignalSender(), ReverseHazard(), (0, False)
    elif t - lost > (PARKED_CONNECT_S if parked else CONNECT_S) and not (remote and remote.busy) and not (updater and updater.restarting):
      return 'wrong key' if refused else 'not found'
    else:
      signal, hazard, old, shown = SignalSender(), ReverseHazard(), False, (0, False)
      ready = ready and getattr(board, 'firmware', None) is not None   # 업데이트하고 다시 붙으면 이름부터 다시 듣는다
    # 계기판까지 켜기로 고른 때만. 외장 계기판도 계기판이다
    hud.update(clock(), getattr(board, 'hazard_lit', None) if hazard.now == 2 else None)
    tick += 1
    if (parked or tick % 10 == 0) and wanted() and not (remote and remote.busy):
      return 'wanted'
    await rest(inputs, (side, lit), PARKED_LOOP_S if parked else LOOP_S, clock, sleep)


async def run():
  from openpilot.selfdrive.carrot.obd_control import raise_priority
  raise_priority()   # 순서를 기다리느라 계기판이 바깥 등보다 늦지 않게
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  from openpilot.selfdrive.carrot.b1_can import Board
  from openpilot.selfdrive.carrot.b1_remote import HighSpeed, Remote
  from openpilot.selfdrive.carrot.b1_update import Updater
  log, inputs, lock = cloudlog.info, Inputs(), Lock()
  params = Params()
  remote = Remote(log, high=HighSpeed(), phone=Switch(params, 'LowCanPhone'), alone=read_key() is None)
  updater = remote.updater = Updater(log, HOME)
  server = await remote.serve()
  watch = asyncio.create_task(remote.watch())
  floor = asyncio.create_task(ParkingFloor(Motion(inputs.sm)).watch(log))   # 지하 몇 층에 세웠는지
  try:
    while True:
      key = read_key()
      remote.alone = key is None
      if key is None:
        await without_board(remote, inputs)
        continue
      if lock.wanted() or not lock.take():
        await asyncio.sleep(1)
        continue
      await hold(key, inputs, lock, log, remote, partial(Board, address=saved_address()), Switch(params, 'LowCanSeatAlerts'), updater,
                 ReverseChoice(params))
  finally:
    server.close()
    watch.cancel()
    floor.cancel()


async def without_board(remote, inputs, sleep=asyncio.sleep):
  """보드를 등록하지 않은 콤마. 시동이 켜졌는지만 알려 주면 나머지는 remote가 동글로 한다. 보드를 등록하면 끝난다."""
  while read_key() is None:
    inputs.sm.update(0)
    remote.set_onroad(inputs.onroad())
    await sleep(1)


def saved_address(home=HOME):
  """웹에서 등록한 보드의 주소. 그 전에 등록한 콤마에는 없다(None: 보이는 보드에 붙는다)."""
  try:
    return json.loads((home / 'board.json').read_text())['address']
  except (OSError, ValueError, KeyError, TypeError):
    return None


async def hold(key, inputs, lock, log, remote, make, seat_on=lambda: True, updater=None, reverse=lambda: 0):
  """보드에 한 번 붙어 있다가, 까닭에 따라 쉰다."""
  why, task = '', None

  def state(s):
    log(f'b1_alerts: {s}')
    if s != 'connected':
      board.hazard_lit = None
      remote.lost()
      if updater:
        updater.lost()

  def status(s):
    board.firmware = s.firmware
    remote.status(s)
    if updater:
      updater.status(s)

  def reply(op, code, text):
    remote.reply(op, code, text)
    if updater:
      updater.reply(op, code)
    if text.startswith('[live]'):
      log(f'b1_alerts: {text}')
    if text.startswith('[live] HAZARD '):
      board.hazard_lit = hazard_lit(text, time.monotonic(), board.hazard_lit)

  try:
    more = {'on_ota': updater.ota} if updater else {}
    board = make(key, on_frames=remote.frames, on_reply=reply, on_status=status, on_state=state, stream=False, **more)
    board.firmware = board.hazard_lit = None
    remote.attach(board)
    if updater:
      updater.attach(board)
    remote.kick.clear()
    task = asyncio.create_task(board.run())
    why = await drive(board, inputs, lambda: lock.wanted() or read_key() != key, log, remote=remote, seat_on=seat_on, updater=updater, reverse=reverse)
  finally:
    if updater:
      await updater.close()   # 받던 것을 버리게 하고 놓는다
      updater.attach(None)
    remote.attach(None)
    if task:
      task.cancel()
      with suppress(asyncio.CancelledError, Exception):
        await task
    lock.free()
  log(f'b1_alerts: 쉼 ({why})')
  tell({'wanted': 'searching', 'not found': 'resting'}.get(why, why), board.firmware)
  if why == 'wanted':
    await asyncio.sleep(3)
    return
  with suppress(asyncio.TimeoutError, TimeoutError):
    await asyncio.wait_for(remote.kick.wait(), PARKED_PAUSE_S if remote.onroad is False else PAUSE_S)


def main():
  with suppress(KeyboardInterrupt):
    asyncio.run(run())


if __name__ == '__main__':
  main()
