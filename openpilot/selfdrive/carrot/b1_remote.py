"""휴대폰 앱(HLINK)과 폰 근접 잠금이 시키는 차량 명령을 콤마에서 하고, 차 상태를 Wayon 클라우드에 올린다.

- 잠금·해제·원격시동: Carrot-B1 보드(저속 CAN). 창문·썬루프·경적: OBD 동글. 시동이 켜져 있으면 동글을 쥐고 있는 obd_control에 시킨다.
- 상태: 보드가 기억하는 저속 CAN 값. 배터리 충전량·건강도·온도는 콤마가 듣는 고속 CAN에서, 썬루프·고장코드·원격시동 남은 횟수는 동글로 읽는다. 모르는 값은 올리지 않는다.
- 클라우드 명령은 서버가 20초 안에만 허락한다("running"). 허락을 못 받으면 차에 아무것도 보내지 않는다. 그래서 늦게 온 명령은 실행되지 않는다.
- 한 명령은 한 번만 보낸다. 결과를 모르면 모른다고 하고 다시 보내지 않는다.
- 문·잠금·시동이 바뀌면 바로 올리고, 언제 무엇이 바뀌었는지(활동 기록)를 서버가 받을 때까지 지니고 있는다.

- 앱을 열었을 때 온도가 묵었으면 자는 차를 한 번 깨워 새로 듣는다. 한 시간마다 저절로 오는 새로고침(REFRESH)으로는 깨우지 않는다.

- 세워 둔 동안 어두울 때 트렁크를 열면 동글로 후진등을 켜고, 열쇠 잠금 단추 두 번이면 주차 사진을 찍게 한다(b1_parked).
- 시동이 켜진 동안 보드가 듣는 저속 CAN을 주행 로그에 남긴다(b1_log). 그것만 하려고 받는 동안(streaming == LOG)에는 여기서 풀어 쓰지 않는다.
- 보드 없이 OBD 동글만 있는 콤마에서도 돈다(alone). 그때는 창문·썬루프·경적과, 동글과 고속 CAN에서 읽히는 상태만 다룬다.

b1_alerts가 보드 연결을 쥐고 이 모듈을 부른다. 형식은 앱과 클라우드의 CONTRACT(2026-12-22)와 같다.
"""
import asyncio
import base64
import json
import os
import re
import socket
import time
import uuid
from contextlib import suppress
from datetime import datetime, timedelta, timezone
from pathlib import Path

from openpilot.selfdrive.carrot.b1_parked import KeyPresses, LoadLight
from openpilot.selfdrive.carrot.phone_doors import settings as phone_doors

HOME = Path('/data/carrot-b1')
SOCKET = '/dev/shm/b1-command.sock'
LAMPS, LAMPS_ASK, LAMPS_ANSWER = '/dev/shm/obd-control.json', '/dev/shm/obd-body', '/dev/shm/obd-body-result'   # obd_control과 주고받는 곳
REAR, REAR_ID = '/dev/shm/b1-rear.json', 0x3A8000   # 후방 주차 센서. 외장 계기판(cluster_rear_park)이 읽는다
HANDLE, HANDLE_ID = '/dev/shm/b1-handle.json', 0x66E000   # 바깥 손잡이 버튼. 폰 근접 잠금(phone_doors)이 읽는다
LOCK_STATUS = '/data/wayon_cloud/door_lock_status.json'   # wayon_impact가 고속 CAN 0x130에서 읽어 둔 잠금 상태
PREFIX = 'wayon-vehicle-command-v1.'
STREAM, SNAPSHOT, CAR = 0x01, 0x02, 0x30
TRIAL_S, TRIAL_LIT = 45, 3   # 깜빡이 연동 시험: 동글이 붙는 시간까지 기다리고, 네 번 가운데 세 번은 계기판에도 보내야 된 것으로 친다
TRIAL_SIDES = {'left': 1, 'right': 2, 'hazard': 3}
KST = timezone(timedelta(hours=9))
# 이름: 보드 명령, 보드 답의 이름, 끝난 뒤 할 말
CAR_COMMANDS = {'DOOR_LOCK': (1, 'LOCK', '차 문을 잠갔습니다'), 'DOOR_UNLOCK': (2, 'UNLOCK', '차 문 잠금을 풀었습니다'),
                'VEHICLE_START': (3, 'RSON', '원격시동을 걸었습니다'), 'VEHICLE_STOP': (4, 'RSOFF', '원격시동을 껐습니다'),
                'TRUNK_OPEN': (6, 'TRUNK', '트렁크를 열었습니다'), 'TRUNK_CLOSE': (7, 'TRUNK_CLOSE', '트렁크를 닫고 있습니다')}
# 명령이 바꾸는 것: 활동 기록에 누가 했는지 적는 데 쓴다
CHANGES = {'DOOR_LOCK': ('lock', True), 'DOOR_UNLOCK': ('lock', False), 'VEHICLE_START': ('remote', True), 'VEHICLE_STOP': ('remote', False),
           'TRUNK_OPEN': ('trunk', True), 'TRUNK_CLOSE': ('trunk', False), 'WINDOW_OPEN': ('windows', True), 'WINDOW_CLOSE': ('windows', False)}
MOVES = {   # 차체 모듈에 보내는 값, 붙잡는 시간, 끝난 뒤 할 말. 창문·썬루프는 12/14·12/15에 이 차에서 확인한 값이다
  'WINDOW_OPEN': ('AE3B0F01010101', 6.5, '창문을 열었습니다'), 'WINDOW_CLOSE': ('AE3B0F02020202', 6.5, '창문을 닫았습니다'),
  'SUNROOF_OPEN': ('AE4C8888000000', 11, '썬루프를 열었습니다'), 'SUNROOF_CLOSE': ('AE4C4444000000', 11, '썬루프를 닫았습니다'),
  'SUNROOF_TILT': ('AE4C2222000000', 11, '썬루프를 틸트했습니다'), 'PANIC': ('AE10FFFFFFFFFF', 0.6, '경적을 울렸습니다')}   # 경적은 12/12 출력 시험 15번
WHY = {'not_in_park': '기어가 P가 아니라서 보내지 않았습니다', 'moving': '차가 움직여서 보내지 않았습니다',
       'no_vehicle_signal': '차가 깨지 않아 보내지 않았습니다', 'no_power_signal': '전원 상태를 확인하지 못해 보내지 않았습니다',
       'ignition_on': '차 전원이 켜져 있어 보내지 않았습니다', 'engine_running': '엔진이 이미 돌고 있어 보내지 않았습니다',
       'send_failed': '보드가 신호를 내보내지 못했습니다'}
REFUSED = {'cooldown': '앞 명령 뒤 3초가 지나지 않아 보내지 않았습니다', 'busy': '보드가 다른 명령을 보내는 중이라 보내지 않았습니다',
           'board_busy': '보드가 업데이트 중이라 보내지 않았습니다'}
FOLDING = {'LOCK_FOLDING_ON': (True, '이제 문을 잠그면 미러를 접고, 풀면 폅니다'),
           'LOCK_FOLDING_OFF': (False, '이제 문을 잠가도 미러를 접지 않습니다')}   # 앱의 락폴딩 스위치. 차에는 아무것도 보내지 않는다
SENSE = {f'DOOR_SENSE_{step + 1}': step for step in range(len(phone_doors.OPEN))}   # 앱의 근접도어 감도. 1이 가장 둔하다
OUTSIDE = (5, 6, 7)   # 문 명령의 끝 바이트: 열쇠 단추, 손잡이·자동 잠금, 원격. 차 안에서 잠근 것(0, 1)에는 접지 않는다
FOLD_LATE_S = 20      # 이보다 오래된 잠금을 뒤늦게 알면 접지 않는다
FOLD_TRY_S = 10       # 보드가 앞 명령(비상등 깜빡임)을 마칠 때까지 다시 해 보는 시간
HANDLE_AGAIN_S = 1    # 뗐다는 신호를 놓쳤어도 이만큼 지나면 새로 누른 것으로 본다
HANDLE_OPENS_S = 5    # 누른 뒤 이 안에 풀리면 차가 스스로 연 것이다(열쇠가 곁에 있을 때)
REAR_AGAIN_S = 0.3   # 후진하는 동안 값이 그대로여도 이만큼마다 다시 적는다. 외장 계기판은 1초 넘은 값을 버린다
DRIVE_READ_S = 10    # 시동이 켜진 동안 보드의 값을 한 번에 읽는 사이. 실시간으로 오는 것은 로그에만 남긴다
LOG = 'log'          # 실시간으로 받되 주행 로그에만 남기는 중(streaming의 값)
FORCED_S = 3         # 잠긴 채 문이 열리고 이만큼 지나도 잠겨 있으면 알린다. 안에서 열면 그 사이에 잠금이 풀린다
LOAD_READ_S = 2      # 시동을 켠 P에서 짐 싣는 불을 기다릴 때는 이만큼마다 읽는다. 트렁크를 연 것을 바로 알게 한다
LOAD_DEAF_S = 5      # 보드가 이만큼 끊겨 있으면 짐 싣는 불을 끈다. 트렁크를 닫아도 모르기 때문이다
LOAD_REACH_S = 45    # 트렁크를 연 뒤 이 안에 동글에 못 붙으면 그만둔다. 자던 동글은 차가 깬 뒤 9초쯤 걸린 적이 있다
CEILING = 0x440000
DIALS, DIAL_FIRMWARE = 0xB02000, 32   # 공조가 가운데 화면에 알리는 값(00 06 07 항목 값4). 3이 운전석, 4가 조수석에 맞춰 둔 온도다.
# 97가지가 한 번호로 이어서 와서, 두 온도를 따로 기억하는 보드(tx32)가 아니면 시동을 켠 동안 바꾼 것을 놓친다
DIAL_C = (19, 30)    # 값은 도수가 아니라 화면 숫자의 번호다. 번호 13이 23도, 15가 24도인 것을 차 화면에서 봤다(12/29). 하나에 0.5도로 셈한다.
# 뒷좌석 다이얼에서 5~27이 이어지고 그 위는 32로 건너뛰었다(12/22). 32와 꺼짐(38)처럼 이 사이를 벗어난 번호는 몇 도인지 몰라 말하지 않는다
CABIN_QUIET_S = 10   # 차가 막 깨면 첫 2~3초, 시동이 걸리면 7초쯤 실내 온도가 2~6도 틀리게 온다(12/22~23 기록). 이만큼 조용하다 온 값이나
CABIN_JUMP = 3       # 갑자기 이만큼(0.5도 단위) 바뀐 값은
CABIN_SETTLE_S = 10  # 이만큼 지난 뒤의 값부터 믿는다
OLD_S = 600          # 온도가 이보다 묵었으면 앱을 열 때 자는 차를 깨우고, 새 값도 덜 기다린다
CABIN_WOKE_S = 3     # 시동을 걸지 않고 깨기만 한 차는 2.3초면 자리 잡는다(12/22~23 기록 37번 가운데 35번)
OPENED = 'open-'     # 앱을 열 때 보내는 REFRESH의 번호는 이것으로 시작한다(CONTRACT.md). 서버는 REFRESH로만 안다
ROUSE, ROUSE_FIRMWARE = 10, 31   # 보드의 깨우기만 하는 명령(tx31부터). 문·시동 요청이 없고, 도중에 문 명령이 오면 보드가 그 명령으로 이어 간다
ROUSE_VOLTS = 12.2   # 마지막으로 들은 배터리 전압이 이보다 낮으면 깨우지 않는다. 이 차는 세워 둔 동안 12.5~12.8이었다
ROUSE_WAIT_S = 8     # 깨운 뒤 새 온도를 기다리는 시간. 대개 4초 안에 온다
ROUSED = '차를 깨웠습니다'
SETTLE_S = 0.4       # 문·시동 명령 뒤 차체 제어기가 새 상태를 알리는 시간
WAKE_LIMIT_S = 55   # 자던 동글에 붙기까지. 서버는 90초 안에 결과가 없으면 '모름'으로 알린다
ALONE_LIMIT_S = 15  # 보드가 없으면 차를 깨울 수 없으니 잠깐 끊긴 것만 기다린다. 폰 앱은 그 뒤 멀티팩으로 보낸다
# 이름: (ID, 자리, 배율, 더하기, 무효 표시). ID는 우선순위와 보낸 모듈을 뺀 29비트 가운데 부분이다. 맥 앱 CarStatus와 같은 자리.
FIELDS = {
  'power': (0x242000, 0x3, 1, 0, 0), 'engine': (0x2CA000, 1 << 54, 1, 0, 0), 'gear': (0x2CA000, 0xF00, 1, 0, 1 << 55),
  'fuel': (0x800000, 0xFF << 32, 100 / 255, 0, 1 << 40), 'range': (0x448000, 0x1FFFF, 1 / 64, 0, 1 << 17),
  'volts': (0x248000, 0xFF << 32, 0.1, 3, 1 << 48), 'odometer': (0x6C0000, 0xFFFFFFFF << 8, 1 / 64, 0, 1),
  'oil': (0x2D0000, 0xFF << 24, 100 / 255, 0, 0), 'remote': (0x390000, 0x1, 1, 0, 0),
  'lock': (0x414000, 0x38000, 1, 0, 0), 'driver_only': (0x414000, 0x6000, 1, 0, 0),
  'hood': (0x728000, 0x3, 1, 0, 4), 'trunk': (0x6AA000, 0x1, 1, 0, 0),
  'doorFrontLeft': (0x630000, 0x1, 1, 0, 0), 'doorFrontRight': (0x2F6000, 0x1, 1, 0, 0),
  'doorRearLeft': (0x2F8000, 0x1, 1, 0, 0), 'doorRearRight': (0x2FA000, 0x1, 1, 0, 0),
  'windowFrontLeft': (0x64A000, 0x700, 1, 0, 0), 'windowFrontRight': (0x64A000, 0x7, 1, 0, 0),
  'windowRearLeft': (0x64A000, 0x3800, 1, 0, 0), 'windowRearRight': (0x64A000, 0x38, 1, 0, 0),
  'frontLeftKpa': (0x3D4000, 0xFF << 24, 4, 0, 1 << 40), 'rearLeftKpa': (0x3D4000, 0xFF << 16, 4, 0, 1 << 40),
  'frontRightKpa': (0x3D4000, 0xFF << 8, 4, 0, 1 << 40), 'rearRightKpa': (0x3D4000, 0xFF, 4, 0, 1 << 40),
  'light': (0x20C000, 0xC00, 1, 0, 1 << 32),   # 바깥 밝기: 1 어두움, 2 밝음(12/16~24 기록에서 낮·밤과 맞음, 시동이 꺼져 있어도 옴)
  # 바깥은 계기판에 나오는 보정값, 천장은 공조가 셈한 추정값이다. 세워 둔 동안에는 차가 깰 때마다 새로 온다
  'outside': (0x424000, 0xFF00, 0.5, -40, 1 << 16), 'ceiling': (0x440000, 0xFF00, 0.5, -40, 0),
  'setLeft': (DIALS + 3, 0xFF, 0.5, 16.5, 0), 'setRight': (DIALS + 4, 0xFF, 0.5, 16.5, 0),   # 맞춰 둔 온도. 한 번호를 항목마다 나눠 담는다
  # 공조. 바람은 송풍기 세기(%), 히터는 히터로 들어가는 물의 온도
  'fan': (0x814000, 0xFF << 16, 100 / 255, 0, 0), 'rearFan': (0x814000, 0xFF, 100 / 255, 0, 0), 'ac': (0x814000, 1 << 29, 1, 0, 0),
  'rearDefrost': (0x814000, 1 << 30, 1, 0, 0), 'heater': (0x6D4000, 0xFF, 1, -40, 1 << 20), 'wheelHeat': (0x720000, 0x6 << 32, 1, 0, 0),
  # 시트: 버튼에 켜진 불(앞·뒤), 원격시동 때는 불이 꺼져 있어 공조가 스스로 정한 단계를 본다
  'frontSeats': (0x722000, 0xFFFFFFFF, 1, 0, 0), 'rearSeats': (0x768000, 0xFFFFFFFF, 1, 0, 0), 'autoSeats': (0x42A000, 0xFFFF, 1, 0, 0),
  # 아래 셋은 콤마가 직접 듣는 고속 CAN이다. 배터리 센서 값이고, 차가 깨어 있을 때만 흐른다
  'charge': (0x4ED, 0xFFFF << 32, 0.01, 0, 0), 'batteryTemp': (0x4ED, 0xFF, 1, -40, 0), 'health': (0x4EF, 0xFF << 8, 100 / 255, 0, 0)}
HIGH = {0x4ED: 7, 0x4EF: 4}   # 고속 CAN 신호와 길이
BELTS, DOOR_BITS = 0x12A, {'doorRearLeft': (1, 1), 'doorFrontLeft': (1, 2), 'doorFrontRight': (1, 4), 'doorRearRight': (2, 0x80)}   # 고속 CAN의 문 네 짝(8바이트)
IDS = {f[0] for f in FIELDS.values()}
WINDOWS = ('windowFrontLeft', 'windowFrontRight', 'windowRearLeft', 'windowRearRight')
TANKS = {b'CHEVROLET_TRAVERSE': 82.1}   # 차종별 연료 탱크(L). 멀티팩이 차에서 읽어 준 값(12/22). 여기 없는 차는 퍼센트로만 보낸다
CAR_PARAMS = Path('/data/params/d/CarParamsPersistent')
DOORS = ('doorFrontLeft', 'doorFrontRight', 'doorRearLeft', 'doorRearRight')


def tank_liters(path=None):
  """콤마가 마지막으로 알아본 차의 연료 탱크 크기. 모르면 None."""
  with suppress(OSError):
    raw = (path or CAR_PARAMS).read_bytes()
    return next((liters for name, liters in TANKS.items() if name in raw), None)
  return None


class NotSent(Exception):
  """차에 아무것도 보내지 않았거나 차가 거절했다. 글은 그대로 사람에게 보인다."""


class Unknown(Exception):
  """보냈지만 차가 했는지 모른다."""


def reason(text, reasons):
  words = set(text.replace('=', ' ').split())
  return next((why for key, why in reasons.items() if key in words), None)


class CarState:
  """저속 CAN의 마지막 값과 받은 때. 보드가 다시 켜지면 기억을 잃으므로 콤마에도 남긴다."""

  def __init__(self, path=None):
    self.path, self.seen, self.dongle = path, {}, {}
    self.alone = False   # 보드가 없는 콤마. Remote가 정한다
    self.tank = None     # 연료 탱크 크기(L). Remote가 차종을 보고 정한다
    self.dials = False   # 맞춰 둔 온도를 믿어도 되는 보드인가. Remote가 판을 보고 정한다
    self.cabin = None         # 아직 믿지 않는 실내 온도: (들고 있기 시작한 때, 그 앞에 조용했던 시간, 받은 때, 값)
    self.cabin_heard = None   # 실내 온도를 마지막으로 들은 때
    self.known, self.events, self.asked, self.opened = {}, [], {}, None   # 마지막으로 안 상태, 아직 안 올린 활동, 우리가 시킨 것, 잠긴 채 열린 문
    with suppress(OSError, ValueError, TypeError, AttributeError):
      d = json.loads(Path(path).read_text())
      self.seen = {int(k): (float(t), bytes.fromhex(x)) for k, (t, x) in d['seen'].items() if int(k) in IDS and self.usable(int(k), bytes.fromhex(x))}
      self.dongle = dict(d['dongle'])
      self.known, self.events = dict(d.get('known', {})), list(d.get('events', []))

  def save(self):
    if self.path:
      tmp = Path(f'{self.path}.tmp')
      tmp.write_text(json.dumps({'seen': {k: (t, x.hex()) for k, (t, x) in self.seen.items()}, 'dongle': self.dongle,
                                 'known': self.known, 'events': self.events}))
      os.replace(tmp, self.path)

  @staticmethod
  def usable(ident, data):
    """차가 막 깨거나 꺼진 동안 빈 값으로 오는 것은 버리고 앞 값을 지킨다."""
    if ident == 0x630000:
      return bool(data[0] & 0x80)
    if ident in (0x448000, 0x6C0000, 0x3D4000):
      return any(data)
    if ident == 0x440000:   # 시동이 꺼진 뒤(0x08)에도 차가 알려 주는 실내 온도를 그대로 쓴다(차 주인 지시, 12/23)
      return len(data) == 7 and data[-2] != 0
    if ident == 0x424000:
      return len(data) > 2 and data[-2] != 0
    if ident in HIGH:
      return len(data) == HIGH[ident] and (0 < data[2] if ident == 0x4EF else 0 < int.from_bytes(data[1:3], 'big') <= 10000 and 0 < data[6] < 0xFF)
    return ident != 0x248000 or data[2] != 0

  def take(self, frames, snapshot, now, uptime):
    """uptime: 지금 보드가 켜진 지 몇 초인지. 전체 읽기 값은 그것으로 받은 때를 셈한다."""
    for f in frames:
      ident = f.address & 0x03FFFF00
      if not f.extended or f.remote:
        continue
      if ident == DIALS:
        if len(f.data) != 8 or bytes(f.data[1:3]) != b'\x06\x07' or f.data[3] not in (3, 4):
          continue
        ident += f.data[3]
      at = now
      if snapshot:
        if uptime is None:
          continue
        at = min(now, now - uptime + f.board_ms / 1000)
      if ident in IDS and len(f.data) and self.usable(ident, f.data) and (ident not in self.seen or at >= self.seen[ident][0]):
        if ident == CEILING:
          self.hear_cabin(at, bytes(f.data))
        else:
          self.seen[ident] = at, bytes(f.data)
    self.settle_cabin(now)

  def hear_cabin(self, at, data):
    """막 깬 차가 보냈거나 갑자기 바뀐 실내 온도는 자리 잡을 때까지 들고만 있고, 그동안은 앞 값을 그대로 보인다."""
    before, shown = self.seen.get(CEILING, (None, None))
    heard, self.cabin_heard = self.cabin_heard or before, at
    if self.cabin:
      self.cabin = *self.cabin[:2], at, data
    elif shown and (at - heard >= CABIN_QUIET_S or abs(data[-2] - shown[-2]) >= CABIN_JUMP):
      self.cabin = at, at - heard, at, data
    else:
      self.seen[CEILING] = at, data

  def settle_cabin(self, now):
    if not self.cabin:
      return
    since, quiet, at, data = self.cabin
    woke = quiet >= OLD_S and self.value('power') == 0 and not self.flag('remote')
    if now >= since + (CABIN_WOKE_S if woke else CABIN_SETTLE_S):
      self.seen[CEILING], self.cabin = (at, data), None

  def hear(self, frames, now):
    """고속 CAN에서 들은 {ID: 값}."""
    if len(belts := frames.get(BELTS, b'')) == 8:   # 시동이 켜진 동안 저속 쪽은 가끔만 읽으므로, 잠깐 열렸다 닫힌 문은 여기서 안다
      for name, (byte, bit) in DOOR_BITS.items():
        if self.flag(name) not in (None, is_open := bool(belts[byte] & bit)):
          self.seen[FIELDS[name][0]] = now, bytes([0x80 | is_open])
    for ident, data in frames.items():
      if ident in HIGH and self.usable(ident, data):
        self.seen[ident] = now, data

  def note_lock(self, path):
    """저속 쪽 잠금 신호는 잠그거나 풀 때만 온다. 그보다 새로운 고속 CAN 기록이 있으면 그것을 쓴다."""
    with suppress(OSError, ValueError, KeyError, TypeError, AttributeError):
      m = json.loads(Path(path).read_text())
      at = datetime.fromisoformat(m['observedAt']).timestamp()
      if isinstance(m['locked'], bool) and at > self.seen.get(0x414000, (0,))[0] + 2:
        self.seen[0x414000] = at, bytes.fromhex('00010000' if m['locked'] else '00008000')

  def windows_stale(self):
    """창문을 움직인 뒤 차가 아직 위치를 알리지 않았다. 자는 차는 저속 CAN이 조용해 알리지 않는다."""
    return self.seen.get(0x64A000, (0,))[0] < self.dongle.get('windows_at', 0)

  def value(self, name):
    ident, mask, scale, offset, bad = FIELDS[name]
    if ident not in self.seen or name in WINDOWS and self.windows_stale():
      return None
    raw = int.from_bytes(self.seen[ident][1], 'big')
    return None if raw & bad else ((raw & mask) >> (mask & -mask).bit_length() - 1) * scale + offset

  def flag(self, name):
    v = self.value(name)
    return None if v is None else v != 0

  # ── 활동 기록 ──
  def facts(self):
    """켜짐·꺼짐으로 말할 수 있는 상태와 그것을 알려 준 신호. 잠금을 맨 앞에 둔다: 풀고 여는 것이 한꺼번에 와도 '잠긴 채 열림'으로 보지 않는다."""
    power, engine, windows = self.value('power'), self.value('engine'), [self.flag(w) for w in WINDOWS]
    return {'lock': ({2: True, 1: False}.get(self.value('lock')), 0x414000), 'remote': (self.flag('remote'), 0x390000),
            'engine': (None if power is None or engine is None else power != 0 and engine != 0, 0x2CA000),
            **{k: (self.flag(k), FIELDS[k][0]) for k in (*DOORS, 'trunk', 'hood')},
            'windows': (None if None in windows else any(windows), 0x64A000)}

  def add(self, kind, on, at, **more):
    self.events = [*self.events, {'id': f'{round(at * 1000)}-{kind}', 'at': round(at * 1000), 'kind': kind, 'on': on, **more}][-100:]

  def notice(self, now, parked):
    """앞서 본 것과 달라진 것을 적고 그 이름들을 돌려준다. 처음 안 것은 바뀐 것이 아니다."""
    changed = []
    for kind, (on, ident) in self.facts().items():
      if on is None or on == self.known.get(kind):
        continue
      first, self.known[kind] = kind not in self.known, on
      if first:
        continue
      at, by = self.seen[ident][0], None
      if kind in self.asked and self.asked[kind][0] == on and 0 <= now - self.asked[kind][1] < 60:
        by = self.asked.pop(kind)[2]
      self.add(kind, on, at, **({'by': by} if by else {}))
      changed.append(kind)
      if on and kind in (*DOORS, 'hood') and parked and self.known.get('lock') and not self.known.get('engine'):
        self.opened = self.opened or (kind, at, now)
    if self.opened and now - self.opened[2] >= FORCED_S:
      (part, at, _), self.opened = self.opened, None
      if self.known.get('lock') and parked:
        self.add('forced', True, at, part=part)
        changed.append('forced')
    return changed

  def climate(self, running, remote):
    """공조. 시동이 꺼져 있으면 온도만 남긴다. 실내 온도는 차가 준 그대로이고, 언제 받았는지 함께 준다."""
    v, known = self.value, lambda d: {k: x for k, x in d.items() if x is not None and x != {}}
    # 같은 신호의 다른 실내 값은 5°C인 날 시동 1분 만에 23°C라고 해(12/23) 탈 준비 알림이 너무 일찍 울린다. 실내도 천장 값으로 준다
    out = {'outsideC': v('outside'), 'cabinC': v('ceiling'), 'ceilingC': v('ceiling')}
    out = {k: None if x is None else round(x, 1) for k, x in out.items()}
    if 0x440000 in self.seen:
      out['cabinAt'] = round(self.seen[0x440000][0] * 1000)
    if self.dials:   # 시동을 끈 뒤에도 남는다. 원격시동 중에는 마지막에 맞춘 그대로다(난방은 차가 스스로 정하므로 앱이 '설정'이라고 밝힌다)
      out |= {k: c for k, name in (('setLeftC', 'setLeft'), ('setRightC', 'setRight')) if (c := v(name)) is not None and DIAL_C[0] <= c <= DIAL_C[1]}
    fan = v('fan')
    if running is None or fan is None:
      return known(out)
    out['on'] = bool(running and fan >= 1)
    if not running:
      return known(out)
    outside, heater, ac = out['outsideC'], v('heater'), self.flag('ac')
    # 히터를 켰다는 신호는 따로 없다. 바깥이 쌀쌀한데 바람이 나오면 난방, 그렇지 않고 에어컨이 돌면 냉방으로 본다
    if out['on']:
      out['mode'] = 'heat' if outside is not None and outside < 20 else 'cool' if ac else 'fan'
    rear = v('rearFan')
    out |= {'fanPercent': round(fan), 'rearFanPercent': None if rear is None else round(rear), 'ac': ac, 'rearDefrost': self.flag('rearDefrost'),
            'wheelHeat': self.flag('wheelHeat'), 'heaterC': None if heater is None else round(heater), 'seats': known(self.seats(remote))}
    return known(out)

  def seats(self, remote):
    lit = lambda mode, level: {'mode': 'vent' if mode & 1 else 'heat', 'level': (level & 0x1F).bit_count()} if level & 0x1F else {'level': 0}  # noqa: E731
    front, rear, auto, out = self.value('frontSeats'), self.value('rearSeats'), self.value('autoSeats'), {}
    for raw, names in ((front, ('frontLeft', 'frontRight')), (rear, ('rearLeft', 'rearRight'))):
      if raw is not None:
        b = int(raw).to_bytes(4, 'big')
        out |= {names[0]: lit(b[0], b[2]), names[1]: lit(b[1], b[3])}
    if remote and auto is not None:
      a = int(auto)
      for name, level, mode in (('frontLeft', a >> 11 & 7, a >> 6 & 3), ('frontRight', a >> 8 & 7, a >> 14 & 3)):
        out[name] = {'mode': 'vent' if mode == 2 else 'heat', 'level': level} if level else {'level': 0}
    return out

  def data(self, asleep, live=False):
    """앱에 보낼 상태. 모르는 값은 키를 넣지 않는다. live: 지금 보드에 붙어 있어, 바뀌면 바로 안다."""
    v, out = self.value, {}
    number = lambda x, n=0: None if x is None else round(x, n) if n else round(x)  # noqa: E731
    known = lambda d: {k: x for k, x in d.items() if x is not None and x != {}}  # noqa: E731
    is_open = lambda x: None if x is None else {'active': bool(x)}  # noqa: E731
    running, ends_at = self.flag('remote'), self.dongle.get('ends_at')
    fuel, power, lock, both = v('fuel'), v('power'), v('lock'), v('driver_only')
    doors = {2: (0, '잠김'), 1: (2, '운전석만 잠금 해제') if both == 2 else (1, '잠금 해제')}.get(lock)
    tires = {k: number(x) for k in ('frontLeftKpa', 'frontRightKpa', 'rearLeftKpa', 'rearRightKpa') if (x := v(k))}
    closures = {k: is_open(v(k)) for k in ('hood', 'trunk', *DOORS, *WINDOWS)}
    closures['doors'] = doors and {'raw': doors[0], 'active': doors[0] != 0, 'label': doors[1]}
    closures['sunroof'] = is_open(self.dongle.get('sunroof'))
    faults = self.dongle.get('faults')
    details = {
      'schemaVersion': 'carrot-b1-v1',
      'fuel': known({'levelPercent': number(fuel, 1), 'levelLiters': None if None in (fuel, self.tank) else round(fuel * self.tank / 100, 1),
                     'capacityLiters': None if fuel is None else self.tank, 'rangeKm': number(v('range'))}),
      'battery12v': known({'voltageV': number(v('volts'), 1), 'chargePercent': number(v('charge')), 'healthPercent': number(v('health')),
                           'temperatureC': number(v('batteryTemp'))}), 'tires': tires, 'closures': known(closures),
      'vehicleState': known({'engineRunning': None if power is None else power != 0 and bool(v('engine')) or bool(v('remote')),
                             'power': None if power is None else ('off', 'acc', 'on', 'crank')[int(power)],
                             'inPark': None if v('gear') is None else v('gear') == 1}),
      'climate': self.climate(None if power is None else power != 0 or bool(running), running),
      'maintenance': known({'oilLifePercent': number(v('oil'))}),
      'remoteStart': known({'active': running, 'remainingStarts': self.dongle.get('starts'),
                            'endsAt': round(ends_at * 1000) if running and ends_at else None}),
      'diagnostics': None if faults is None else {'reportedCount': len(faults), 'failedCount': sum(x['fail'] for x in faults), 'records': faults},
    }
    last = self.observed()
    out = {'battery': details['battery12v'].get('voltageV'), 'fuel': details['fuel'].get('levelLiters', None if fuel is None else f'{fuel:.1f}%'),
           'mileage': None if v('odometer') is None else f"{int(v('odometer')):,}", 'oil': details['maintenance'].get('oilLifePercent'),
           'range': details['fuel'].get('rangeKm'), 'battery_level': details['battery12v'].get('chargePercent')}
    out = {k: str(x) for k, x in out.items() if x is not None}
    return {'source': 'carrot-b1', 'asleep': asleep, **({'live': True} if live else {}), **out, 'details': known(details),
            **({'last_update': datetime.fromtimestamp(last, KST).strftime('%Y-%m-%d %H:%M:%S')} if last else {})}

  def observed(self):
    """저속 CAN에서 마지막으로 받은 때. 차 상태는 거의 다 거기서 오므로 고속 CAN은 세지 않는다."""
    times = [t for ident, (t, _) in self.seen.items() if ident not in HIGH]
    if self.alone and (at := self.dongle.get('read_at')):   # 보드가 없으면 동글로 읽은 때가 차를 본 때다
      times.append(at)
    return max(times, default=None)


class HighSpeed:
  """콤마가 직접 듣는 고속 CAN에서 HIGH의 신호만 고른다. 묶음이 1초에 100개라, 그 ID가 든 것만 푼다."""

  def __init__(self):
    from openpilot.cereal import messaging
    self.messaging, self.sock = messaging, messaging.sub_sock('can', conflate=False)

  def read(self):
    return self.pick(self.messaging.drain_sock_raw(self.sock), self.messaging.log_from_bytes)

  @staticmethod
  def pick(packets, parse, marks=tuple(i.to_bytes(4, 'little') for i in (*HIGH, BELTS))):
    return {c.address: bytes(c.dat) for raw in packets if any(m in raw for m in marks)
            for c in parse(raw).can if c.src == 0 and (c.address in HIGH or c.address == BELTS)}


class RearPark:
  """후진하는 동안 저속 CAN의 후방 주차 센서 값을 외장 계기판에 넘긴다.

  센서는 값이 바뀔 때만 보낸다. 그래서 보드에서 다른 신호라도 계속 오는 동안에만 마지막 값을 다시 적어, 끊기면 화면에서 사라지게 한다."""

  def __init__(self, path=REAR, mono=time.monotonic):
    self.path, self.mono = path, mono
    self.clear()

  def clear(self):
    self.data, self.at, self.told = None, -1e9, (None, -1e9)   # at: 보드가 그 값을 받은 때(보드 시계 ms)
    self.lit = {}   # 물체가 잡힌 구역마다 (횟수, 가장 가까운 단계)
    with suppress(OSError):
      os.unlink(self.path)

  def take(self, frames, snapshot):
    for f in frames:
      # 보드가 기억하던 값(전체 읽기)은 받은 때가 0.1초 단위라 그만큼 더 새로울 때만 쓴다. 오는 길에 빠진 값을 이것으로 메운다
      if f.extended and not f.remote and f.address & 0x03FFFF00 == REAR_ID and len(f.data) == 4 and \
         (not snapshot or f.board_ms > self.at + 100):
        self.data, self.at = bytes(f.data), f.board_ms
        for zone, level in enumerate((f.data[2] & 15, f.data[2] >> 4, f.data[3] & 15, f.data[3] >> 4), 1):
          if level:
            n, near = self.lit.get(zone, (0, 15))
            self.lit[zone] = n + 1, min(near, level)
    now = self.mono()
    if self.data is None or self.told[0] == self.data and now - self.told[1] < REAR_AGAIN_S:
      return
    self.told = self.data, now
    with suppress(OSError):
      tmp = f'{self.path}.tmp'
      Path(tmp).write_text(json.dumps({'mono': now, 'data': self.data.hex()}))
      os.replace(tmp, self.path)


class Handle:
  """잠긴 차의 바깥 손잡이 버튼을 누르면 폰 근접 잠금에 알린다. 그쪽이 폰을 확인하고 문을 연다.

  열쇠가 곁에 있으면 차가 스스로 연다. 그때 우리가 또 열지 않게, 누른 뒤 풀렸다는 것도 적는다.
  풀린 차에서 누른 것은 알리지 않는다. 열쇠로 잠그려고 누른 것일 수 있다."""

  def __init__(self, path=HANDLE, mono=time.monotonic):
    self.path, self.mono, self.down, self.heard, self.told = path, mono, False, -1e9, None
    with suppress(OSError):
      os.unlink(path)

  def take(self, frames, snapshot, was_locked, is_locked):
    now = self.mono()
    for f in frames:
      if snapshot or not f.extended or f.remote or f.address & 0x03FFFF00 != HANDLE_ID or not len(f.data):
        continue
      down = bool(f.data[0])
      if down and (not self.down or now - self.heard > HANDLE_AGAIN_S) and was_locked:
        self.write(now, False)
      self.down, self.heard = down, now
    if self.told is not None and is_locked is False:
      if now - self.told <= HANDLE_OPENS_S:
        self.write(self.told, True)
      self.told = None

  def write(self, at, opened):
    self.told = at
    with suppress(OSError):
      tmp = f'{self.path}.tmp'
      Path(tmp).write_text(json.dumps({'mono': at, 'opened': opened}))
      os.replace(tmp, self.path)


class Mirrors:
  """락폴딩: 밖에서 문이 잠기면 미러를 접고, 풀리면 편다. 켜고 끄는 것은 앱에서 한다.

  미러 위치를 알려 주는 신호가 없어 우리가 접어 둔 것만 기억한다. 접어 두었으면 스위치를 끈 뒤라도 풀릴 때 편다.
  시동이 켜졌는데 아직 접혀 있으면 그때도 편다. 접힌 채 달리지 않게 하려는 것이다."""

  def __init__(self, path=None):
    self.path, self.auto, self.folded, self.door, self.want, self.tries = path, False, False, None, None, 0
    d = read_json(path) if path else {}
    self.auto, self.folded = d.get('auto') is True, d.get('folded') is True

  def save(self, **change):
    if any(getattr(self, k) != v for k, v in change.items()):
      for k, v in change.items():
        setattr(self, k, v)
      if self.path:
        with suppress(OSError):
          write_json(str(self.path), {'auto': self.auto, 'folded': self.folded})

  def take(self, frames, snapshot, age, onroad):
    """age: 전체 읽기로 온 값이 몇 초 전 것인지 셈하는 함수. 할 일이 새로 생겼으면 참."""
    todo = False
    for f in frames:
      if not f.extended or f.remote or f.address & 0x03FFFF00 != 0x414000 or len(f.data) != 4:
        continue
      state = {2: True, 1: False}.get(int.from_bytes(f.data, 'big') >> 15 & 7)
      before, self.door = self.door, self.door if state is None else state
      if state is None or before is None or state == before:   # 차가 깰 때마다 같은 상태를 다시 알린다
        continue
      late = snapshot and not 0 <= age(f) <= FOLD_LATE_S
      if state and self.auto and onroad is False and f.data[3] in OUTSIDE and not late:
        self.want = todo = True
      elif not state and (self.folded or self.auto and f.data[3] in OUTSIDE):   # 차 안에서 풀 때는 우리가 접은 것만 편다
        self.want, todo = False, True
      elif not state:
        self.want = None   # 아직 접지 않았는데 다시 열렸다
    return todo

  def driving(self, onroad):
    """접힌 채 시동이 켜졌으면 참. 안 되면 시동 한 번에 세 번까지만 해 본다."""
    if not onroad:
      self.tries = 0
    elif self.folded and self.want is None and self.tries < 3:
      self.tries += 1
      self.want = False
      return True
    return False


SYSTEMS = {'P': '파워트레인', 'C': '섀시', 'B': '차체', 'U': '차량 통신'}


def fault(code, status):
  name = f"{'PCBU'[code >> 14]}{code & 0x3FFF:04X}"
  return {'displayCode': name, 'category': SYSTEMS[name[0]], 'description': f'{SYSTEMS[name[0]]} 계통 고장코드', 'fail': int(bool(status & 2))}


class Dongle:
  """OBD 동글 한 번 쓰고 놓기. 정해 둔 명령만 나간다. 부르는 쪽이 스레드에서 돌린다."""
  SETUP = ('ATZ', 'ATE0', 'ATL0', 'ATS0', 'ATH0', 'ATSP6', 'ATCAF1', 'ATAT0', 'ATST32', 'ATSH241', 'ATCRA641')
  ROOF, RELEASE, HOLD = '2290E01', '20', '3E'
  STARTS, START_TIME = '2290251', '2285371'         # 원격시동 남은 횟수, 남은 시간(10초 단위). 읽기
  FAULTS = ('ATCRA', 'ATH1', 'ATCAF0', 'ATCF540', 'ATCM7E0', 'ATSH101', 'ATSTFF', 'FE03A98112000000')   # 모든 모듈에 고장코드를 묻는다(읽기)
  SLOW = 'ATSTFF'                                   # 차체 모듈이 받아들일 때까지 넉넉히 기다린다
  LOAD, LAMPS_BACK = 'AE2AFFFFFFFFFF', 'AE00'       # 후진등 켜기, 켠 등을 모두 차에 돌려주기. obd_control이 쓰는 것과 같다
  ALLOWED = {*SETUP, *FAULTS, ROOF, RELEASE, HOLD, SLOW, STARTS, START_TIME, LOAD, LAMPS_BACK, *(m[0] for m in MOVES.values())}

  def __init__(self, port, sleep=time.sleep, clock=time.monotonic):
    self.port, self.sleep, self.clock = port, sleep, clock
    if 'ELM' not in self.ask('ATZ', 4).upper():
      raise OSError('ELM327이 아님')
    for c in self.SETUP[1:]:
      if 'OK' not in self.ask(c):
        raise OSError(f'동글이 {c}를 거절함')

  @classmethod
  def open(cls):
    from openpilot.selfdrive.carrot import obd_control as obd
    address = obd.saved_address(obd.ADDRESS_PATH)
    if not address:
      raise NotSent('등록된 OBD 동글이 없어 보내지 않았습니다')
    lease = obd.dongle_lock(obd.ADDRESS_PATH, exclusive=False)
    try:
      if obd.saved_transport(obd.ADDRESS_PATH, address) == 'ble':
        from openpilot.selfdrive.carrot import obd_ble
        port = obd_ble.gatt_serial(address)
      else:
        port = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        try:
          port.settimeout(8)
          port.connect((address, obd.RFCOMM_CHANNEL))
        except BaseException:
          port.close()
          raise
      try:
        self = cls(port)
      except BaseException:
        port.close()
        raise
    except BaseException:
      lease.close()
      raise
    self.lease = lease
    return self

  def close(self):
    with suppress(OSError):
      self.port.close()
    if lease := getattr(self, 'lease', None):
      lease.close()

  def ask(self, text, wait=2.5):
    if text not in self.ALLOWED:
      raise ValueError(f'정해 두지 않은 명령 {text}')
    self.port.settimeout(.05)
    with suppress(TimeoutError, BlockingIOError):
      while self.port.recv(4096):   # 앞 명령의 늦은 답
        pass
    self.port.sendall(f'{text}\r'.encode())
    got, end = b'', self.clock() + wait
    while b'>' not in got:
      if self.clock() >= end:
        raise OSError(f'동글이 {text}에 답하지 않음')
      try:
        part = self.port.recv(4096)
      except TimeoutError:
        continue
      if not part:
        raise OSError('동글 연결이 끊김')
      got += part
    return got.decode(errors='replace').replace('>', '').replace('\n', '\r').strip()

  def release(self):
    return '60' in self.ask(self.RELEASE)

  def light(self, keep):
    """keep()이 참인 동안 후진등을 켜 둔다. 차체 모듈은 저절로 놓지 않으니 부른 쪽이 꼭 lamps_back()을 부른다.
    켜졌으면 참. 차체 모듈이 세 번 잇달아 받아 주지 않으면 거짓으로 끝난다."""
    lit, missed = False, 0
    while keep():
      reply = re.sub(r'[^0-9A-F]', '', self.ask(self.LOAD).upper())
      lit, missed = (True, 0) if 'EE2A' in reply else (lit, missed + ('7FAE78' not in reply))   # 7FAE78: 바쁘니 기다리라는 답
      if missed >= 3:
        return False
      self.sleep(.7)
      if keep():
        self.ask(self.HOLD)
        self.sleep(.7)
    return lit

  def lamps_back(self):
    """켠 등을 차에 돌려준다. 차체 모듈이 그랬다고 답해야 참."""
    return any('EE00' in re.sub(r'[^0-9A-F]', '', self.ask(self.LAMPS_BACK).upper()) for _ in range(3))

  def roof(self):
    """썬루프 상태(0 닫힘). 자던 차체 모듈은 첫 요청에 오류를 내고 깨어난 뒤 답한다."""
    for _ in range(4):
      if m := re.search(r'6290E0([0-9A-F]{2})', re.sub(r'\s', '', self.ask(self.ROOF)).upper()):
        return int(m[1], 16)
      self.sleep(.4)
    return None

  def starts(self):
    """원격시동 (남은 횟수, 남은 초). 답이 없으면 None. 원격으로 돌고 있지 않으면 남은 시간은 0이다."""
    count, left = (re.search(f'62{ask[2:6]}([0-9A-F]{{{n}}})', re.sub(r'\s', '', self.ask(ask)).upper())
                   for ask, n in ((self.STARTS, 2), (self.START_TIME, 4)))
    return count and int(count[1], 16), left and int(left[1], 16) * 10

  def faults(self):
    """저속·고속 모듈이 돌려준 고장코드. 아무도 답하지 않으면 None."""
    try:
      for c in self.FAULTS[:-1]:
        self.ask(c)
      text = self.ask(self.FAULTS[-1], 8)
    finally:
      with suppress(OSError):
        for c in self.SETUP[1:]:
          self.ask(c)
    out, answered = {}, False
    for line in text.split('\r'):
      m = re.fullmatch(r'5[45][0-9A-F]81([0-9A-F]{4})[0-9A-F]{2}([0-9A-F]{2})[0-9A-F]*', re.sub(r'\s', '', line).upper())
      if m:
        answered = True
        if code := int(m[1], 16):
          x = fault(code, int(m[2], 16))
          if x['displayCode'] not in out or x['fail']:
            out[x['displayCode']] = x
    return sorted(out.values(), key=lambda x: (-x['fail'], x['displayCode'])) if answered else None

  def move(self, command):
    """창문·썬루프·경적 하나. 차체 모듈이 받아들인 뒤 정한 시간만 붙잡고 놓는다. 썬루프 상태를 돌려준다."""
    frame, hold, _ = MOVES[command]
    if self.roof() is None:
      raise NotSent('차체 모듈이 답하지 않아 보내지 않았습니다')
    self.ask(self.RELEASE)
    self.ask(self.SLOW)
    try:
      reply = re.sub(r'[^0-9A-F]', '', self.ask(frame, 4).upper())
    except OSError:
      raise Unknown('차체 모듈의 답을 받지 못했습니다. 움직였는지 차를 직접 보세요') from None
    if f'EE{frame[2:4]}' not in reply:
      last = reply.rpartition('7FAE')
      if last[1] and not last[2].startswith('78'):
        raise NotSent('차체 모듈이 거절해 움직이지 않았습니다')
      if not last[1]:
        raise Unknown('차체 모듈의 답을 알 수 없습니다. 움직였는지 차를 직접 보세요')
    try:
      end = self.clock() + hold
      while (left := end - self.clock()) > 0:
        self.sleep(min(2, left))
        if self.clock() < end:
          self.ask(self.HOLD)
      self.ask(self.RELEASE)
      return self.roof()
    except OSError:
      raise Unknown('차가 받아들였지만 끝까지 보지 못했습니다. 차를 직접 보세요') from None


class Cloud:
  REUSE_S = 30   # 이보다 오래 쉰 연결은 중간에서 말없이 끊겼을 수 있어 새로 맺는다

  def __init__(self):
    # idle: 다 쓰고 쉬는 연결, 그때, 맺을 때의 콤마 주소. 새로 맺으면 0.4초, 이어 쓰면 0.1초쯤 걸린다
    self.config, self.idle = None, []

  @staticmethod
  def address():
    """지금 인터넷으로 나갈 때 쓰는 콤마 주소. 아무것도 보내지 않는다. 와이파이에서 LTE로 넘어가면 바뀐다."""
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect(('1.1.1.1', 443))
        return s.getsockname()[0]
    except OSError:
      return None

  def post(self, path, body):
    """HTTP 상태. 스레드에서 돌린다."""
    import requests
    from openpilot.system.wayon_identity import ensure_wayon_identity
    self.config = self.config or ensure_wayon_identity()
    if not self.config:
      raise OSError('wayon key가 없음')
    url, headers = self.config['endpoint'] + path, {'Authorization': f"Bearer {self.config['token']}", 'User-Agent': 'wayon-vehicle/1.0'}

    here = self.address()

    def send(session):
      r = session.post(url, json=body, timeout=(4, 6), allow_redirects=False, headers=headers)
      self.idle.append((session, time.monotonic(), here))
      return r.status_code

    code = None
    try:
      session, at, made = self.idle.pop()
    except IndexError:
      pass
    else:
      if time.monotonic() - at < self.REUSE_S and made == here:   # 끊긴 와이파이로 맺은 연결로는 6초를 기다리다 명령을 놓친다
        # 서버가 막 끊은 연결이면 새로 맺어 한 번 더 보낸다. 서버는 명령 하나를 두 번 허락하지 않고, 상태와 결과는 두 번 가도 같다.
        with suppress(requests.ConnectionError):
          code = send(session)
      if code is None:
        session.close()
    if code is None:
      code = send(requests.Session())
    if code == 401:
      self.config = None   # 키가 바뀌었으면 다음에 새로 읽는다
    return code


class Remote:
  """명령과 상태 올리기. 보드 연결은 b1_alerts가 쥐고 attach()로 알려 준다.
  보드와 동글은 따로 잠근다. 앱이 동글로 상태를 새로 읽는 동안에도 문은 바로 열리고 잠긴다."""

  def __init__(self, log, cloud=None, dongle=Dongle.open, home=HOME, clock=time.time, sleep=asyncio.sleep, high=None,
               phone=lambda: True, alone=False, load=lambda: False, photo=lambda: False):
    self.log, self.cloud, self.open_dongle, self.clock, self.sleep, self.high = log, cloud or Cloud(), dongle, clock, sleep, high
    self.car = CarState(home / 'car.json')
    self.phone = phone   # 웹설정 '휴대폰 앱' 스위치
    self.alone = alone
    self.trial = None    # 깜빡이 연동 시험에서 지켜보는 것
    self.updater = None  # 보드 펌웨어 업데이트(b1_update). b1_alerts가 넣는다. 명령이 늘 먼저다
    self.board, self.uptime, self.uptime_at, self.rate, self.onroad = None, None, 0., 0, None
    self.tasks, self.replies, self.kick = set(), asyncio.Queue(), asyncio.Event()
    self.board_lock, self.dongle_lock = asyncio.Lock(), asyncio.Lock()
    self.sent, self.sent_at, self.streaming, self.poll_at = None, 0., None, 0.
    self.sent_quick, self.roof_at, self.linked_at, self.missed = None, 0., 0., False   # missed: 마지막 올리기가 안 됐다
    self.reversing, self.rear, self.handle = False, RearPark(), Handle()
    self.tape = None   # 주행 로그에 저속 CAN을 남기는 것(b1_log.Tape). b1_alerts가 넣는다
    self.mirrors, self.turning = Mirrors(home / 'mirrors.json'), False   # turning: 저절로 접거나 펴는 중. 사람이 시킨 명령은 이것을 기다렸다 한다
    self.mirrors.door = self.locked()
    self.load, self.keys = LoadLight(load, clock), KeyPresses(photo, log)   # load, photo: 웹설정 스위치
    self.heard_at = float('-inf')   # 보드에 붙어 있던 마지막 때(뒤로 가지 않는 시계)
    self.load_mark, self.loading, self.waiting = home / 'load-light', None, 0   # loading: 후진등을 켜 둔 일, waiting: 동글을 기다리는 앱 명령
    if self.load_mark.exists():   # 켜 둔 채 이 프로그램이나 콤마가 꺼졌다
      leave_release()
      with suppress(OSError):
        self.load_mark.unlink()
    self.roused_at = float('-inf')   # 앱을 열어서 자는 차를 깨운 마지막 때
    self.calm = lambda: True   # b1_alerts가 넣는다. 깜빡이를 켜는 중이면 거짓
    self.look, self.waking = not {'faults', 'starts'} <= self.car.dongle.keys(), False   # 고장코드나 원격시동 횟수를 읽은 적이 없으면 켜지고 나서 한 번 읽는다

  @property
  def alone(self):
    """이 콤마에 보드가 없고 OBD 동글만 있나."""
    return self.car.alone

  @alone.setter
  def alone(self, value):
    self.car.alone = value

  # ── 보드 쪽에서 불린다 ──
  def attach(self, board):
    self.board, self.streaming, self.uptime = board, None, None

  def frames(self, frames, snapshot):
    if self.tape and self.onroad:
      self.tape.take(frames, snapshot)
    if self.streaming == LOG and not snapshot:   # 로그에만 남기려고 받는 것. 상태는 전처럼 가끔 한 번에 읽는다
      return
    now, was_locked = self.clock(), self.locked()
    self.car.take(frames, snapshot, now, None if self.uptime is None else self.uptime + now - self.uptime_at)
    self.handle.take(frames, snapshot, was_locked, self.locked())
    if self.mirrors.take(frames, snapshot, self.age, self.onroad) and not self.turning:
      self.begin(self.turn_mirrors())
    if self.reversing:
      self.rear.take(frames, snapshot)
    self.keys.take(frames, snapshot, self.onroad)
    self.follow_trunk()

  def follow_trunk(self):
    self.load.see(*((self.car.seen[f[0]][0], self.car.value(name)) if (f := FIELDS[name])[0] in self.car.seen else None for name in ('trunk', 'light')))
    if self.loading is None and self.load_wanted():
      self.loading = asyncio.create_task(self.light_load())

  def age(self, frame):
    """전체 읽기로 온 값이 몇 초 전 것인지. 모르면 아주 오래된 것으로 친다."""
    return 1e9 if self.uptime is None else self.uptime + self.clock() - self.uptime_at - frame.board_ms / 1000

  def locked(self):
    return {2: True, 1: False}.get(self.car.value('lock'))

  def status(self, status):
    self.uptime, self.uptime_at, self.rate = status.uptime, self.clock(), status.rate

  def reply(self, op, code, text):
    if text.startswith('[live]'):   # 시트 진동·계기판 표시·후진 비상등의 소식. 명령의 답이 아니다
      if 'SEAT' not in text and 'HAZARD' not in text:   # 계기판 표시는 못 내보낼 때만 말한다
        self.trial_over('failed')
      return
    if op == CAR:
      self.replies.put_nowait((code, text))

  def lost(self):
    self.streaming = None
    self.rear.clear()   # 다시 붙으면 보드가 지금 값을 준다. 옛 거리를 다시 보이지 않는다
    self.trial_over('offline')
    if self.board_lock.locked():
      self.replies.put_nowait((None, ''))

  @property
  def busy(self):
    return bool(self.tasks)

  def asleep(self):
    """보드가 방금 '차 신호가 하나도 안 온다'고 한 때만 참. 모르면 자는 것으로 치지 않는다."""
    return self.connected() and self.clock() - self.uptime_at < 10 and self.rate == 0

  def connected(self):
    return self.board is not None and self.board.state == 'connected' and self.uptime is not None

  # ── 짐 싣는 불 ──
  def hears(self):
    if self.connected():
      self.heard_at = self.load.mono()
    return self.load.mono() - self.heard_at < LOAD_DEAF_S

  def load_wanted(self):
    return self.onroad is False and self.hears() and self.load.wanted()

  async def light_load(self):
    """시동이 꺼진 차. 트렁크를 닫거나, 시동을 켜거나, 5분이 지나면 끈다. 앱 명령이 동글을 기다리면 바로 내주고 끝난 뒤 다시 켠다."""
    try:
      while self.load_wanted():
        if self.dongle_lock.locked() or self.waiting or lamps_state():   # obd_control이 아직 쥐고 있으면 곧 놓는다
          await self.sleep(.3)
          continue
        async with self.dongle_lock:
          if not await self.light_once():
            self.load.stop()
    finally:
      self.loading = None

  async def light_once(self):
    """동글에 한 번 붙어 켜 둔다. 이번에 더 해 볼 까닭이 없으면 거짓."""
    try:
      dongle = await asyncio.to_thread(self.open_dongle)
    except NotSent:
      return False   # 등록된 동글이 없다
    except (OSError, ValueError):
      if self.load.lasted() > LOAD_REACH_S:
        self.log('b1_remote: 짐 싣는 불 · OBD 동글에 붙지 못함')
        return False
      await self.sleep(1)
      return True
    lit = None
    try:
      if await asyncio.to_thread(dongle.roof) is None:   # 막 깬 차체 모듈은 첫 요청에 답하지 않는다
        return self.load.lasted() <= LOAD_REACH_S
      if not self.load_wanted() or self.waiting:
        return True
      try:
        self.load_mark.write_text('1')   # 불보다 먼저. 켜 둔 채 꺼지면 다시 켜질 때 이것을 보고 끈다
      except OSError:
        return False
      lit = False
      self.log('b1_remote: 짐 싣는 불 켜기')
      lit = await asyncio.to_thread(dongle.light, lambda: self.load_wanted() and not self.waiting)
      return lit or not self.load_wanted()
    except OSError:
      return True   # 끊겼다. 놓고 다시 붙는다
    finally:
      if lit is None:
        await asyncio.to_thread(dongle.close)
      else:
        await self.load_out(dongle)

  async def load_out(self, dongle):
    for again in range(4):
      with suppress(NotSent, OSError, ValueError):
        if again:
          await self.sleep(1)
          dongle = await asyncio.to_thread(self.open_dongle)
        done = await asyncio.to_thread(dongle.lamps_back)
        await asyncio.to_thread(dongle.close)
        if done:
          self.log('b1_remote: 짐 싣는 불 끔')
          break
      await asyncio.to_thread(dongle.close)
    else:
      self.log('b1_remote: 짐 싣는 불을 껐다는 답이 없어 obd_control에 맡김')
      leave_release()
    with suppress(OSError):
      self.load_mark.unlink()

  # ── 명령 ──
  async def ack(self, ident, status, message=''):
    return await asyncio.to_thread(self.cloud.post, '/api/vehicle/ack', {'id': ident, 'status': status, 'message': message})

  def begin(self, work):
    self.kick.set()
    task = asyncio.create_task(work)
    self.tasks.add(task)
    task.add_done_callback(self.tasks.discard)
    return task

  def asks(self, command, who):
    if command in CHANGES:
      kind, on = CHANGES[command]
      self.car.asked[kind] = on, self.clock(), who

  async def ordered(self, command, ident):
    """앱에서 온 명령: 서버 허락 → 실행 → 결과 → 새 상태. 차가 움직이는 명령은 폰이 기다리지 않게 결과부터 알린다."""
    if not self.phone():
      with suppress(Exception):
        await self.ack(ident, 'failed', '콤마 웹설정의 외부 연결 기기에서 휴대폰 앱이 꺼져 있어 보내지 않았습니다')
      return
    try:
      allowed = await self.ack(ident, 'running')
    except Exception as e:
      self.log(f'b1_remote: {command} 허락을 받지 못해 하지 않음 ({type(e).__name__})')
      return
    if allowed != 200:
      self.log(f'b1_remote: {command} 서버가 허락하지 않음 ({allowed})')
      return
    if command == 'REFRESH' and ident.startswith(OPENED):
      command = 'OPENED'
    self.asks(command, 'phone')
    status, message = await self.outcome(command)
    if status == 'failed' and command in CHANGES:
      self.car.asked.pop(CHANGES[command][0], None)
    moves = command in CAR_COMMANDS or command in MOVES
    if not moves and command != 'OPENED':
      with suppress(Exception):
        await self.upload(force=True)   # 앱은 결과를 보고 바로 새 상태를 읽는다. 시동 걸기 전 확인이 이것을 본다
    for wait in (1, 2, 4, 0):
      with suppress(Exception):
        if await self.ack(ident, status, message) < 500:
          break
      await self.sleep(wait)
    if command == 'OPENED' and message == ROUSED:
      await self.tell_cabin()   # 결과를 먼저 알려야, 이어서 누른 새로고침이나 원격시동을 서버가 막지 않는다
    if moves:
      if status == 'done' and command in CAR_COMMANDS:
        await self.sleep(SETTLE_S)
      with suppress(Exception):
        await self.upload(force=True)
    if command in MOVES and status != 'failed':
      await self.look_again()
    if command in ('VEHICLE_START', 'VEHICLE_STOP') and status != 'failed':
      await self.read_dongle(faults=False)   # 원격시동 남은 횟수와 시간

  async def look_again(self):
    """동글로 움직인 뒤, 결과를 알리고 나서 한다. 자는 차면 잠깐 깨워 창문 위치를 듣고, 아직 모르는 고장코드를 읽는다. 다른 명령이 오면 그쪽이 먼저다."""
    for _ in range(12):
      await self.sleep(1)
      if len(self.tasks) > 1 or self.onroad is not False or not self.car.windows_stale():
        break
      if self.asleep() and self.clock() - (self.car.observed() or 0) > 10:
        await self.wake()
        break
    if 'faults' not in self.car.dongle and len(self.tasks) <= 1 and self.onroad is False:
      await self.read_dongle()

  async def wake(self):
    """차 신호가 하나도 없을 때만 부른다. 원격시동 끄기 요청은 꺼질 시동이 없으면 차를 깨우기만 한다."""
    if self.board_lock.locked():
      return
    self.waking = True
    try:
      async with self.board_lock:
        if self.updater:
          await self.updater.step_aside()
        with suppress(NotSent, Unknown):
          await self.request('VEHICLE_STOP')
        await self.sleep(3.2)   # 보드는 앞 명령 뒤 3초 동안 다음 것을 받지 않는다
    finally:
      self.waking = False

  async def outcome(self, command, settle=0):
    """한 번 해 보고 (done | failed | unknown, 사람에게 보일 글)."""
    try:
      status, message = 'done', await self.execute(command)
      if settle:
        await self.sleep(settle)
    except NotSent as e:
      status, message = 'failed', str(e)
    except Unknown as e:
      status, message = 'unknown', str(e)
    except Exception as e:
      self.log(f'b1_remote: {command} {type(e).__name__}: {e}')
      status, message = 'unknown', '콤마에서 오류가 나 결과를 모릅니다. 차 상태를 확인하세요'
    self.log(f'b1_remote: {command} {status} · {message}')
    return status, message

  async def execute(self, command):
    if command == 'REFRESH':
      return await self.refresh()
    if command == 'OPENED':
      return await self.opened()
    if self.alone and command not in MOVES:
      raise NotSent('이 콤마에는 로우캔 보드가 없어 보내지 않았습니다')
    if command in FOLDING:
      self.mirrors.save(auto=FOLDING[command][0])
      return FOLDING[command][1]
    if command in SENSE:
      if phone_doors.registered() is None:
        raise NotSent('콤마 웹설정의 외부 연결 기기에서 근접도어 폰을 먼저 등록하세요')
      phone_doors.set_sensitivity(SENSE[command])
      return '근접도어 감도를 바꿨습니다'
    if command in CAR_COMMANDS:
      if command == 'VEHICLE_START':
        await self.start_check()
      return await self.drive_board(command)
    if command in MOVES:
      self.waiting += 1   # 짐 싣는 불이 동글을 내준다
      try:
        for _ in range(40):   # 상태나 고장코드를 읽는 중이면 끝나기를 기다린다(길어야 십몇 초)
          if not self.dongle_lock.locked():
            break
          await self.sleep(.5)
        else:
          raise NotSent('OBD 동글을 쓰는 중이라 보내지 않았습니다')
        async with self.dongle_lock:
          dongle = await self.reach_dongle()
          begun = self.clock()
          try:
            roof = await (self.ask_lamps(command) if dongle is None else self.move(dongle, command))
          except NotSent:
            begun = 0
            raise
          finally:
            if begun and command.startswith('WINDOW'):
              self.car.dongle['windows_at'] = begun   # 이보다 새로운 위치가 올 때까지 창문은 모르는 것으로 둔다
      finally:
        self.waiting -= 1
      if roof is not None:
        self.car.dongle.update(sunroof=roof, read_at=self.clock())
      return MOVES[command][2]
    raise NotSent('이 콤마가 모르는 명령이라 보내지 않았습니다')

  async def start_check(self):
    """P·정차·전원 꺼짐은 보드가 그 자리에서 다시 확인한다. 여기서는 보드가 모르는 것만 본다."""
    if self.onroad is not False:
      raise NotSent('주행 중에는 원격 시동을 걸 수 없습니다')
    await self.wait_board()
    if self.streaming is not True:   # 막 붙었으면 그동안 바뀐 문·후드부터 받는다
      await self.stream(True)
      await self.sleep(1.5)
    hood, doors = self.car.flag('hood'), [self.car.flag(d) for d in DOORS]
    if hood is None or None in doors:
      raise NotSent('후드와 문 상태를 확인하지 못해 시동을 걸지 않았습니다')
    if hood:
      raise NotSent('후드가 열려 있어 시동을 걸지 않았습니다')
    if any(doors):
      raise NotSent('문이 열려 있어 시동을 걸지 않았습니다')

  async def wait_board(self, seconds=40):   # 끊긴 뒤 다시 붙는 데 30초 넘게 걸릴 때가 있다(12/22 23:04)
    self.kick.set()
    if self.updater:
      await self.updater.step_aside()
    for _ in range(int(seconds * 5)):
      if self.connected():
        return
      await self.sleep(.2)
    raise NotSent('콤마가 보드에 붙지 못해 보내지 않았습니다')

  async def text(self, seconds, sent):
    """보드의 답 한 줄. 끊기거나 늦으면, 요청을 보낸 뒤인지에 따라 '보내지 않음'이나 '모름'으로 끝낸다."""
    try:
      code, text = await asyncio.wait_for(self.replies.get(), seconds)
    except (asyncio.TimeoutError, TimeoutError):
      code, text = None, ''
    if code is None:
      raise Unknown('보드 응답이 끊겨 결과를 모릅니다. 차 상태를 확인하세요') if sent else NotSent('보드가 답하지 않아 보내지 않았습니다')
    if code == 4:
      raise NotSent('보드 펌웨어가 이 기능을 몰라 보내지 않았습니다')
    return text

  async def drive_board(self, command):
    """문·시동 명령 하나. 자는 차는 보드가 깨운다(20초쯤 걸릴 수 있다). 다른 기기가 시킨 명령의 답은 지나친다."""
    if self.board_lock.locked() and not self.waking and not self.turning:
      raise NotSent('다른 명령을 하는 중이라 보내지 않았습니다')
    async with self.board_lock:
      await self.wait_board()
      return await self.request(command)

  async def request(self, command):
    code, tag, done = CAR_COMMANDS[command]
    while not self.replies.empty():
      self.replies.get_nowait()
    if command != 'VEHICLE_STOP':
      try:
        await self.board.send(CAR, b'\x80')
      except Exception:
        raise NotSent('보드와 연결이 끊겨 보내지 않았습니다') from None
      while 'ARMED' not in await self.text(5, sent=False):
        pass
    try:
      await self.board.send(CAR, bytes([code]))
    except Exception:
      raise Unknown('보드와 연결이 끊겨 결과를 모릅니다. 차 상태를 확인하세요') from None
    end = time.monotonic() + 45
    while f'] {tag} ' not in (text := await self.text(max(.01, end - time.monotonic()), sent=True)):
      pass
    if f'] {tag} OK ' in text:
      return done
    if f'] {tag} REFUSED' in text:
      raise NotSent(reason(text, WHY | REFUSED) or '보드가 거절해 보내지 않았습니다')
    if f'] {tag} ABORTED' in text and (why := reason(text, WHY)):   # 이 까닭들은 요청을 내보내기 전에만 나온다
      raise NotSent(why)
    if 'was=' in text:   # 트렁크만. 이미 그 상태면 차가 거절하거나 가만히 있다
      raise NotSent('트렁크가 이미 ' + ('열려 있습니다' if command == 'TRUNK_OPEN' else '닫혀 있습니다'))
    if f'] {tag} DENIED' in text:
      raise NotSent('트렁크가 거절해 움직이지 않았습니다')
    if f'] {tag} NO_REACTION' in text:
      if command == 'VEHICLE_START':
        raise Unknown('요청은 전달됐지만 시동이 걸렸다는 신호가 없습니다. 차를 확인하세요. 원격시동을 두 번 쓰면 차에서 시동을 한 번 켰다 꺼야 다시 됩니다')
      if command == 'VEHICLE_STOP' and self.car.flag('remote') is False:
        return '원격시동이 꺼져 있습니다'
      if self.car.value('lock') == {'DOOR_LOCK': 2, 'DOOR_UNLOCK': 1}.get(command, -1):
        return '차가 요청을 받았고, 문은 이미 ' + ('잠겨 있습니다' if command == 'DOOR_LOCK' else '풀려 있습니다')
      raise Unknown('요청은 전달됐지만 차가 응답하지 않았습니다. 차 상태를 확인하세요')
    raise Unknown('차가 받았다는 신호가 없습니다. 차 상태를 확인하세요')

  async def turn_mirrors(self):
    """문이 잠기거나 풀린 뒤. 보드는 비상등을 다 깜빡인 다음 미러를 받는다. 그사이 문이 다시 바뀌면 새 쪽만 한다."""
    m, self.turning = self.mirrors, True
    try:
      while m.want is not None:
        fold, m.want, end, text = m.want, None, self.clock() + FOLD_TRY_S, ''
        try:
          while m.want is None and self.clock() < end:
            async with self.board_lock:
              await self.wait_board(FOLD_TRY_S)
              if m.want is not None:
                break
              text = await self.mirror(fold)
            if 'REFUSED cooldown' not in text and 'REFUSED busy' not in text:
              break
            await self.sleep(.3)
        except Exception as e:
          text = str(e) if isinstance(e, (NotSent, Unknown)) else type(e).__name__
        self.log(f"b1_remote: 미러 {'접기' if fold else '펴기'} · {text or '문이 다시 바뀌어 하지 않음'}")
    finally:
      self.turning = False

  async def mirror(self, fold):
    code, tag = (8, 'FOLD') if fold else (9, 'UNFOLD')
    while not self.replies.empty():
      self.replies.get_nowait()
    await self.board.send(CAR, b'\x80')
    while 'ARMED' not in await self.text(5, sent=False):
      pass
    if fold:
      self.mirrors.save(folded=True)   # 결과를 못 들어도 접혔을 수 있다. 나중에 꼭 편다
    await self.board.send(CAR, bytes([code]))
    while f'] {tag} ' not in (text := await self.text(15, sent=True)):
      pass
    if not fold and f'] {tag} OK ' in text:
      self.mirrors.save(folded=False)
    return text

  async def move(self, dongle, command):
    try:
      return await asyncio.to_thread(dongle.move, command)
    except Unknown:
      # 붙잡은 채 끊겼을 수 있다. 차체 모듈은 저절로 놓지 않으니(경적이면 계속 울린다) 다시 붙어 놓게 한다.
      for _ in range(3):
        await asyncio.to_thread(dongle.close)
        await self.sleep(1)
        with suppress(NotSent, OSError, ValueError):
          dongle = await asyncio.to_thread(self.open_dongle)
          if await asyncio.to_thread(dongle.release):
            break
      else:
        leave_release()
      raise
    finally:
      await asyncio.to_thread(dongle.close)

  async def ask_lamps(self, command):
    """동글을 쥔 obd_control에 하나를 시킨다. 그쪽은 기한이 지난 것을 보내지 않고, 내보내기 전에 'sending'을 먼저 적는다."""
    ident, hold = uuid.uuid4().hex, MOVES[command][1] if command in MOVES else 0
    until = time.monotonic() + (12 if hold else 3)
    write_json(LAMPS_ASK, {'id': ident, 'command': command, 'until': until})
    while True:
      await self.sleep(.1)
      answer = read_json(LAMPS_ANSWER)
      state = answer.get('state') if answer.get('id') == ident else None
      if state == 'ok':
        return answer.get('roof')
      if state == 'refused':
        raise NotSent('차체 모듈이 거절해 움직이지 않았습니다')
      if state == 'unknown' or state and time.monotonic() > until + hold + 15:
        raise Unknown('끝까지 움직였는지 확인하지 못했습니다. 차를 직접 보세요')
      if state is None and time.monotonic() > until + 1.5:
        raise NotSent('조명 제어가 OBD 동글을 쓰는 중이라 보내지 않았습니다')

  async def reach_dongle(self):
    """동글에 붙는다. obd_control이 쥐고 있으면 None. 차가 오래 자면 동글도 자므로, 그때만 보드로 차를 깨우고 다시 붙는다."""
    end = time.monotonic() + (ALONE_LIMIT_S if self.alone else WAKE_LIMIT_S)
    while (lamps := lamps_state()) == 'trying' and time.monotonic() < end:
      await self.sleep(.5)
    if lamps:
      return None
    try:
      return await asyncio.to_thread(self.open_dongle)
    except (OSError, ValueError):
      pass
    self.kick.set()
    if self.onroad is False and self.asleep():
      # 깨우는 데는 원격시동 끄기 요청을 쓴다. 차 신호가 하나도 없으면 꺼질 시동도 없어서, 차가 깨기만 한다.
      with suppress(NotSent, Unknown):
        await self.drive_board('VEHICLE_STOP')
    while time.monotonic() < end:
      await self.sleep(2)
      if lamps_state() == 'linked':
        return None
      with suppress(OSError, ValueError):
        return await asyncio.to_thread(self.open_dongle)
    raise NotSent('OBD 동글에 붙지 못해 보내지 않았습니다')   # 앱(FilledVehicleClient)이 이 글의 앞머리를 본다

  # ── 상태 ──
  async def refresh(self):
    """지금 읽을 수 있는 것을 새로 읽는다. 자는 차를 깨우지는 않는다."""
    if self.alone:
      before = self.car.dongle.get('read_at')
      await self.read_dongle()
      return '차 상태를 새로 읽었습니다' if self.car.dongle.get('read_at') != before else 'OBD 동글에 붙지 못해 마지막 값을 보여 줍니다'
    await self.wait_board(20)
    await self.stream(True)
    await self.sleep(1.5)
    await self.read_dongle()
    return '차가 자고 있어 마지막 값을 보여 줍니다' if self.asleep() else '차 상태를 새로 읽었습니다'

  def firmware(self):
    """이 콤마에 붙은 보드의 판 번호. 보드가 없거나 모르면 0."""
    m = re.match(r'tx(\d+)', getattr(self.board, 'firmware', None) or '')
    return 0 if self.alone or m is None else int(m[1])

  def rouses(self):
    """이 콤마의 보드가 깨우기만 하는 명령을 아나. 앱은 이것이 참일 때만 열렸다고 알려 온다."""
    return self.firmware() >= ROUSE_FIRMWARE

  def worth_waking(self):
    now, volts = self.clock(), self.car.value('volts')
    old = now - max(self.roused_at, self.car.seen.get(CEILING, (0,))[0]) >= OLD_S
    updating = self.updater is not None and (self.updater.sending or self.updater.restarting)
    return self.rouses() and self.onroad is False and self.asleep() and old and volts is not None and volts >= ROUSE_VOLTS and not updating

  async def opened(self):
    """폰에서 앱을 막 열었다. 온도가 묵었으면 자는 차를 깨운다. 보내기만 하고 보드를 바로 놓아, 이어서 누른 문 명령이 늦어지지 않는다."""
    if self.board_lock.locked() or not self.worth_waking():   # 다른 명령이 하는 중이면 그것이 차를 깨운다
      return '깨우지 않았습니다'
    self.waking = True   # 보내는 이 잠깐 사이에 온 문 명령은 거절하지 않고 기다리게 한다
    try:
      async with self.board_lock:
        self.roused_at = self.clock()
        if self.streaming is not True:
          await self.stream(True)
        await self.board.send(CAR, bytes([ROUSE]))
    finally:
      self.waking = False
    return ROUSED

  async def tell_cabin(self):
    """차를 깨운 뒤 새 실내 온도가 자리 잡는 대로 올린다. 앱은 이것이 오는지 지켜보고 있다."""
    for _ in range(int(ROUSE_WAIT_S / .2)):
      await self.sleep(.2)
      self.car.settle_cabin(self.clock())
      if (heard := self.car.seen.get(CEILING, (0,))[0] > self.roused_at):
        break
    self.log(f"b1_remote: 깨운 지 {self.clock() - self.roused_at:.1f}초, 실내 온도 {'새로 들음' if heard else '오지 않음'}")
    with suppress(Exception):
      await self.upload(force=True)

  async def read_dongle(self, faults=True):
    if self.dongle_lock.locked():
      return
    async with self.dongle_lock:
      lamps = lamps_state()
      if lamps == 'linked':
        with suppress(NotSent, Unknown, OSError):
          if (roof := await self.ask_lamps('ROOF')) is not None:
            self.car.dongle.update(sunroof=roof, read_at=self.clock())
      if lamps:
        return
      try:
        dongle = await asyncio.to_thread(self.open_dongle)
      except (NotSent, OSError, ValueError):
        return
      try:
        roof = await asyncio.to_thread(dongle.roof)
        if roof is not None:
          self.car.dongle.update(sunroof=roof, read_at=self.clock())
          starts, left = await asyncio.to_thread(dongle.starts)
          if starts is not None:
            self.car.dongle['starts'] = starts
          if left is not None:
            self.car.dongle['ends_at'] = self.clock() + left if left else 0
          if faults and (found := await asyncio.to_thread(dongle.faults)) is not None:
            self.car.dongle['faults'] = found
      except OSError:
        pass
      finally:
        await asyncio.to_thread(dongle.close)

  async def stream(self, on):
    """켜면(True, LOG) 보드가 기억하는 전체 값과 실시간 CAN을 보낸다."""
    self.streaming = on
    await self.board.send(STREAM, bytes([bool(on)]))

  async def follow_reverse(self, reversing):
    """R에 있는 동안만 실시간으로 받는다. R에서 나오면 watch가 1초 안에 다시 끈다. 휴대폰 앱 스위치와는 상관없다."""
    if reversing != self.reversing:
      self.reversing = reversing
      if self.rear.lit:   # 어느 쪽이 안 보인다고 할 때 차가 보냈는지 가린다(오른쪽 끝 1번부터 왼쪽 끝 4번까지)
        self.log('b1_remote: 후방 센서 ' + ' '.join(f'{z}번={n}회·단계{near}' for z, (n, near) in sorted(self.rear.lit.items())))
      self.rear.clear()
    if reversing and self.streaming is not True:
      await self.stream(True)

  def live(self):
    """보드에 붙어 있나. 잠깐 끊긴 것은 붙어 있는 것으로 친다."""
    if self.connected():
      self.linked_at = self.clock()
    return self.clock() - self.linked_at < 60

  async def upload(self, force=False):
    self.car.note_lock(LOCK_STATUS)
    now = self.clock()
    self.car.settle_cabin(now)   # 차가 곧 다시 조용해져도 마지막에 자리 잡은 값을 쓴다
    observed = self.car.observed()
    if observed is None:
      return
    changed = self.car.notice(now, self.onroad is False)
    if 'remote' in changed:
      self.car.dongle.pop('ends_at', None)
      if self.car.known['remote'] and not self.busy:   # 차 열쇠로 건 원격시동. 앱으로 건 것은 명령이 끝나고 읽는다
        self.begin(self.read_dongle(faults=False))
    self.car.tank, self.car.dials = tank_liters(), self.firmware() >= DIAL_FIRMWARE
    data = self.car.data(self.asleep(), self.live())
    if not self.alone:
      data['details']['lockFolding'] = {'enabled': self.mirrors.auto}
      data['details']['phoneDoor'] = phone_door()
    if self.rouses():
      data['wakes'] = True
    # 전압·주행 가능 거리·시각은 늘 조금씩 흔들린다. 그것만 바뀌면 천천히 올린다.
    details = {k: x for k, x in data['details'].items() if k != 'fuel'}
    details['battery12v'] = {k: x for k, x in details.get('battery12v', {}).items() if k != 'voltageV'}
    details['climate'] = {k: x for k, x in details.get('climate', {}).items() if k != 'cabinAt'}
    shape = json.dumps({**data, 'last_update': 0, 'battery': 0, 'range': 0, 'details': details}, sort_keys=True)
    # 사람이 바로 알고 싶은 것. 달리는 중에도 바뀌는 대로 올린다
    quick = json.dumps([data['asleep'], data.get('live'), *(details.get(k) for k in ('closures', 'vehicleState', 'remoteStart')),
                        {k: x for k, x in details['climate'].items() if k in ('on', 'mode', 'ac', 'rearDefrost', 'wheelHeat', 'seats')}], sort_keys=True)
    gap = now - self.sent_at
    due = gap >= 2 if quick != self.sent_quick or self.car.events else gap >= (15 if self.onroad else 4) if shape != self.sent else \
      gap >= (20 if self.car.known.get('remote') else 300) and not data['asleep']
    if not (force or due and (gap >= 15 or not self.missed)):   # 인터넷이 없으면 드물게 다시 해 본다
      return
    self.sent_at, self.missed = now, True
    self.car.save()
    events = self.car.events[-40:]
    body = {'observedAt': datetime.fromtimestamp(observed, timezone.utc).isoformat().replace('+00:00', 'Z'), 'data': data, **({'events': events} if events else {})}
    if await asyncio.to_thread(self.cloud.post, '/api/vehicle/status', body) == 200:
      self.sent, self.sent_quick, self.missed = shape, quick, False
      if events:
        done = {e['id'] for e in events}
        self.car.events = [e for e in self.car.events if e['id'] not in done]
        self.car.save()

  def set_onroad(self, onroad):
    if onroad != self.onroad:
      if onroad:
        self.roof_at = 0
        for k in ('sunroof', 'starts', 'ends_at'):   # 달리는 동안 바뀔 수 있다. 썬루프는 obd_control이 붙으면 1분마다, 나머지는 시동을 끈 뒤 다시 읽는다
          self.car.dongle.pop(k, None)
      elif self.onroad is not None:
        self.look = True                       # 시동을 막 껐다. 차가 깨어 있을 때 썬루프와 고장코드를 한 번 읽는다
      self.onroad = onroad

  def read_every(self):
    return LOAD_READ_S if self.load.on() and self.car.value('gear') == 1 and self.car.value('light') == 1 else DRIVE_READ_S

  async def drive_stream(self):
    """시동이 켜진 동안 받는 방식. 로그에 남기려고 실시간으로 받거나(LOG), 남길 곳이 없으면 끈다. 후진 중에는 그대로 둔다."""
    want = LOG if self.tape and not self.tape.broken else False
    if self.streaming == want or self.reversing or want and not self.calm():   # 막 켜면 전체 값이 몰려온다. 깜빡이는 동안에는 미룬다
      return False
    await self.stream(want)
    return True

  async def watch(self):
    """붙어 있는 동안 상태를 받고, 바뀌면 올린다. 시동이 켜진 동안에는 보드가 기억한 값만 가끔 읽어 쓰고, 실시간으로 오는 것은 로그에만 남긴다."""
    while True:
      await self.sleep(1)
      try:
        if self.high:
          self.car.hear(self.high.read(), self.clock())
        self.follow_trunk()
        self.load.ask(self.onroad and self.hears())
        if not self.phone():   # 꺼 두면 상태를 받지도 올리지도 않는다. 보드 연결은 시트 진동·계기판·근접 잠금이 쓴다
          if self.connected() and not self.reversing:
            listen = self.onroad is False and (self.load.on() or self.keys.on())   # 짐 싣는 불과 열쇠 단추는 그래도 듣는다
            if self.onroad and self.tape:
              await self.drive_stream()
            elif self.streaming is not listen and (listen or self.streaming):
              await self.stream(listen)
            if self.onroad and self.load.on() and self.clock() >= self.poll_at and self.calm():
              self.poll_at = self.clock() + self.read_every()
              await self.board.send(SNAPSHOT)
          continue
        if self.connected() and self.mirrors.driving(self.onroad) and not self.turning:
          self.begin(self.turn_mirrors())
        if self.connected():
          now = self.clock()
          if not self.onroad and self.streaming is not True:
            await self.stream(True)
          elif self.onroad:
            if await self.drive_stream():
              self.poll_at = now + self.read_every() if self.streaming else 0   # 실시간을 켜면 전체 값이 저절로 먼저 온다
            if now >= self.poll_at and self.calm():
              self.poll_at = now + self.read_every()
              await self.board.send(SNAPSHOT)
            if now >= self.roof_at and lamps_state() == 'linked':
              self.roof_at = now + 60
              await self.read_dongle()
        elif self.alone and self.onroad and self.clock() >= self.roof_at and lamps_state() == 'linked':
          self.roof_at = self.clock() + 60
          await self.read_dongle()
        if self.look and self.onroad is False and self.loading is None:   # 짐 싣는 불이 동글을 쓰는 동안은 미룬다
          self.look = False
          await self.sleep(8)   # obd_control이 동글을 놓는 시간
          if not self.onroad:
            await self.read_dongle()
        await self.upload()
      except Exception as e:
        self.log(f'b1_remote: 상태 {type(e).__name__}')
        await self.sleep(5)

  # ── 웹설정 화면이 묻는 것 ──
  def signalled(self, side, lit):
    """b1_alerts가 계기판 표시를 보드에 보낼 때마다 알린다(쪽 0은 깜빡임이 끝난 것)."""
    if w := self.trial:
      if side == w['side']:
        w['lit'] += lit and not w['on']
        w['on'] = lit
      elif w['lit']:
        w['ended'].set()

  def trial_over(self, why):
    if self.trial:
      self.trial['why'] = why
      self.trial['ended'].set()

  async def cluster(self, side):
    """깜빡이 연동 시험의 계기판 쪽. 바깥 등은 obd_control이 깜빡이고, 계기판은 늘 하던 대로 그것을 따라간다.
    여기서는 그쪽 표시가 보드로 다 나갔고 보드가 못 보냈다고 하지 않았는지만 본다. 보였는지는 사람이 본다."""
    if side not in TRIAL_SIDES:
      return 'invalid'
    if not self.connected():
      return 'offline'
    if side == 'hazard' and (m := re.match(r'tx(\d+)', getattr(self.board, 'firmware', None) or '')) and int(m[1]) < 15:
      return 'old'
    self.trial_over('failed')
    w = self.trial = {'side': TRIAL_SIDES[side], 'lit': 0, 'on': False, 'why': None, 'ended': asyncio.Event()}
    try:
      await asyncio.wait_for(w['ended'].wait(), TRIAL_S)
      if not w['why']:
        await self.sleep(.6)   # 마지막 표시를 못 내보냈다는 소식이 올 틈
      return w['why'] or ('ok' if w['lit'] >= TRIAL_LIT else 'failed')
    except (asyncio.TimeoutError, TimeoutError):
      return 'failed'
    finally:
      if self.trial is w:
        self.trial = None

  # ── 같은 콤마의 다른 프로그램이 명령을 넣는 곳 ──
  async def client(self, reader, writer):
    """한 줄 JSON. {"command", "id", "cloud": true}는 릴레이가 넘긴 앱 명령, cloud가 없으면 이 콤마의 근접 잠금이며 잠금·해제만 받고 결과를 돌려준다."""
    try:
      line = await asyncio.wait_for(reader.readline(), 3)
      m = json.loads(line)
      if 'ask' in m:   # 당근웹 설정 → 외부 연결 기기. 차 문이나 시동은 여기로 받지 않는다
        if m['ask'] == 'find':
          self.kick.set()
          answer = 'ok'
        elif m['ask'] == 'update':   # 저장소에 든 보드 펌웨어로만 올린다. 파일을 받지 않는다
          answer = self.updater.ask(self.onroad is False, self.busy) if self.updater else 'offline'
        else:
          answer = await self.cluster(m.get('side')) if m['ask'] == 'signal' else 'invalid'
        writer.write((json.dumps({'answer': answer}) + '\n').encode())
        await writer.drain()
        return
      command, cloud = m['command'], m.get('cloud') is True
      if command not in (*CAR_COMMANDS, *MOVES, *FOLDING, *SENSE, 'REFRESH') if cloud else command not in ('DOOR_LOCK', 'DOOR_UNLOCK'):
        raise ValueError(command)
      if len(self.tasks) >= 8:
        raise ValueError('too many')
      if cloud:
        self.begin(self.ordered(command, str(m['id'])))
        return
      self.asks(command, 'near')
      status, message = await self.begin(self.outcome(command, SETTLE_S))
      writer.write((json.dumps({'status': status, 'message': message}, ensure_ascii=False) + '\n').encode())
      await writer.drain()
    except Exception as e:
      self.log(f'b1_remote: 받지 않은 요청 {type(e).__name__}')
    finally:
      writer.close()

  async def serve(self, path=SOCKET):
    with suppress(FileNotFoundError):
      os.unlink(path)
    before = os.umask(0o177)   # 콤마 사용자만
    try:
      return await asyncio.start_unix_server(self.client, path, limit=4096)
    finally:
      os.umask(before)


def read_json(path):
  try:
    value = json.loads(Path(path).read_text())
    return value if isinstance(value, dict) else {}
  except (OSError, ValueError):
    return {}


def write_json(path, value):
  Path(path + '.tmp').write_text(json.dumps(value))
  os.replace(path + '.tmp', path)


def phone_door():
  """앱에 보일 근접도어: 폰이 등록됐는지와 감도 단계(1~5)."""
  if phone_doors.registered() is None:
    return {'registered': False}
  try:
    return {'registered': True, 'step': phone_doors.sensitivity() + 1}
  except (OSError, ValueError):
    return {'registered': True}


def lamps_state():
  """조명 제어(obd_control)가 동글을 쥐고 있으면 'linked', 돌면서 붙는 중이면 'trying', 안 돌면 None."""
  s = read_json(LAMPS)
  if s.get('stopped', True) or not 0 <= time.monotonic() - s.get('mono', 0) < 20:   # 동글에 붙는 동안에는 10초 넘게 소식이 없다
    return None
  return 'linked' if s.get('connected') else 'trying'


def leave_release():
  """끝내 놓지 못했다. obd_control의 표시 파일을 남기면 매니저가 그것을 띄워 동글에 붙는 대로 전부 놓게 한다."""
  from openpilot.selfdrive.carrot import obd_control as obd
  obd._set_marker(obd.SHOW_PATH, obd.saved_address(obd.ADDRESS_PATH))


def decode(message):
  """릴레이로 온 앱 명령 글을 (명령, 번호)로. 모양이 다르면 None."""
  try:
    text = message.removeprefix(PREFIX)
    m = json.loads(base64.b64decode(text + '=' * (-len(text) % 4), altchars=b'-_', validate=True))
    command, ident = m['command'], m['id']
  except (ValueError, KeyError, TypeError):
    return None
  known = command in (*CAR_COMMANDS, *MOVES, *FOLDING, *SENSE, 'REFRESH') if isinstance(command, str) else False
  return (command, ident) if known and isinstance(ident, str) and re.fullmatch(r'[0-9A-Za-z-]{8,64}', ident) else None


def hand_over(command, ident, path=SOCKET):
  """릴레이가 앱 명령을 넘긴다. 받을 프로그램이 없으면 False(서버가 20초 뒤 '보내지 않음'으로 끝낸다)."""
  try:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
      s.settimeout(2)
      s.connect(path)
      s.sendall((json.dumps({'command': command, 'id': ident, 'cloud': True}) + '\n').encode())
    return True
  except OSError:
    return False
