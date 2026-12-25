"""지하 몇 층에 세웠는지 센다 (차 주인 요청, 2026-12-25).

차의 기울기에 달린 거리를 곱하면 경사로를 오르내린 높이가 나온다. 지하로 들어가면 GPS가 끊기므로, GPS가 잡히는 동안은 땅 위(0층)로 놓고
끊긴 뒤의 경사로만 센다. 그래서 언덕길에 세운 것과 헷갈리지 않는다. 12/23 저녁 지하 3층에 세운 기록으로 맞췄다.
층 높이는 주차장마다 다르다. 경사로 하나를 한 층으로 보고, 이어진 긴 경사로만 높이로 나눈다. 반 층짜리 짧은 경사로는 모아서 센다.
빙글빙글 이어진 경사로는 한 층쯤 틀릴 수 있다. 차에는 아무것도 보내지 않는다.
콤마 값만 쓰므로 보드나 동글이 없는 차에서도 된다. 폰에는 wayon_cloud_uploader가 다른 상태와 같이 보낸다(parkedFloor).
"""
import asyncio
import json
import math
import os
import time
from collections import deque
from contextlib import suppress
from pathlib import Path

PATH = '/data/parking-floor.json'
B1_KEY = '/data/carrot-b1/key'
GPS = 'gpsLocationExternal', 'gpsLocation'
SERVICES = ['deviceState', 'carState', 'carControl', *GPS]

RAMP_DEG = 3.0       # 이보다 기울면 경사로로 본다. 가속·브레이크로 숙이는 것은 1~2도다
RAMP_GAP_M = 3.0     # 이만큼 평평하게 가면 경사로가 끝난 것이다
RAMP_MIN_M = 1.0     # 이보다 낮은 것은 방지턱이나 물매다
FLOOR_MIN_M = 2.3    # 한 층으로 칠 가장 낮은 높이. 반 층짜리 경사로(1.5m쯤)는 둘을 모아야 넘는다
FLOOR_M = 5.5        # 이어진 긴 경사로를 층으로 나눌 때의 한 층. 한 층짜리 경사로가 7.4m인 곳도 있었다(12/23)
GROUND_S = 5.0       # GPS가 이만큼 이어서 잡혀야 땅 위로 본다. 지하에서도 잠깐씩 잡힌다
GPS_ERROR_M = 25.0   # 이보다 못 믿을 GPS는 끊긴 것으로 친다
ENTRY_S = 20.0       # 입구 경사로를 다 내려간 뒤에야 GPS가 끊기기도 한다. 끊기기 전 이만큼의 경사로도 센다
DRIVE_LOOP_S, IDLE_LOOP_S = 0.1, 1.0
GAP_S = 2.0          # 자료가 이보다 오래 비면 그 사이의 거리는 세지 않는다


def floors(heights):
  """차례로 지나온 경사로의 높이(m, 내려가면 음수)를 층수로."""
  level, rest = 0, 0.0
  for h in heights:
    rest = h if rest * h < 0 else rest + h   # 방향이 바뀌면 모으던 것을 버린다
    if abs(rest) >= FLOOR_MIN_M:
      level += int(math.copysign(max(1, math.floor(abs(rest) / FLOOR_M + 0.5)), rest))
      rest = 0.0
  return level


class FloorCounter:
  """level: 마지막으로 세운 층(지하 3층이면 -3, 땅 위 0, 모르면 None)."""

  def __init__(self, level=None):
    self.base, self.ramps, self.ramp = level, deque(maxlen=64), None
    self.at = self.fixed = None   # 앞 자료의 때, GPS가 이어서 잡히기 시작한 때
    self.flat = 0.0

  def update(self, t, speed, pitch, gps):
    """speed m/s(후진이면 음수), pitch 도(앞이 들리면 양수, 모르면 None), gps: 지금 믿을 만하게 잡히는가."""
    gap, self.at = 0 if self.at is None else t - self.at, t
    self.fixed = (t if self.fixed is None else self.fixed) if gps else None
    if self.fixed is not None and t - self.fixed >= GROUND_S:
      self.base = 0
      while self.ramps and t - self.ramps[0][0] > ENTRY_S:
        self.ramps.popleft()
    if not 0 < gap <= GAP_S or pitch is None:
      return
    way = speed * gap
    if abs(pitch) >= RAMP_DEG:
      height = way * math.sin(math.radians(pitch))
      if self.ramp is not None and self.ramp * height < 0:
        self.finish(t)
      self.ramp, self.flat = (self.ramp or 0.0) + height, 0.0
    elif self.ramp is not None:
      self.flat += abs(way)
      if self.flat >= RAMP_GAP_M:
        self.finish(t)

  def finish(self, t):
    if self.ramp is not None and abs(self.ramp) >= RAMP_MIN_M:
      self.ramps.append((t, self.ramp))
    self.ramp, self.flat = None, 0.0

  def park(self):
    """시동을 껐다. 세운 층을 돌려주고, 다음 주행은 여기서부터 센다."""
    if self.at is not None:
      self.finish(self.at)
      outside = self.fixed is not None and self.at - self.fixed >= GROUND_S
      self.base = 0 if outside else None if self.base is None else self.base + floors(h for _, h in self.ramps)
    self.ramps.clear()
    self.at = self.fixed = None
    return self.base


class Store:
  """마지막으로 세운 층 {level: 지하 3층이면 -3, at: ms}. 콤마를 다시 켜도 남는다. 달리는 동안에는 비운다."""

  def __init__(self, path=None):
    self.path = Path(path or PATH)

  def load(self):
    with suppress(OSError, ValueError, KeyError, TypeError):
      d = json.loads(self.path.read_text())
      return {'level': int(d['level']), 'at': int(d['at'])}
    return None

  def save(self, floor):
    tmp = self.path.with_name(self.path.name + '.tmp')
    tmp.write_text(json.dumps(floor))
    os.replace(tmp, self.path)


class Motion:
  """콤마 메시지에서 층을 세는 데 쓸 값만 꺼낸다."""

  def __init__(self, sm):
    self.sm = sm

  def fresh(self, name):
    return self.sm.alive[name] and self.sm.recv_frame[name] > 0

  def onroad(self):
    """시동이 켜져 있나. 아직 모르면 None."""
    return bool(self.sm['deviceState'].started) if self.sm.recv_frame['deviceState'] > 0 else None

  def read(self):
    """속도(m/s, 후진이면 음수), 차의 기울기(도, 모르면 None), GPS가 믿을 만하게 잡히는가."""
    cs = self.sm['carState']
    pose = self.sm['carControl'].orientationNED if self.fresh('carState') and self.fresh('carControl') else ()
    speed = abs(cs.vEgo) * (-1 if str(cs.gearShifter) == 'reverse' else 1)
    gps = any(self.fresh(name) and self.sm[name].hasFix and self.sm[name].horizontalAccuracy <= GPS_ERROR_M for name in GPS)
    return speed, math.degrees(pose[1]) if len(pose) == 3 else None, gps


class ParkingFloor:
  """콤마 메시지로 층을 세어 적어 둔다."""

  def __init__(self, motion, store=None, clock=time.monotonic, wall=time.time):
    self.motion, self.store, self.clock, self.wall = motion, store or Store(), clock, wall
    self.counter, self.driving = FloorCounter((self.store.load() or {}).get('level')), False

  def tick(self):
    """한 번 보고, 다음에 볼 때까지 쉴 시간을 돌려준다."""
    onroad = self.motion.onroad()
    if onroad:
      if not self.driving:
        # 달리는 동안 콤마가 꺼지면 어디에 세웠는지 모른다. 옛 층을 다시 보여 주지 않게 미리 지운다
        self.driving = True
        self.store.save(None)
      self.counter.update(self.clock(), *self.motion.read())
    elif onroad is False and self.driving:
      self.driving, level = False, self.counter.park()
      self.store.save(None if level is None else {'level': level, 'at': round(self.wall() * 1000)})
    return DRIVE_LOOP_S if onroad else IDLE_LOOP_S

  def step(self, log):
    try:
      before = self.driving
      self.motion.sm.update(0)
      wait = self.tick()
      if before and not self.driving:
        log(f'parking_floor: {self.store.load()}')
      return wait
    except Exception as e:   # 층을 못 세도 같은 프로그램의 다른 일은 그대로 돈다
      log(f'parking_floor: {type(e).__name__}')
      return IDLE_LOOP_S

  async def watch(self, log, sleep=asyncio.sleep):
    while True:
      await sleep(self.step(log))


def parked(store=None):
  """폰에 알릴 층. 지하에 세워 둔 때만 있다."""
  floor = (store or Store()).load()
  return floor if floor and floor['level'] < 0 else None


def b1_alerts_counts(params, key=B1_KEY, dongle=None):
  """보드나 OBD 동글이 있는 GM 차. 거기서는 b1_alerts가 이미 듣고 있는 메시지로 센다(매니저가 그것을 켜는 조건과 같다)."""
  from openpilot.selfdrive.carrot.obd_control import ADDRESS_PATH, is_gm
  model = params.get('CarName')
  model = model.decode('utf-8', 'replace') if isinstance(model, bytes) else model
  return any(os.path.isfile(p) for p in (key, dongle or ADDRESS_PATH)) and (not model or is_gm(model))


def watch_everywhere(params, log, subscribe, elsewhere=b1_alerts_counts, sleep=time.sleep):
  """나머지 차. 클라우드 키가 있는 모든 콤마에서 도는 wayon_cloud_uploader 안의 한 가닥이다."""
  floor, look = None, 0.0
  while True:
    if floor is None or not floor.driving:   # 세워 둔 동안 보드나 동글을 등록하거나 뗄 수 있다. 메시지 자리를 두 번 쓰지 않는다
      look -= IDLE_LOOP_S
      if look <= 0:
        look = 30.0
        try:
          there = elsewhere(params)
          floor = None if there else floor or ParkingFloor(Motion(subscribe(SERVICES)))
        except Exception as e:
          log(f'parking_floor: {type(e).__name__}')
    sleep(floor.step(log) if floor else IDLE_LOOP_S)
