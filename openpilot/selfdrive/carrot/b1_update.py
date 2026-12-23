"""Carrot-B1 보드의 펌웨어를 콤마와 같이 올린다. 콤마를 업데이트하면 저장소에 든 보드 펌웨어(b1_firmware/)도 새것이 되고,
차를 세워 둔 동안 b1_alerts가 쥐고 있는 연결로 저절로 올린다. 당근웹 설정 → 외부 연결 기기에서 바로 올릴 수도 있다.

- 주행 중에는 하지 않는다. 저절로 하는 것은 세워 두고 QUIET_S 동안 명령이 없을 때만이다.
- 문·시동 같은 명령이 오거나 시동이 켜지면 그 자리에서 그만두고 비킨다. 보드는 쓰지 않는 칸에 받으므로 하던 펌웨어 그대로다.
- 새 펌웨어가 제대로 켜지지 못하면 보드가 스스로 앞 펌웨어로 돌아간다. 그런 파일을 저절로 되풀이해 올리지 않는다(FAILS).
- 번호(tx뒤 숫자)가 더 큰 것만 올린다. 받기 전용 보드(tx가 아닌 것)와 더 새 시험판은 건드리지 않는다.
"""
import asyncio
import hashlib
import json
import os
import re
import struct
import time
from contextlib import suppress
from pathlib import Path

FOLDER = Path(__file__).parent / 'b1_firmware'
BEGIN, DATA, END, ABORT = 0x10, 0x11, 0x12, 0x13
ACTIVE, DONE, REJECTED = 1, 2, 3   # 보드가 알리는 받기 상태
QUIET_S = 120        # 세워 두고 이만큼 조용하면 저절로 올린다
RETRY_S = 600        # 보드가 받지 않았거나 도중에 비킨 뒤 다시 해 보기까지
FAILS = 3            # 같은 파일이 이만큼 안 되면 저절로는 더 하지 않는다. 단추로는 할 수 있다
ANSWER_S = 20        # 보드가 이만큼 아무 말이 없으면 그만둔다
RESTART_S = 90       # 새 펌웨어로 켜지고 다시 붙기까지 기다리는 시간
SETTLED_S = 17       # 새 펌웨어는 켜지고 15초를 버텨야 굳는다
AHEAD = 6            # 보드가 받았다고 한 곳보다 앞서 보내는 조각 수


def number(name):
  """'tx23-20261224' → 23. 보내기를 할 수 있는 펌웨어가 아니면 None."""
  m = re.match(r'tx(\d+)', name or '')
  return int(m[1]) if m else None


def release(folder=FOLDER):
  """저장소에 든 펌웨어의 이름과 빌드. 없거나 이상하면 None(업데이트할 것이 없는 것으로 친다)."""
  try:
    told = json.loads((folder / 'board.json').read_text())
    if number(told['name']) and re.fullmatch(r'[0-9a-f]{8}', told['build']) and re.fullmatch(r'[0-9a-f]{64}', told['sha256']):
      return {k: told[k] for k in ('name', 'build', 'sha256')}
  except (OSError, ValueError, KeyError, TypeError):
    pass
  return None


def image(told, folder=FOLDER):
  """펌웨어 내용. 이 보드용이고, 끝까지 온전하고, 올린 뒤에도 무선으로 다시 고칠 수 있는 것만 돌려준다. 아니면 ValueError."""
  d = (folder / 'board.bin').read_bytes()
  if hashlib.sha256(d).hexdigest() != told['sha256']:
    raise ValueError('sha256')
  if not 300_000 < len(d) <= 0x140000 or d[0] != 0xE9 or d[12] != 9 or d[32:36] != b'\x32\x54\xcd\xab':
    raise ValueError('not a board image')
  if d[23] != 1 or hashlib.sha256(d[:-32]).digest() != d[-32:]:
    raise ValueError('damaged')
  if d[176:180].hex() != told['build'] or told['name'].encode() not in d or b'can-ble=1' not in d:
    raise ValueError('not the released build')
  return d


class Stopped(Exception):
  """펌웨어 탓이 아닌 까닭으로 그만둠(명령, 시동, 끊김, 보드가 바쁨)."""


class Refused(Exception):
  """보드가 받던 파일을 거절함."""


class Updater:
  """b1_alerts가 붙어 있는 동안 불러 준다: status·reply·ota는 보드의 소식, tick은 고리마다, lost는 끊겼을 때."""

  def __init__(self, log, home, folder=FOLDER, clock=time.monotonic):
    self.log, self.path, self.folder, self.clock = log, home / 'update.json', folder, clock
    self.release = release(folder)
    self.board, self.firmware, self.build, self.uptime = None, None, None, 0
    self.box, self.task, self.percent = asyncio.Queue(), None, 0
    self.asked, self.quiet_from, self.not_before, self.sent_at = False, clock(), 0., None
    self.failed = False                 # 마지막으로 해 본 것이 안 됐다(화면에 보인다)
    self.memory = self._load()          # {'build', 'fails', 'sent'}. sent: 다 올렸고 새것으로 켜졌는지 아직 모른다

  def _load(self):
    try:
      m = json.loads(self.path.read_text())
      if self.release and m['build'] == self.release['build']:
        return {'build': m['build'], 'fails': int(m['fails']), 'sent': bool(m['sent'])}
    except (OSError, ValueError, KeyError, TypeError):
      pass
    return {'build': self.release and self.release['build'], 'fails': 0, 'sent': False}

  def _save(self, **change):
    self.memory.update(change)
    with suppress(OSError):
      temporary = self.path.with_suffix('.tmp')
      temporary.write_text(json.dumps(self.memory))
      os.replace(temporary, self.path)

  # ── 보드의 소식 ──
  def attach(self, board):
    self.board, self.firmware, self.build = board, None, None

  def status(self, status):
    self.firmware, self.build, self.uptime = status.firmware, status.build, status.uptime
    if not self.memory['sent'] or self.sending:
      return
    if self.build == self.memory['build']:
      if self.uptime >= SETTLED_S:
        self._save(sent=False, fails=0)
        self.sent_at, self.failed = None, False
        self.log(f'b1_update: 보드 업데이트 완료 · {self.firmware} 빌드 {self.build}')
    elif self.sent_at is None or not self.uptime > self.clock() - self.sent_at + 5 or self.clock() - self.sent_at > RESTART_S:
      # 다시 켜졌는데(또는 한참 지났는데) 옛 펌웨어다. 막 다 받은 옛 펌웨어의 마지막 말은 지나친다
      self._save(sent=False, fails=self.memory['fails'] + 1)
      self.sent_at, self.failed = None, True
      self.log(f'b1_update: 새 펌웨어가 제대로 켜지지 않아 보드가 {self.firmware}로 돌아왔다')

  def reply(self, op, code):
    if op == BEGIN and code:
      self.box.put_nowait(('begin', code))

  def ota(self, state, offset):
    self.box.put_nowait((state, offset))

  def lost(self):
    self.box.put_nowait(('lost', 0))
    if self.memory['sent']:
      self.firmware = None              # 새것으로 켜지면 이름부터 다시 듣는다
      if self.board is not None:
        self.board.firmware = None

  # ── 할 일이 있나 ──
  @property
  def newer(self):
    """지금 붙은 보드에 올릴 새 펌웨어가 있나."""
    mine = number(self.firmware)
    return bool(self.release and mine is not None and number(self.release['name']) > mine)

  @property
  def sending(self):
    return self.task is not None and not self.task.done()

  @property
  def restarting(self):
    """다 올리고 보드가 새것으로 켜지기를 기다리는 중."""
    return self.memory['sent'] and self.sent_at is not None and self.clock() - self.sent_at < RESTART_S

  def told(self):
    """설정 화면에 보일 것."""
    state = 'sending' if self.sending else 'restarting' if self.restarting else \
            'failed' if self.newer and (self.failed or self.memory['fails'] >= FAILS) else None
    return {'latest': self.release['name'] if self.newer else None,
            'update': {'state': state, 'percent': self.percent if state == 'sending' else None} if state else None}

  def ask(self, parked, busy):
    """설정 화면의 단추. 한 단어로 답한다."""
    if self.sending or self.restarting:
      return 'ok'
    if self.board is None or self.board.state != 'connected' or self.firmware is None:
      return 'offline'
    if not self.newer:
      return 'latest'
    if not parked:
      return 'driving'
    if busy:
      return 'busy'
    self.asked = True
    return 'ok'

  def tick(self, parked, busy):
    """고리마다. parked: 시동이 꺼져 있다. busy: 문·시동 같은 명령을 하는 중이다."""
    now = self.clock()
    if not parked or busy:
      self.quiet_from, self.asked = now, False
      if self.sending:
        self.task.cancel()
      return
    if self.sending or self.restarting or self.memory['sent'] or not self.newer or self.board.state != 'connected':
      return
    if not self.asked and (now - self.quiet_from < QUIET_S or now < self.not_before or self.memory['fails'] >= FAILS):
      return
    self.asked, self.failed, self.percent = False, False, 0
    self.task = asyncio.create_task(self._go(self.board))

  # ── 비키기 ──
  async def step_aside(self):
    """명령을 보내기 바로 전에 부른다. 받던 것은 버리게 하고, 막 다 받았으면 다시 켜지느라 끊길 때까지 기다린다."""
    self.quiet_from = self.clock()
    if self.sending:
      self.task.cancel()
      with suppress(asyncio.CancelledError, Exception):
        await asyncio.wait({self.task}, timeout=3)
    end = self.clock() + 5
    while self.memory['sent'] and self.sent_at is not None and self.board is not None and self.board.state == 'connected' \
          and self.build != self.memory['build'] and self.clock() < end:
      await asyncio.sleep(.1)

  async def close(self):
    if self.sending:
      self.task.cancel()
      with suppress(asyncio.CancelledError, Exception):
        await self.task

  # ── 올리기 ──
  async def _go(self, board):
    try:
      data = image(self.release, self.folder)
    except (OSError, ValueError) as e:
      self.failed, self.release = True, None   # 저장소의 파일이 이상하다. 다음 업데이트까지 하지 않는다
      self.log(f'b1_update: 저장소의 보드 펌웨어를 쓸 수 없음 ({type(e).__name__} {e})')
      return
    self.log(f"b1_update: 보드 업데이트 시작 · {self.firmware} → {self.release['name']}")
    try:
      await self._send(board, data)
    except asyncio.CancelledError:
      self.not_before = self.clock() + RETRY_S
      self.log(f'b1_update: 다른 일이 먼저라 그만둠({self.percent}%)')
      raise
    except Refused as e:
      self.not_before, self.failed = self.clock() + RETRY_S, True
      self._save(fails=self.memory['fails'] + 1)
      self.log(f'b1_update: 보드가 거절함({e})')
    except Exception as e:
      self.not_before, self.failed = self.clock() + RETRY_S, True
      self.log(f'b1_update: 못 올림({type(e).__name__} {e})')

  async def _next(self):
    what, value = await asyncio.wait_for(self.box.get(), ANSWER_S)
    if what == 'lost':
      raise Stopped('끊김')
    if what == 'begin':
      raise Stopped(f'보드가 받지 않음 {value}')
    return what, value

  async def _send(self, board, data):
    """보드가 받았다고 한 곳보다 AHEAD조각 넘게 앞서지 않는다. 다 받으면 보드가 스스로 확인하고 새것으로 켜진다."""
    async def send(op, body=b'', kind='request'):
      await asyncio.shield(board.send(op, body, kind))   # 도중에 비키더라도 보내던 조각은 마저 나간다. 그래야 다음 명령의 번호가 이어진다

    while not self.box.empty():
      self.box.get_nowait()
    step, at, acked, ended = board.block, 0, 0, False
    try:
      await send(BEGIN, struct.pack('<I', len(data)) + hashlib.sha256(data).digest())
      while True:
        state, offset = await self._next()
        if state == REJECTED:
          raise Refused(f'{offset}바이트에서')
        if state == DONE:
          if not ended:
            raise Stopped('순서가 어긋남')
          return
        if state != ACTIVE:
          continue
        acked = max(acked, offset)
        self.percent = acked * 100 // len(data)
        while at < len(data) and at - acked < step * AHEAD:
          await send(DATA, struct.pack('<I', at) + data[at:at + step], 'command')
          at += len(data[at:at + step])
        if acked == len(data) and not ended:
          ended = True
          self.sent_at = self.clock()
          self._save(sent=True)   # 여기부터는 보드가 새것으로 켜질 수 있다. 결과는 다시 붙었을 때 안다
          await send(END)
    except BaseException as e:
      if not ended:
        with suppress(Exception):
          await send(ABORT)
      elif isinstance(e, Refused):
        self.sent_at = None
        self._save(sent=False)
      raise
