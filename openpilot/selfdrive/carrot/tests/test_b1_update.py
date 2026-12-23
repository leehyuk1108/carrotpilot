"""b1_update: 저장소에 든 보드 펌웨어를 언제 어떻게 올리고, 명령이 오면 어떻게 비키는지. 보드 쪽은 B1Ota.h의 규칙을 흉내 낸다."""
import asyncio
import hashlib
import json
import struct
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import b1_alerts as b1
from openpilot.selfdrive.carrot import b1_update as up
from openpilot.selfdrive.carrot.b1_remote import Remote

NEW, OLD = 'tx23-20261224', 'tx22-20261224'


def make_image(name=NEW, size=400_000):
  d = bytearray(b'\xff' * (size - 32))
  d[0], d[12], d[23], d[32:36] = 0xE9, 9, 1, b'\x32\x54\xcd\xab'
  d[176:180] = b'\xaa\xbb\xcc\xdd'
  text = name.encode() + b'\0can-ble=1\0'
  d[1000:1000 + len(text)] = text
  return bytes(d) + hashlib.sha256(d).digest()


def store(folder, data=None, **change):
  data = data or make_image()
  folder.mkdir(exist_ok=True)
  (folder / 'board.bin').write_bytes(data)
  (folder / 'board.json').write_text(json.dumps({'name': NEW, 'build': 'aabbccdd', 'sha256': hashlib.sha256(data).hexdigest(), **change}))
  return folder


class Device:
  """보드 한 대. 연결은 콤마의 Board처럼 보인다."""
  block = 480

  def __init__(self, firmware=OLD, build='00000000', good=True, begin=0, sha_ok=True, reject_at=None):
    self.state, self.firmware = 'connected', None
    self.name, self.build, self.good, self.begin, self.sha_ok, self.reject_at = firmware, build, good, begin, sha_ok, reject_at
    self.busy, self.got, self.size, self.parts, self.ops, self.up, self.flashed = False, b'', 0, 0, [], 5000, 0
    self.slow = 0

  def wire(self, updater):
    self.updater = updater
    updater.attach(self)
    self.tell()

  def tell(self):
    self.firmware = self.name
    self.updater.status(NS(firmware=self.name, build=self.build, uptime=self.up))

  async def send(self, op, body=b'', kind='request'):
    await asyncio.sleep(self.slow)
    assert self.state == 'connected'
    self.ops.append(op)
    ack = self.updater.ota
    if op == up.BEGIN:
      if self.begin:
        return self.updater.reply(op, self.begin)
      self.busy, self.got, self.size, self.digest = True, b'', *struct.unpack('<I', body[:4]), body[4:]
      ack(1, 0)
    elif op == up.DATA:
      assert kind == 'command'
      if not self.busy:
        return ack(3, len(self.got))
      assert struct.unpack('<I', body[:4])[0] == len(self.got) and len(body) <= 4 + self.block
      if self.reject_at is not None and len(self.got) >= self.reject_at:
        self.busy = False
        return ack(3, len(self.got))
      self.got += body[4:]
      self.parts += 1
      if len(self.got) == self.size or self.parts % 3 == 0:
        ack(1, len(self.got))
    elif op == up.END:
      ok = self.busy and self.sha_ok and hashlib.sha256(self.got).digest() == self.digest
      self.busy, self.flashed = False, self.flashed + ok
      ack(2 if ok else 3, len(self.got))
    elif op == up.ABORT:
      self.busy = False

  def restart(self, clock, seconds=20):
    """다 받은 보드가 다시 켜진다. 못 버티면 앞 펌웨어로."""
    self.state = 'retry'
    self.updater.lost()
    clock.t += seconds
    if self.good:
      self.name, self.build = NEW, 'aabbccdd'
    self.state, self.up = 'connected', seconds - 1
    self.tell()


class Clock:
  t = 1000.

  def __call__(self):
    return self.t


@pytest.fixture
def rig(tmp_path):
  clock, log = Clock(), []
  store(tmp_path / 'fw')
  return NS(clock=clock, log=log, home=tmp_path, new=lambda: up.Updater(log.append, tmp_path, tmp_path / 'fw', clock))


async def finish(u):
  await asyncio.wait({u.task}, timeout=20)
  assert u.task.done()


def start(u, clock):
  clock.t += up.QUIET_S + 1
  u.tick(True, False)


def run(coro):
  return asyncio.run(asyncio.wait_for(coro, 30))


def test_a_parked_car_gets_the_firmware_that_came_with_the_comma(rig):
  async def go():
    u, d = rig.new(), Device()
    d.wire(u)
    u.tick(True, False)
    assert not u.sending and u.told() == {'latest': NEW, 'update': None}   # 막 세웠다. 아직 하지 않는다
    start(u, rig.clock)
    assert u.sending and u.told()['update'] == {'state': 'sending', 'percent': 0}
    await finish(u)
    assert d.flashed == 1 and d.got == make_image() and up.ABORT not in d.ops
    assert u.told()['update'] == {'state': 'restarting', 'percent': None} and u.restarting
    d.tell()                                                  # 다시 켜지기 직전 옛 펌웨어의 마지막 말
    assert u.restarting
    d.restart(rig.clock)
    assert u.told() == {'latest': None, 'update': None} and u.memory == {'build': 'aabbccdd', 'fails': 0, 'sent': False}
    start(u, rig.clock)
    assert not u.sending                                      # 한 번이면 된다
  run(go())
  assert '완료' in rig.log[-1]


@pytest.mark.parametrize('name, goes', [('tx9-20261222', True), (OLD, True), (NEW, False), ('tx24-20270101', False), ('ble3-20261222', False), ('', False)])
def test_only_to_a_newer_number_and_never_to_a_listen_only_board(rig, name, goes):
  async def go():
    u, d = rig.new(), Device(name)
    d.wire(u)
    start(u, rig.clock)
    assert u.sending == goes == u.newer and (u.told()['latest'] == NEW) == goes
    await u.close()
  run(go())


@pytest.mark.parametrize('parked, busy', [(False, False), (True, True), (False, True)])
def test_never_while_driving_or_during_a_command_and_it_starts_counting_again(rig, parked, busy):
  async def go():
    u, d = rig.new(), Device()
    d.wire(u)
    rig.clock.t += 9999
    u.tick(parked, busy)
    u.tick(True, False)
    assert not u.sending and d.ops == []
    rig.clock.t += up.QUIET_S - 1
    u.tick(True, False)
    assert not u.sending
    rig.clock.t += 2
    u.tick(True, False)
    assert u.sending
    await u.close()
  run(go())


async def halfway(u, d):
  while len(d.got) < 100_000:
    await asyncio.sleep(0)


def test_a_door_command_goes_first_and_the_board_keeps_its_firmware(rig):
  async def go():
    u, d = rig.new(), Device()
    d.wire(u)
    start(u, rig.clock)
    await halfway(u, d)
    d.slow = .02                                              # 조각 하나가 나가는 도중에 명령이 온다
    await asyncio.sleep(.01)
    await u.step_aside()
    assert d.ops[-1] == up.ABORT and not d.busy and d.flashed == 0 and not u.sending
    assert u.told() == {'latest': NEW, 'update': None} and u.memory['fails'] == 0   # 실패가 아니다
    d.slow = 0
    start(u, rig.clock)
    assert not u.sending                                      # 잠깐 뒤에 바로 또 하지 않는다
    rig.clock.t += up.RETRY_S
    u.tick(True, False)
    await finish(u)
    assert d.flashed == 1
  run(go())


@pytest.mark.parametrize('parked, busy', [(False, False), (True, True)])
def test_turning_the_key_stops_it(rig, parked, busy):
  async def go():
    u, d = rig.new(), Device()
    d.wire(u)
    start(u, rig.clock)
    await halfway(u, d)
    u.tick(parked, busy)
    await finish(u)
    assert d.ops[-1] == up.ABORT and d.flashed == 0 and u.memory['fails'] == 0
  run(go())


def test_a_command_right_after_the_last_byte_waits_for_the_restart(rig):
  async def go():
    u, d = rig.new(), Device()
    d.wire(u)
    start(u, rig.clock)
    await finish(u)
    waiting = asyncio.create_task(u.step_aside())
    await asyncio.sleep(.25)
    assert not waiting.done()                                 # 지금 보내면 다시 켜지느라 결과를 모르게 된다
    d.state = 'retry'
    await asyncio.wait_for(waiting, 1)
  run(go())


def test_a_firmware_that_cannot_start_is_given_up_after_a_few_tries(rig):
  async def go():
    u, d = rig.new(), Device(good=False)
    d.wire(u)
    for n in range(1, up.FAILS + 1):
      rig.clock.t += up.RETRY_S
      start(u, rig.clock)
      await finish(u)
      d.restart(rig.clock)
      assert u.memory['fails'] == n and u.told()['update']['state'] == 'failed' and not u.restarting
    rig.clock.t += 99999
    u.tick(True, False)
    assert not u.sending
    again = rig.new()                                         # 콤마를 다시 켜도 그대로다
    d.wire(again)
    start(again, rig.clock)
    assert not again.sending and again.told()['update']['state'] == 'failed'
    assert again.ask(True, False) == 'ok'                     # 단추로는 할 수 있다
    again.tick(True, False)
    d.good = True
    await finish(again)
    d.restart(rig.clock)
    assert again.told() == {'latest': None, 'update': None} and again.memory['fails'] == 0
  run(go())


def test_the_result_is_known_even_if_the_comma_restarted_meanwhile(rig):
  async def go():
    u, d = rig.new(), Device()
    d.wire(u)
    start(u, rig.clock)
    await finish(u)
    after, before = rig.new(), rig.new()
    d.name, d.build, d.up = NEW, 'aabbccdd', 3
    d.wire(after)
    assert after.memory['sent']                               # 켜진 지 3초. 아직 굳지 않았다
    d.up = 30
    d.tell()
    assert not after.memory['sent'] and after.memory['fails'] == 0
    d.name, d.build, d.up = OLD, '00000000', 40
    d.wire(before)
    assert before.memory['fails'] == 1 and before.told()['update']['state'] == 'failed'
  run(go())


def test_a_board_that_never_restarted_is_not_waited_for_forever(rig):
  async def go():
    u, d = rig.new(), Device()
    d.wire(u)
    start(u, rig.clock)
    await finish(u)
    rig.clock.t += up.RESTART_S + 1
    assert not u.restarting
    d.up = 9000
    d.tell()
    assert u.memory == {'build': 'aabbccdd', 'fails': 1, 'sent': False}
  run(go())


@pytest.mark.parametrize('how, fails', [({'reject_at': 90_000}, 1), ({'sha_ok': False}, 1), ({'begin': 3}, 0), ({'begin': 2}, 0)])
def test_what_the_board_refuses(rig, how, fails):
  async def go():
    u, d = rig.new(), Device(**how)
    d.wire(u)
    start(u, rig.clock)
    await finish(u)
    assert d.flashed == 0 and u.memory == {'build': 'aabbccdd', 'fails': fails, 'sent': False}
    assert u.told()['update']['state'] == 'failed'
    start(u, rig.clock)
    assert not u.sending
  run(go())


def test_a_lost_link_and_a_silent_board(rig, monkeypatch):
  monkeypatch.setattr(up, 'ANSWER_S', .05)

  async def go():
    u, d = rig.new(), Device()
    d.wire(u)
    start(u, rig.clock)
    await halfway(u, d)
    d.state = 'retry'
    u.lost()
    await finish(u)
    assert not u.memory['sent'] and u.memory['fails'] == 0 and d.flashed == 0
    d.state, d.busy = 'connected', False
    d.wire(u)
    rig.clock.t += up.RETRY_S
    u.ota = lambda state, offset: None
    start(u, rig.clock)
    await finish(u)
    assert d.ops[-1] == up.ABORT and not u.memory['sent']
  run(go())


@pytest.mark.parametrize('harm', ['sha256', 'build', 'name', 'chip', 'cut', 'missing', 'json'])
def test_a_damaged_file_is_never_sent(rig, harm):
  folder = rig.home / 'fw'
  if harm in ('sha256', 'build', 'name'):
    store(folder, **{harm: {'sha256': 'a' * 64, 'build': '12345678', 'name': 'tx99-20270101'}[harm]})
  elif harm == 'chip':
    d = bytearray(make_image())
    d[12] = 0
    store(folder, bytes(d))
  elif harm == 'cut':
    store(folder, make_image()[:-100])
  elif harm == 'missing':
    (folder / 'board.bin').unlink()
  else:
    (folder / 'board.json').write_text('{')

  async def go():
    u, d = rig.new(), Device()
    d.wire(u)
    start(u, rig.clock)
    if u.task:
      await finish(u)
    assert d.ops == [] and not u.newer
    rig.clock.t += 99999
    u.tick(True, False)
    assert not u.sending
  run(go())


def test_what_the_button_answers(rig):
  async def go():
    u, d = rig.new(), Device()
    assert u.ask(True, False) == 'offline'
    d.wire(u)
    assert u.ask(False, False) == 'driving' and u.ask(True, True) == 'busy' and not u.asked
    assert u.ask(True, False) == 'ok'
    u.tick(True, False)                                       # 기다리지 않고 바로
    assert u.sending and u.ask(True, False) == 'ok'
    await finish(u)
    d.restart(rig.clock)
    assert u.ask(True, False) == 'latest'
  run(go())


class Inputs:
  def __init__(self, onroad=False):
    self.on = onroad

  def read(self):
    return dict(alert='', shown=False, blink=(False, False), near=(False, False), depart=(False, False), lane_side=0), None, False

  lamps = lambda self: (None, False)  # noqa: E731
  armed = reversing = lambda self: False  # noqa: E731

  def onroad(self):
    return self.on


@pytest.mark.parametrize('firmware', [OLD, 'tx9-20261222'])
def test_the_whole_loop_from_an_old_board_to_the_new_one(rig, monkeypatch, tmp_path, firmware):
  """b1_alerts의 hold·drive에 실제로 이어서: 붙고, 올리고, 끊겼다 다시 붙고, 화면에 보일 것이 바뀐다."""
  monkeypatch.setattr(b1, 'STATUS', str(tmp_path / 'status.json'))
  monkeypatch.setattr(b1, 'PARKED_LOOP_S', .01)
  monkeypatch.setattr(b1, 'read_key', lambda: b'k' * 32)
  monkeypatch.setattr(up, 'QUIET_S', 0)
  seen, stop = [], []

  async def go():
    u = rig.new()
    remote = Remote(rig.log.append, cloud=NS(post=lambda *a: 200), home=tmp_path)
    remote.updater = u
    device = Device(firmware)
    device.updater = u

    def make(key, on_frames, on_reply, on_status, on_state, stream, on_ota):
      async def alive():
        while True:
          if device.flashed and device.name != NEW:
            on_state('retry: ConnectionError')
            device.state = 'retry'
            await asyncio.sleep(.1)
            assert device.firmware is None                    # 새 이름을 듣기 전에는 옛 이름을 믿지 않는다
            device.name, device.build, device.up, device.state = NEW, 'aabbccdd', 20, 'connected'
            on_state('connected')
          on_status(NS(firmware=device.name, build=device.build, uptime=device.up, rate=0))
          seen.append(json.loads((tmp_path / 'status.json').read_text()) if (tmp_path / 'status.json').exists() else {})
          await asyncio.sleep(.01)
      device.run = alive
      return device
    lock = b1.Lock(tmp_path)
    lock.take()
    lock.wanted = lambda: bool(stop)
    monkeypatch.setattr(remote, 'kick', asyncio.Event())

    async def ender():
      while not (seen and seen[-1].get('state') == 'connected' and seen[-1].get('firmware') == NEW and seen[-1].get('latest') is None):
        await asyncio.sleep(.02)
      await asyncio.sleep(.1)
      stop.append(1)
    monkeypatch.setattr(b1.asyncio, 'sleep', asyncio.sleep)
    await asyncio.gather(b1.hold(b'k' * 32, Inputs(), lock, rig.log.append, remote, make, lambda: True, u), ender())
    assert device.flashed == 1 and u.memory['fails'] == 0
  run(go())
  first = next(s for s in seen if s.get('firmware'))
  assert first['state'] == ('connected' if firmware == OLD else 'old firmware') and first['latest'] == NEW
  assert seen[-1]['update'] is None


def test_an_old_board_with_nothing_newer_is_left_as_before(rig, monkeypatch, tmp_path):
  monkeypatch.setattr(b1, 'STATUS', str(tmp_path / 'status.json'))
  (tmp_path / 'fw' / 'board.json').unlink()

  async def go():
    u, d = rig.new(), Device('tx9-20261222')
    d.wire(u)
    return await b1.drive(d, Inputs(), lambda: False, rig.log.append, remote=NS(set_onroad=lambda v: None, onroad=False, busy=False), updater=u)
  assert run(go()) == 'old firmware'


@pytest.mark.parametrize('how', ['command', 'wake'])
def test_a_phone_command_stops_the_update_before_it_speaks_to_the_board(rig, tmp_path, how):
  async def go():
    u, d = rig.new(), Device()
    remote = Remote(rig.log.append, home=tmp_path)
    remote.updater = u
    d.wire(u)
    remote.attach(d)
    remote.status(NS(uptime=1, rate=0))
    start(u, rig.clock)
    await halfway(u, d)
    send = d.send

    async def answer(op, body=b'', kind='request'):
      await send(op, body, kind)
      if op == 0x30:
        assert not d.busy                                     # 보드가 아직 받는 중이면 '업데이트 중'이라고 거절한다
        remote.reply(op, 0, '[tx] ARMED' if body == b'\x80' else '[tx] LOCK OK 100 ms' if body == b'\1' else '[tx] RSOFF OK 100 ms')
    d.send = answer
    if how == 'command':
      status, _ = await remote.begin(remote.outcome('DOOR_LOCK'))
      assert status == 'done' and d.ops[-3:] == [up.ABORT, 0x30, 0x30]
    else:                                                     # 자는 차를 깨우는 것도 보드에 말을 건다
      remote.sleep = lambda s: asyncio.sleep(0)
      await remote.wake()
      assert d.ops[-2:] == [up.ABORT, 0x30]
  run(go())


def test_the_firmware_in_the_repository():
  """저장소에 든 진짜 파일. 이름·빌드·내용이 맞고, 콤마 코드가 요구하는 것보다 낮지 않다."""
  told = up.release()
  assert told and up.number(told['name']) >= b1.MIN_FIRMWARE
  data = up.image(told)
  for trace in (b'/Users/', b'/home/', b'C:\\Users'):         # 만든 컴퓨터의 흔적을 배포하지 않는다
    assert trace not in data
