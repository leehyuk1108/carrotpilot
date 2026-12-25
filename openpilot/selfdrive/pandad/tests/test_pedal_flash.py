"""The pedal flasher against a small model of the pedal's bootloader. The real bootloaders were run in an emulator (docs)."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import random
import signal
import struct
import threading

import pytest

from opendbc.car import crc8_pedal
from openpilot.selfdrive.pandad import pedal_cal, pedal_flash

OLD = b'\x11' * 64


TRAVERSE, BOLT_EUV = b'GNEV0000P0000000', b'G1F60000N0000000'   # characters 2 to 17


def car(gear=1, rpm=0, vin=TRAVERSE):
  return [(0x1f5, bytes([0x0c, 0x0c, 0, gear, 0, 0, 1, 0]), 0), (0x0c9, b'\x80' + struct.pack('>H', rpm * 4) + bytes(5), 0),
          (0x514, vin[:8], 0), (0x4e1, vin[8:], 0)]


class Clock:
  now = 1000.

  def monotonic(self):
    self.now += 0.0002
    return self.now

  def sleep(self, seconds):
    self.now += seconds


class Pedal:
  """App and bootloader of a comma pedal, and the panda in between."""
  def __init__(self, version=b'v1.7.17--6bf927f5-DEBUG', loader=False, alive=True, valid=lambda app: True):
    self.version, self.loader, self.alive, self.valid = version, loader, alive, valid
    self.app, self.out, self.log, self.count = OLD, [], [], 0
    self.pointer, self.need, self.data, self.reply = 0, 0, b'', b''
    self.unlocked, self.erased, self.lose, self.mode, self.closed = False, [], lambda count: False, None, False
    self.index, self.modes, self.resets, self.car = 0, [], 0, lambda: car()
    self.voltage, self.inputs = 11400, lambda: (617, 305)

  # the panda
  def set_power_save(self, enabled): pass
  def close(self): self.closed = True
  def reset(self, reconnect): self.resets, self.mode = self.resets + 1, 0

  def set_safety_mode(self, mode=0, param=0):
    self.modes.append(mode)
    self.mode = mode

  def health(self): return {'safety_mode': self.mode, 'voltage': self.voltage}
  def send_heartbeat(self, engaged): assert engaged is False
  def can_send(self, address, data, bus): self.can_send_many([(address, data, bus)])

  def can_send_many(self, frames):
    for address, data, bus in frames:
      assert bus == 0 and self.mode == 17
      self.count += 1
      if self.alive and not self.lose(self.count):
        self.receive(address, bytes(data))

  def can_recv(self):
    if self.alive and not self.loader:
      self.index = (self.index + 1) % 16
      body = struct.pack('>HHB', *self.inputs(), 5 << 4 | self.index)
      self.out += [(0x201, body + bytes([crc8_pedal(body)])), (0x201, bytes(6))]
    out, self.out = self.out, []
    return [(address, data, 0) for address, data in out] + self.car() + [(0x201, b'\xff' * 6, 128)]

  # the pedal
  def receive(self, address, data):
    if not self.loader:
      if (address, data) == (0x200, bytes.fromhex('cefaadde1e0bb00a')):
        self.loader = True
      return
    if address != 1:
      return
    kind = data[0] & 0xf0
    if kind == 0x10:
      self.need, self.data = (data[0] & 15) << 8 | data[1], data[2:]
      self.out.append((2, b'\x30' + b'\0' * 7))
    elif kind == 0x20 and self.need:
      self.data += data[1:]
      if len(self.data) >= self.need:
        self.need, reply = 0, self.handle(self.data[:self.need])
        if reply is not None and len(reply) < 8:
          self.out.append((2, bytes([len(reply)]) + reply.ljust(7, b'\0')))
        elif reply:
          self.out.append((2, struct.pack('>H', 0x1000 | len(reply)) + reply[:6]))
          self.reply = reply[6:]
    elif kind == 0x30:
      while self.reply:
        self.out.append((2, b'\x21' + self.reply[:7].ljust(7, b'\0')))
        self.reply = self.reply[7:]

  def handle(self, data):
    endpoint, size = struct.unpack('<HH', data[:4])
    if endpoint == 2:
      assert self.unlocked
      self.app = self.app[:self.pointer] + data[4:4 + size]
      self.pointer += size
      return b''
    command, value = data[5], struct.unpack('<H', data[6:8])[0]
    self.log.append(command)
    done = 0
    if command == 0xd6:
      return self.version
    if command == 0xd8:
      self.loader = not self.valid(self.app)
      return None
    if command == 0xb1:
      self.unlocked, self.pointer = True, 0
    if command == 0xb2:
      assert value in (1, 2, 3)
      self.erased.append(value)
      self.app, done = b'', 0xff
    return bytes([0xff, done, command, ~command & 255]) + b'\xde\xad\xd0\x0d' + struct.pack('<I', pedal_flash.APP_START + self.pointer)


@pytest.fixture(autouse=True)
def clock(monkeypatch, tmp_path):
  value = Clock()
  monkeypatch.setattr(pedal_flash, 'time', value)
  for name in ('REQUEST', 'STATUS', 'RECORD', 'LOCK', 'BUSY'):
    monkeypatch.setattr(pedal_flash, name, tmp_path / f'{name}.json')
  return value


CODE = pedal_flash.load('traverse-2022')


def test_the_images_are_whole_and_each_car_has_one():
  for key in pedal_flash.IMAGES:
    code = pedal_flash.load(key)
    assert struct.unpack('<I', code[:4])[0] == len(code) - 128  # signed length


@pytest.mark.parametrize('vin, image', [
  (BOLT_EUV, 'bolt-2022'), (b'G1F60000P0000000', 'bolt-2022'), (TRAVERSE, 'traverse-2022'), (b'GNEV0000N0000000', 'traverse-2022'),
  (b'G1F70000K0000000', None), (b'G1F70000N0000000', None), (b'G1F60000R0000000', None), (b'GNEV0000R0000000', None), (b'GNEV0000M0000000', None),
  (b'LAZA0000J0000000', None), (b'LAPD0000N0000000', None)])
def test_only_the_cars_the_images_were_made_for(vin, image):
  frames = {address: (0., data) for address, data, _ in car(vin=vin)}
  assert pedal_flash.image_for(frames) == (True, image)
  del frames[0x4e1]
  assert pedal_flash.image_for(frames) == (False, None)
  pedal = Pedal()
  pedal.car = lambda: car(vin=vin)
  if image != 'traverse-2022':   # asked for by run(): the car has the last word
    status, record = run(pedal)
    assert status['code'] == 'car' and record is None and pedal.app == OLD and not pedal.count and 17 not in pedal.modes


@pytest.mark.parametrize('vin', [b'\xff' * 16, bytes(16), b'GNE' + bytes(5) + b'P' + bytes(7), b'GNEV0000P000000\0', b'GNEV 000P0000000', b'GNEV0000P0000'])
def test_half_a_vin_is_none(vin):
  assert pedal_flash.image_for({address: (0., data) for address, data, _ in car(vin=vin)}) == (False, None)
  pedal = Pedal()
  pedal.car = lambda: car(vin=vin)
  assert run(pedal)[0]['code'] == 'car' and not pedal.count


@pytest.mark.parametrize('key', list(pedal_flash.IMAGES))
def test_flash(key):
  pedal, code, order = Pedal(), pedal_flash.load(key), []
  pedal.car = lambda: car(vin=BOLT_EUV if key == 'bolt-2022' else TRAVERSE)
  found = pedal_flash.flash(pedal, key, lambda stage, percent=None: order.append(stage), lambda state: order.append((state, pedal.app)))
  assert pedal.app == code and found['tracks'] == [617, 305] and found['heard'] and pedal.erased == [1]
  assert list(dict.fromkeys(order)) == ['find', ('unfinished', OLD), 'write', 'check', ('done', code)]


@pytest.mark.parametrize('key', ('measure', 'traverse-2022'))
@pytest.mark.parametrize('seconds', (0., 1.5, 2.65))
@pytest.mark.parametrize('after', (1, 8, 76))
def test_it_says_when_it_heard_the_pedal_last(monkeypatch, tmp_path, clock, key, seconds, after):
  """And that it did not, when the pedal was off since its new firmware began: before its first word, or later. A calibration asks
  about that, but nothing comes after a verified one: that is not done then."""
  vin, _, _ = session(monkeypatch, tmp_path)
  class Off(Pedal):
    reads, last = 0, 0.
    def can_recv(self):
      if self.erased and not self.loader:
        self.reads += 1
        if self.reads == after:
          clock.now += seconds
          self.index -= after > 1    # the count goes on as if nothing had been
          self.inputs = lambda: (640, 320)
        self.last = clock.now
      return super().can_recv()
  pedal = Off()
  pedal.car = (lambda: car(vin=vin)) if key == 'measure' else pedal.car
  status, record = run(pedal, key)
  if seconds > 2. and key != 'measure':
    assert (status['state'], status['code'], record['state']) == ('error', 'silent', 'unfinished')
    return
  assert (status['state'], record['state']) == ('done', 'done')
  assert status['heard'] == (0. if seconds > 2. else pytest.approx(pedal.last, abs=.01))
  assert status['tracks'] == ([640, 320] if seconds > 2. or after < 60 else [617, 305])      # what is there now


def test_a_request_that_could_not_be_written_is_not_waited_for(monkeypatch):
  write = pedal_flash.write
  def full(path, *args, **more):
    if path == pedal_flash.REQUEST:
      raise OSError(28, 'full')
    write(path, *args, **more)
  monkeypatch.setattr(pedal_flash, 'write', full)
  with pytest.raises(OSError):
    pedal_flash.ask('traverse-2022')
  assert pedal_flash.read(pedal_flash.STATUS) is None and pedal_flash.request() is None


def test_a_pedal_that_waits_in_its_bootloader_is_flashed_too():
  pedal = Pedal(loader=True)
  pedal_flash.flash(pedal, 'traverse-2022')
  assert pedal.app == CODE


@pytest.mark.parametrize('lost', [60, 700, 1500])
def test_a_lost_frame_starts_over(lost):
  pedal = Pedal()
  pedal.lose = lambda count: count == lost
  pedal_flash.flash(pedal, 'traverse-2022')
  assert pedal.app == CODE and pedal.erased == [1, 1]


@pytest.mark.parametrize('pedal, code', [
  (Pedal(alive=False), 'absent'), (Pedal(version=b'v1.7.17-RELEASE'), 'bootloader'), (Pedal(valid=lambda app: app == OLD), 'rejected')])
def test_what_goes_wrong(pedal, code):
  with pytest.raises(pedal_flash.PedalError) as error:
    pedal_flash.flash(pedal, 'traverse-2022')
  assert error.value.code == code and pedal.mode == 0 and pedal.modes[0] == 17
  if code == 'bootloader':
    assert pedal.app == OLD and not pedal.erased and not pedal.loader  # untouched and running again


@pytest.mark.parametrize('broken', ['set_power_save', 'can_send', 'can_recv', 'send_heartbeat'])
def test_the_panda_is_silent_after_any_error(broken):
  pedal = Pedal()
  def fail(*args): raise OSError('usb')
  setattr(pedal, broken, fail)
  with pytest.raises(OSError):
    pedal_flash.flash(pedal, 'traverse-2022')
  assert pedal.mode == 0 and pedal.modes[-1] == 0


def test_a_panda_that_does_not_go_silent_is_restarted_and_the_flash_still_counts(monkeypatch):
  pedal, asked = Pedal(), []
  pedal.health = lambda: asked.append(1) or {'safety_mode': 17, 'voltage': 12000}
  status, record = run(pedal)
  assert status['code'] == 'open' and pedal.resets == 1 and record['state'] == 'done' and pedal.app == CODE


@pytest.mark.parametrize('frames, code', [(car(gear=4), 'drive'), (car(gear=0), 'drive'), (car(rpm=650), 'engine'), ([], 'off'), (car()[:1], 'off')])
def test_only_in_p_with_the_engine_off(frames, code):
  pedal = Pedal()
  pedal.car = lambda: frames
  with pytest.raises(pedal_flash.PedalError) as error:
    pedal_flash.flash(pedal, 'traverse-2022')
  assert error.value.code == code and 17 not in pedal.modes and not pedal.count and not pedal.loader
  late = Pedal()   # out of P while the pedal enters its bootloader
  late.car = lambda: frames if late.loader else car()
  status, record = run(late)
  assert status['code'] == code and record is None and late.app == OLD and not late.erased and not late.loader and late.mode == 0


def test_the_last_look_is_right_before_the_first_erase():
  pedal = Pedal()
  pedal.car = lambda: car(gear=4) if 0xb0 in pedal.log else car()
  status, record = run(pedal)
  assert status['code'] == 'drive' and record is None and pedal.app == OLD and not pedal.erased and not pedal.loader
  pedal = Pedal()   # erased already and cut off: finish it, whatever the car does now
  pedal.lose = lambda count: count == 700
  pedal.car = lambda: car(rpm=650) if pedal.erased else car()
  assert run(pedal)[1]['state'] == 'done' and pedal.erased == [1, 1]


@pytest.mark.parametrize('command', [0xb1, 0xb2])
def test_a_lost_answer_before_the_first_erase_does_not_skip_that_look(command):
  pedal = Pedal()
  def handle(data):
    reply = Pedal.handle(pedal, data)
    if data[5] == command and pedal.log.count(command) == 1:
      pedal.car = lambda: car(rpm=650)
      return None
    return reply
  pedal.handle = handle
  status, record = run(pedal)
  assert status['code'] == 'engine' and pedal.erased == ([] if command == 0xb1 else [1]) and pedal.mode == 0
  assert (record is None and pedal.app == OLD and not pedal.loader) if command == 0xb1 else record['state'] == 'unfinished'


def test_not_on_an_empty_battery():
  pedal = Pedal()
  pedal.voltage = 10900
  assert run(pedal)[0]['code'] == 'battery' and not pedal.count and pedal.mode == 0


def test_messages_that_are_not_the_pedal_do_not_count():
  class Panda(Pedal):
    def can_recv(self): return car() + [(0x201, bytes(6), 0), (2, b'', 0), (2, b'\x04', 0), (2, bytes(7), 0)]
  with pytest.raises(pedal_flash.PedalError) as error:
    pedal_flash.flash(Panda(), 'traverse-2022')
  assert error.value.code == 'absent'
  class Frozen(Pedal):
    def can_recv(self): return [(0x201, body + bytes([crc8_pedal(body)]), 0) for body in (struct.pack('>HHB', 617, 305, index) for index in (2, 9))]
  with pytest.raises(pedal_flash.LinkLost):
    pedal_flash.Link(Frozen()).sensors()


def run(pedal, key='traverse-2022'):
  pedal_flash.ask(key)
  pedal_flash.run(pedal_flash.request(), ['serial'], lambda serial: pedal)
  return pedal_flash.read(pedal_flash.STATUS), pedal_flash.read(pedal_flash.RECORD)


def test_run_reports_and_leaves_the_panda_silent():
  pedal = Pedal()
  status, record = run(pedal)
  assert (status['state'], status['tracks'], record['state']) == ('done', [617, 305], 'done')
  assert pedal.mode == 0 and pedal.closed and pedal_flash.request() is None


def test_a_cut_off_flash_is_remembered_and_can_be_repeated():
  pedal = Pedal()
  pedal.lose = lambda count: count > 700
  status, record = run(pedal)
  assert (status['code'], record['state'], pedal.mode, pedal.closed) == ('interrupted', 'unfinished', 0, True)
  pedal.lose = lambda count: False
  assert run(pedal)[1]['state'] == 'done' and pedal.app == CODE


def test_without_a_pedal_nothing_is_remembered():
  status, record = run(Pedal(alive=False))
  assert status['code'] == 'absent' and record is None


@pytest.mark.parametrize('command, erased', [(0xb1, []), (0xb2, [1, 1, 1])])
def test_a_bootloader_that_stops_answering_is_left_only_with_the_old_app(command, erased):
  pedal = Pedal(valid=lambda app: app in (OLD, CODE))
  def handle(data):
    reply = Pedal.handle(pedal, data)
    return None if data[5] == command else reply
  pedal.handle = handle
  status, record = run(pedal)
  assert status['code'] == 'interrupted' and pedal.erased == erased and pedal.loader is bool(erased)
  assert record['state'] == 'unfinished' if erased else record is None and pedal.app == OLD


def test_nothing_is_erased_when_that_cannot_be_remembered(monkeypatch):
  write = pedal_flash.write
  def full(path, value, sync=False):
    if path == pedal_flash.RECORD:
      raise OSError('no space left')
    write(path, value, sync)
  monkeypatch.setattr(pedal_flash, 'write', full)
  pedal = Pedal()
  status, record = run(pedal)
  assert status['code'] == 'unexpected' and record is None and pedal.app == OLD and not pedal.erased and not pedal.loader and pedal.mode == 0


def test_a_flash_goes_on_when_it_cannot_be_shown(monkeypatch):
  pedal, write = Pedal(), pedal_flash.write
  def full(path, value, sync=False):
    if path == pedal_flash.STATUS and pedal.erased:
      raise OSError('no space left')
    write(path, value, sync)
  monkeypatch.setattr(pedal_flash, 'write', full)
  assert run(pedal)[1]['state'] == 'done' and pedal.app == CODE and pedal.closed and pedal_flash.request() is None


def test_nothing_is_erased_after_carrot_web_gave_up(clock):
  pedal = Pedal()
  pedal_flash.ask('traverse-2022')
  job = pedal_flash.request()
  assert pedal_flash.take(job)
  clock.now += pedal_flash.ERASE_S
  pedal_flash.run(job, ['serial'], lambda serial: pedal)
  assert pedal_flash.read(pedal_flash.STATUS)['code'] == 'stopped' and pedal.app == OLD and not pedal.count and 17 not in pedal.modes


def slow_record(monkeypatch, happens):
  write = pedal_flash.write
  def slow(path, value, sync=False):
    write(path, value, sync)
    if path == pedal_flash.RECORD and value['state'] == 'unfinished':
      happens()
  monkeypatch.setattr(pedal_flash, 'write', slow)


@pytest.mark.parametrize('was', [None, {'image': 'traverse-2022', 'state': 'unfinished'}, {'image': 'bolt-2022', 'state': 'done'}])
@pytest.mark.parametrize('code', ['engine', 'stopped'])
def test_what_changes_while_the_record_is_saved_still_counts(monkeypatch, clock, was, code):
  pedal = Pedal()
  if was:
    pedal_flash.write(pedal_flash.RECORD, was)
  def happens():
    if code == 'engine':
      pedal.car = lambda: car(rpm=650)
    else:
      clock.now += pedal_flash.ERASE_S
  slow_record(monkeypatch, happens)
  status, record = run(pedal)
  assert status['code'] == code and not pedal.erased and pedal.app == OLD and not pedal.loader and pedal.mode == 0
  assert record == was   # nothing was erased, so nothing has to be finished that had not to be before


@pytest.mark.parametrize('now, code', [(car(gear=4), 'drive'), (car(rpm=650), 'engine')])
def test_the_pedal_stays_in_its_app_when_the_car_changes_before_that(now, code):
  class Changed(Pedal):
    def can_recv(self):
      if self.mode != 17:
        return car()   # the pedal is still to be heard
      self.car = lambda: now
      return super().can_recv()
  pedal, sent = Changed(), []
  pedal.lose = lambda count: sent.append(count)
  status, record = run(pedal)
  assert status['code'] == code and record is None and not sent and pedal.app == OLD and pedal.mode == 0


@pytest.mark.parametrize('fault, waits', [('once', False), ('silent', True), ('usb', True)])
def test_a_pedal_left_in_its_bootloader_is_remembered(fault, waits):
  pedal, faults = Pedal(), []
  receive = pedal.can_recv
  def broken():
    if pedal.loader and (fault == 'usb' or fault == 'once' and not faults):
      faults.append(1)
      raise OSError('usb')
    return [frame for frame in receive() if frame[0] != 2 or fault != 'silent']
  pedal.can_recv = broken
  record = run(pedal)[1]
  assert not pedal.erased and pedal.app == OLD and pedal.mode == 0 and pedal.loader is waits
  assert record == ({'image': 'traverse-2022', 'state': 'unfinished'} if waits else None)
  pedal.can_recv = receive
  assert run(pedal)[1]['state'] == 'done' and pedal.app == CODE


@pytest.mark.parametrize('seconds, then, code', [
  (0.2, car(rpm=650), 'engine'), (1., car(gear=4), 'drive'), (1., [], 'off'), (1., car(), None), (0.2, car(), None)])
def test_messages_that_waited_in_the_panda_are_not_new(monkeypatch, clock, seconds, then, code):
  class Waited(Pedal):
    kept = ()
    def can_recv(self):   # 1170 messages fit into one read
      if not self.kept:
        return super().can_recv()
      out, self.kept = self.kept[:1170], self.kept[1170:]
      return out
  pedal, sent = Waited(), []
  pedal.lose = lambda count: sent.append(count)
  def happens():
    count = int(seconds * 1600)
    pedal.kept = [*(car() + [(0x321, bytes(8), 0)] * 16) * ((count - 240) // 20), *(then + [(0x321, bytes(8), 0)] * 16) * 12]
    clock.now += seconds
    pedal.car = lambda: then
  slow_record(monkeypatch, happens)
  status, record = run(pedal)
  if code:
    assert status['code'] == code and not sent and record is None and pedal.app == OLD
  else:
    assert status['state'] == 'done' and pedal.app == CODE


def test_a_stall_right_before_the_erase_does_not_hide_the_car(clock):
  class Stalls(Pedal):
    def receive(self, address, data):
      super().receive(address, data)
      if self.loader and address == 1 and data[0] & 0xf0 == 0x10 and data[7] == 0xb2:
        clock.now += 1.
  pedal = Stalls()
  status, record = run(pedal)
  assert status['code'] == 'off' and not pedal.erased and record is None and not pedal.loader


def test_a_pedal_that_ignores_the_magic_goes_on_as_before():
  class Deaf(Pedal):
    def receive(self, address, data): pass
  status, record = run(Deaf())
  assert status['code'] == 'refused' and record is None


def test_too_late_for_the_erase_in_the_bootloader(clock):
  class Slow(Pedal):
    def handle(self, data):
      if data[5] == 0xb1:
        clock.now += pedal_flash.ERASE_S
      return super().handle(data)
  pedal = Slow()
  status, record = run(pedal)
  assert status['code'] in ('stopped', 'interrupted') and record is None and pedal.app == OLD and not pedal.erased and not pedal.loader


def test_the_engine_starts_between_the_frames_of_the_first_erase():
  class Late(Pedal):
    def receive(self, address, data):
      super().receive(address, data)
      if self.loader and address == 1 and data[0] & 0xf0 == 0x10 and data[7] == 0xb2:
        self.car = lambda: car(rpm=650)
  pedal = Late()
  status, record = run(pedal)
  assert status['code'] == 'engine' and not pedal.erased and pedal.app == OLD and not pedal.loader and record is None


def test_a_finished_flash_is_not_called_unfinished_when_that_cannot_be_saved(monkeypatch):
  write = pedal_flash.write
  def full(path, value, sync=False):
    if path == pedal_flash.RECORD and value['state'] == 'done':
      raise OSError('no space left')
    write(path, value, sync)
  monkeypatch.setattr(pedal_flash, 'write', full)
  pedal = Pedal()
  status, record = run(pedal)
  assert status['state'] == 'done' and record is None and pedal.app == CODE


def test_a_flash_is_busy_until_it_ends_and_no_other_begins(clock):
  pedal, seen = Pedal(), []
  def look(count):
    if count == 700:
      clock.now += 2 * pedal_flash.HOLD_S
      seen.extend([pedal_flash.request(), pedal_flash.busy(), pedal_flash.ask('traverse-2022')])
    return False
  pedal.lose = look
  assert not pedal_flash.busy()
  status, _ = run(pedal)
  assert seen == [None, True, False] and status['state'] == 'done' and not pedal_flash.busy() and pedal_flash.ask('traverse-2022')


def test_the_panda_that_did_not_go_silent_is_not_forgotten_over_another():
  class Refuses(Pedal):
    def health(self): return {'safety_mode': 0, 'voltage': 12000}
  stuck = Pedal()
  stuck.health = lambda: {'safety_mode': 17, 'voltage': 12000}
  pedal_flash.ask('traverse-2022')
  pedal_flash.run(pedal_flash.request(), ['a', 'b'], {'a': Refuses(), 'b': stuck}.get)
  assert pedal_flash.read(pedal_flash.STATUS)['code'] == 'open' and stuck.resets == 1 and stuck.app == CODE


def test_requests_are_one_at_a_time_and_run_out(clock):
  assert pedal_flash.ask('bolt-2022') and not pedal_flash.ask('bolt-2022')
  first = pedal_flash.request()
  clock.now += pedal_flash.START_S
  assert pedal_flash.request() is None and not pedal_flash.take(first)
  assert pedal_flash.ask('bolt-2022')
  second = pedal_flash.request()
  assert not pedal_flash.take(first) and pedal_flash.take(second) and not pedal_flash.take(second)
  clock.now += pedal_flash.START_S
  assert pedal_flash.request() and not pedal_flash.ask('bolt-2022')   # a taken one lasts longer
  pedal_flash.finish(first, 'done')   # the old one does not end the new one
  assert pedal_flash.request()['id'] == second['id'] and pedal_flash.read(pedal_flash.STATUS)['state'] == 'running'


def test_two_at_once_make_one_request():
  with ThreadPoolExecutor(8) as pool:
    assert sum(pool.map(lambda _: pedal_flash.ask('bolt-2022'), range(8))) == 1


def test_the_panda_in_the_car_is_found_among_several():
  class Other(Pedal):
    def can_recv(self): return []
  class Refuses(Pedal):
    def health(self): return {'safety_mode': 0, 'voltage': 12000}
  pedals = {'a': Other(), 'b': Refuses(), 'c': Pedal()}
  pedal_flash.ask('traverse-2022')
  pedal_flash.run(pedal_flash.request(), ['a', 'b', 'c'], pedals.get)
  assert pedal_flash.read(pedal_flash.STATUS)['state'] == 'done' and pedals['c'].app == CODE and all(pedal.closed for pedal in pedals.values())


class Process:
  def __init__(self):
    self.ended, self.signals = threading.Event(), []

  def wait(self):
    assert self.ended.wait(5)

  def send_signal(self, number):
    self.signals.append(number)
    self.ended.set()


def test_wait_ends_pandad_only_for_a_request_and_offroad(monkeypatch):
  jobs = []
  monkeypatch.setattr(pedal_flash, 'run', lambda job, serials: jobs.append((job['image'], serials)))
  process = Process()
  threading.Timer(1.3, process.ended.set).start()
  pedal_flash.wait(process, ['a'], lambda: True)
  assert not process.signals and not jobs
  pedal_flash.ask('bolt-2022')
  process = Process()
  threading.Timer(1.3, process.ended.set).start()
  pedal_flash.wait(process, ['a'], lambda: False)
  assert not process.signals and not jobs
  pedal_flash.REQUEST.unlink()
  pedal_flash.ask('bolt-2022')
  process = Process()
  pedal_flash.wait(process, ['a'], lambda: True)
  assert process.signals == [signal.SIGINT] and jobs == [('bolt-2022', ['a'])]
  monkeypatch.setattr(pedal_flash, 'run', lambda job, serials: pytest.fail())
  pedal_flash.ask('bolt-2022')
  pedal_flash.take(pedal_flash.request())   # and then that pandad was gone
  process = Process()
  process.ended.set()
  pedal_flash.wait(process, ['a'], lambda: True)
  assert pedal_flash.read(pedal_flash.STATUS)['code'] == 'stopped' and pedal_flash.request() is None


def session(monkeypatch, tmp_path, vin=b'LAZA0000J0000000'):
  monkeypatch.setattr(pedal_cal, 'SESSION', tmp_path / 'session.json')
  mark = pedal_cal.car_mark({0x514: (0, vin[:8]), 0x4e1: (0, vin[8:])})
  def save(**more):
    fit = {'tables': [[20 * knot for knot in range(pedal_cal.KNOTS)]] * 2, 'swap': False}
    pedal_cal.SESSION.write_text(json.dumps({'version': 1, 'car': mark, 'fit': fit, **more}))
  save()
  return vin, mark, save


def test_a_calibration_is_written_only_as_it_was_asked_for(monkeypatch, tmp_path):
  vin, mark, save = session(monkeypatch, tmp_path)
  def flash(other=None):
    pedal = Pedal()
    pedal.car = lambda: car(vin=vin if other is None else other)
    assert pedal_flash.ask('fitted')
    job = pedal_flash.request()
    assert job['car'] == mark and pedal_flash.take(job)
    return pedal, job
  pedal, job = flash()
  save(fit={'tables': [[21 * knot for knot in range(pedal_cal.KNOTS)]] * 2, 'swap': False})   # another one meanwhile
  pedal_flash.run(job, ['serial'], lambda serial: pedal)
  assert pedal_flash.read(pedal_flash.STATUS)['code'] == 'image' and not pedal.erased
  save()
  other = b'LAZA0000K9999999'
  pedal, job = flash(other)
  save(car=pedal_cal.car_mark({0x514: (0, other[:8]), 0x4e1: (0, other[8:])}))                # and even for this one
  pedal_flash.run(job, ['serial'], lambda serial: pedal)
  assert pedal_flash.read(pedal_flash.STATUS)['code'] == 'car' and not pedal.erased
  save()
  pedal, job = flash()
  pedal_flash.run(job, ['serial'], lambda serial: pedal)
  assert pedal_flash.read(pedal_flash.STATUS)['state'] == 'done' and pedal.app == pedal_flash.load('fitted')
  assert pedal_flash.read(pedal_flash.RECORD) == {'image': 'fitted', 'state': 'done', 'car': mark}


def test_car_and_tables_of_a_request_belong_together(monkeypatch, tmp_path):
  vin, mark, save = session(monkeypatch, tmp_path)
  other = {'version': 1, 'car': 'other', 'fit': {'tables': [[21 * knot for knot in range(pedal_cal.KNOTS)]] * 2, 'swap': False}}
  mine = pedal_cal.session()
  sessions = iter([mine, other])
  monkeypatch.setattr(pedal_cal, 'session', lambda: next(sessions, other))   # another one from the next look on
  assert pedal_flash.ask('fitted')
  job = pedal_flash.request()
  assert job['car'] == mark and job['sha256'] == pedal_flash.hashlib.sha256(pedal_flash.load('fitted', mine)).hexdigest()
  pedal = Pedal()
  pedal.car = lambda: car(vin=vin)
  assert pedal_flash.take(job)
  pedal_flash.run(job, ['serial'], lambda serial: pedal)
  assert pedal_flash.read(pedal_flash.STATUS)['code'] == 'image' and not pedal.erased


def test_a_calibration_needs_the_pedal_on_the_accelerator(monkeypatch, tmp_path):
  vin, _, _ = session(monkeypatch, tmp_path)
  def flash(inputs):
    pedal = Pedal()
    pedal.car, pedal.inputs = lambda: car(vin=vin), inputs
    assert pedal_flash.ask('measure')
    job = pedal_flash.request()
    assert pedal_flash.take(job)
    pedal_flash.run(job, ['serial'], lambda serial: pedal)
    return pedal, pedal_flash.read(pedal_flash.STATUS)
  pedal, status = flash(lambda: (25, 57))      # only on the harness box
  assert status['code'] == 'absent' and not pedal.log and not pedal.erased and pedal_flash.read(pedal_flash.RECORD) is None
  low = iter(range(0, 600, 20))                # it averages after the power came
  pedal, status = flash(lambda: (min(617, 2 * next(low, 600)), min(305, next(low, 600))))
  assert status['state'] == 'done' and pedal.erased
  pedal = Pedal()                              # the car says all at once, the pedal only now and then
  pedal.car, receive, last = lambda: car(vin=vin), pedal.can_recv, [0.]
  def rare():
    frames = receive()
    if not pedal.log and pedal_flash.time.monotonic() - last[0] < .05:
      return [frame for frame in frames if frame[0] != pedal_flash.SENSOR]
    last[0] = pedal_flash.time.monotonic()
    return frames
  pedal.can_recv = rare
  assert pedal_flash.flash(pedal, 'measure') and pedal.erased
  seen = iter([(617, 305), (25, 57), (25, 57)])         # it was, a moment ago
  pedal, status = flash(lambda: next(seen, (25, 57)))
  assert status['code'] == 'absent' and not pedal.log and not pedal.erased
  pedal, status = flash(lambda: (25, 57) if pedal_flash.read(pedal_flash.STATUS)['stage'] == 'check' else (617, 305))
  assert (status['state'], status['code']) == ('error', 'absent') and pedal_flash.read(pedal_flash.RECORD)['state'] == 'done'


def test_a_verified_one_goes_only_into_the_car_it_was_asked_for(monkeypatch, tmp_path):
  _, _, _ = session(monkeypatch, tmp_path)
  mine, his = (pedal_cal.car_mark({pedal_flash.VIN[0]: (0., vin[:8]), pedal_flash.VIN[1]: (0., vin[8:])}) for vin in (TRAVERSE, b'GNEV0000P0000001'))
  begun = {'car': mine, 'touched': True}

  def flash(of, inputs=(617, 305)):
    pedal = Pedal()
    pedal.car, pedal.inputs = car, lambda: inputs
    assert pedal_flash.ask('traverse-2022', of)
    job = pedal_flash.request()
    assert pedal_flash.take(job)
    pedal_flash.run(job, ['serial'], lambda serial: pedal)
    return pedal, pedal_flash.read(pedal_flash.STATUS), pedal_flash.read(pedal_flash.RECORD)

  pedal, status, record = flash(his)
  assert status['code'] == 'car' and not pedal.erased and record is None
  pedal, status, record = flash(mine, (25, 57))       # allowed on the harness box alone, but that does not end a calibration
  assert status['state'] == 'done' and record['loose'] and pedal_flash.unfit(begun, record) and not pedal_flash.unfit({}, record)
  pedal, status, record = flash(mine)
  assert status['state'] == 'done' and 'loose' not in record and not pedal_flash.unfit(begun, record)
  pedal, status, record = flash(None)
  assert status['state'] == 'done' and pedal_flash.unfit(begun, record)       # nobody knows whose it was


def test_the_warning_never_ends_in_between(monkeypatch, tmp_path):
  _, _, _ = session(monkeypatch, tmp_path)
  mine = pedal_cal.car_mark({pedal_flash.VIN[0]: (0., TRAVERSE[:8]), pedal_flash.VIN[1]: (0., TRAVERSE[8:])})
  begun, seen, write = {'car': mine, 'touched': True}, [], pedal_flash.write
  def noted(path, value, *args, **kwargs):
    write(path, value, *args, **kwargs)
    if path == pedal_flash.RECORD:
      seen.append(pedal_flash.unfit(begun, pedal_flash.read(path)))
  monkeypatch.setattr(pedal_flash, 'write', noted)
  pedal = Pedal()
  pedal.car, pedal.inputs = car, lambda: (25, 57)
  pedal.health = lambda: {'safety_mode': 17, 'voltage': 12000}       # and the panda does not go silent afterwards
  assert pedal_flash.ask('traverse-2022', mine)
  job = pedal_flash.request()
  assert pedal_flash.take(job)
  pedal_flash.run(job, ['serial'], lambda serial: pedal)
  assert seen == [True, True] and pedal_flash.read(pedal_flash.STATUS)['code'] == 'open'


def test_the_finished_one_goes_only_onto_a_pedal_that_runs(monkeypatch, tmp_path):
  vin, _, save = session(monkeypatch, tmp_path)
  measured = {'rest': {'x': [309, 601]}}
  # Only the bootloader is left: it may be any pedal. One that is put back was not measured just now, and is compared afterwards.
  for key, state, raw in (('fitted', 'error', measured), ('measure', 'done', measured), ('fitted', 'done', {})):
    save(raw=raw)
    pedal = Pedal(loader=True)
    pedal.car = lambda: car(vin=vin)
    assert pedal_flash.ask(key)
    job = pedal_flash.request()
    assert pedal_flash.take(job)
    pedal_flash.run(job, ['serial'], lambda serial, pedal=pedal: pedal)
    assert pedal_flash.read(pedal_flash.STATUS)['state'] == state and bool(pedal.erased) == (state == 'done')


def test_the_finished_one_goes_only_onto_the_pedal_that_was_measured(monkeypatch, tmp_path):
  vin, _, save = session(monkeypatch, tmp_path)
  def flash(inputs, rest):
    save(raw={'rest': {'x': rest}})
    pedal = Pedal()
    pedal.car, pedal.inputs = lambda: car(vin=vin), inputs
    assert pedal_flash.ask('fitted')
    job = pedal_flash.request()
    assert pedal_flash.take(job)
    pedal_flash.run(job, ['serial'], lambda serial: pedal)
    return pedal, pedal_flash.read(pedal_flash.STATUS)
  pedal, status = flash(lambda: (305, 617), [200, 381])
  assert status['code'] == 'other_pedal' and not pedal.log and not pedal.erased
  assert flash(lambda: (305, 617), [309.4, 601.2])[1]['state'] == 'done'
  up = iter(range(0, 1000, 4))                 # another one whose power just came
  def rising():
    now = min(1., next(up, 1000) / 1000)
    return int(305 * now), int(617 * now)
  pedal, status = flash(rising, [200, 381])
  assert status['code'] in ('other_pedal', 'absent') and not pedal.log and not pedal.erased
  clock, real = Clock(), pedal_flash.time
  monkeypatch.setattr(pedal_flash, 'time', clock)
  def one(values):
    """50 a second by the clock. values: seconds since the first -> what it gives, or None when it says nothing."""
    save(raw={'rest': {'x': [305., 617.]}})
    pedal, sent = Pedal(), []
    pedal.car, receive, first = lambda: car(vin=vin), pedal.can_recv, clock.now
    def can_recv():
      if pedal.loader or pedal.erased:
        return receive()
      now = values(clock.now - first)
      if now is None or sent and clock.now - sent[-1] < .02:
        return pedal.car()
      sent.append(clock.now)
      pedal.inputs = lambda: now
      return receive()
    pedal.can_recv = can_recv
    assert pedal_flash.ask('fitted')
    job = pedal_flash.request()
    assert pedal_flash.take(job)
    pedal_flash.run(job, ['serial'], lambda serial: pedal)
    return pedal_flash.read(pedal_flash.STATUS).get('code'), pedal.erased
  same, other = (305, 617), (200, 381)
  assert one(lambda t: same) == (None, [1])
  for silent in (.3, .8, 1.2):   # time nobody saw is no time it was the same
    assert one(lambda t, silent=silent: None if t % (silent + .1) < silent else other) == ('other_pedal', [])
  assert one(lambda t: None if t % .5 < .3 else same)[1] == []   # never long enough in one piece
  assert one(lambda t: other if t % .4 < .08 else same) == ('other_pedal', [])
  for begins in (.4, .54, .56, .58):           # up to the frame it would have been enough with
    for now in ((341, 690), (305, 690), (25, 57), other):
      assert one(lambda t, begins=begins, now=now: now if t >= begins else same)[1] == []
    assert one(lambda t, begins=begins: (3100, 617) if t >= begins else same)[1] == []
  for now in ((305, 690), (3100, 617), (500, 617), (150, 617)):
    assert one(lambda t, now=now: now if t % .4 < .02 else same) == ('other_pedal', [])
  assert one(lambda t: (305, 617) if t % .1 < .06 else (341, 617) if t % .1 < .08 else (284, 599)) == (None, [1])   # as a Traverse's spikes
  look = pedal_flash.blocked
  for stall, erased in ((0., [1]), (.32, [])):   # right before it starts, and nobody knows what the pedal gives by now
    def late(car, now, stall=stall):
      code = look(car, now)
      clock.now += stall if pedal_flash.read(pedal_flash.RECORD).get('state') == 'unfinished' else 0.
      return code
    monkeypatch.setattr(pedal_flash, 'blocked', late)
    assert one(lambda t: same)[1] == erased
  monkeypatch.setattr(pedal_flash, 'blocked', look)
  monkeypatch.setattr(pedal_flash, 'time', real)
  foot = iter(range(400, 0, -2))
  def lifted():
    more = next(foot, 0)
    return 305 + more // 2, 617 + more
  assert flash(lifted, [305., 617.])[1]['state'] == 'done'


def test_the_end_of_the_output_shows_in_the_pedals_own_counts():
  """A hair off, the engine computer reads the stop as two steps over the stock pedal."""
  stock, raw, inputs, out = synthetic(47.94, 171.36, 412., -19., (0., 1., 0., .965))
  made = pedal_cal.fit(stock, raw)
  check = {name: put_out(made, inputs(way), out) for name, way in (('rest', 0.), ('half', .5), ('full', 1.))}
  check['full']['most'] = check['full']['high'] / out
  check['full']['high'] -= .8
  assert not pedal_cal.judge(stock, check) and pedal_cal.judge(stock, check, made).keys() == {'deep'}


def pressed(stock, made, inputs, frames, bent=None, size=.065, phase=.5, noise=0., chance=None):
  """What a finished pedal says at 50 a second: twice to the floor and once halfway, each in and out within so many frames. Its high
  input reads more around bent than when it was made."""
  span, said = inputs(1.)[1] - inputs(0.)[1], []
  for top in (1., 1., .5):
    ways = [min(top, (frame + phase) / frames) for frame in range(int(frames * top) + 1)]
    for way in ways + [top - way for way in ways]:
      low, high = inputs(way)
      if bent and abs(way - bent) < .12:
        high += span * size * math.cos(math.pi * (way - bent) / .24) ** 2
      pair = [value + (chance.gauss(0., noise) if noise else 0.) for value in put_out(made, (low, high), 1.).values()]
      if not said or abs(max(pair) - max(said[-1])) >= 4:
        said.append(pair)
  try:
    return pedal_cal.aside(stock, stock, made, said)
  except pedal_cal.CalError as error:
    assert error.code == 'slower'


# What a Traverse's low output was off in one frame, each as often as it was seen: at rest, and at the floor
SPIKES = (-21, -4, -2, -1, -1, -1, 0, 0, 0, 0, 0, 0, 1, 1, 1, 2, 7, 13, 20, 24, 36), (-61, -14, -2, -1, -1, -1, 0, 0, 0, 1, 2, 9, 16, 26)


def traverse():
  """What the one that was recorded gives at rest and at the floor, what that is in steps, and the stock pedal."""
  rest, full, scale = (287, 566), (1268, 2536), 255 / 5000
  made = {'out': {'high': (1.608 * scale, 29.3 * scale, 0, 0), 'low': (1.6123 * scale, -10.4 * scale, 0, 0)}}
  highs = [1.608 * scale * value + 29.3 * scale for value in (rest[1], full[1])]
  stock = {name: {'high': high, 'low': .4969 * high + .17} for name, high in (('rest', highs[0]), ('half', sum(highs) / 2), ('full', highs[1]))}
  return rest, full, made, stock


@pytest.mark.parametrize('frames', (8, 12, 30, 200))
def test_an_output_that_is_gone_in_one_frame_shows_wherever_the_foot_is(frames):
  (rest, full, made, stock), chance = traverse(), random.Random(5)
  ways = [0.] * 9 + [frame / frames for frame in range(frames + 1)] + [1.] * 9
  said = []
  for way in ways + ways[::-1]:
    low, high = (a + way * (b - a) for a, b in zip(rest, full, strict=True))
    said.append((round(low + chance.choice(SPIKES[way == 1.])), round(high + chance.gauss(0., 1.5))))
  for at in range(4, len(said)):
    near, (low, high) = said[at - 4:at], said[at]
    assert not pedal_cal.broke(stock, made, [*near, (low, high)])
    for now in ((0, high), (low, 0), (25, 57), (3350, high), (low, 3350), (low - 230, high), (low + 230, high),
                (low, high + 450), (low, high - 450)):
      assert pedal_cal.broke(stock, made, [*near, now]), (at, now, near)
      assert pedal_cal.broke(stock, made, [*(pair[::-1] for pair in near), now[::-1]])
    for share in (.6, 1.3) if frames == 200 else (.6,):   # both outputs. Up, while the foot goes there fast, it may have been the foot.
      for some in range(1, 1 + min(2, frames // 12)):
        jumped = [tuple(value * share for value in pair) for pair in said[at:at + some]]
        after = said[at + some:at + some + 1]
        assert not after or pedal_cal.broke(stock, made, [*said[at - 2:at], *jumped, *after]), (at, share, some)
  assert not pedal_cal.broke(stock, made, [(low + 300, high) for low, high in said[:5]])     # always the same: judge() says what that is
  there = [(low + 60 * at, high + 120 * at) for low, high in said[:1] for at in (0, 1, 0)]
  assert pedal_cal.broke(stock, made, there) and not pedal_cal.broke(stock, made, there, 1)   # with frames missing it may have been the foot
  for bad in range(5):                                                                    # and it shows once the others are there
    assert pedal_cal.broke(stock, made, [(3350, high) if at == bad else (low, high) for at, (low, high) in enumerate(said[:5])])


def test_an_output_that_spikes_is_neither_bent_nor_measured_wrong():
  """At rest and held halfway or at the floor there are far more spikes than frames on the way."""
  (rest, full, made, stock), chance = traverse(), random.Random(4)
  for frames in (30, 50):
    for half in (.36, .42, .5, .58, .64):
      ways = [0.] * 50
      for top in (1., 1., half):
        up = [top * (frame + chance.random()) / frames for frame in range(frames)]
        ways += up + [top] * 150 + up[::-1] + [0.] * 150
      near, said = [], []
      for way in ways:
        low, high = (a + way * (b - a) for a, b in zip(rest, full, strict=True))
        near = [*near, (low + chance.choice(SPIKES[way == 1.]), high + chance.gauss(0., 1.5))][-pedal_cal.NEAR:]
        seen = pedal_cal.settled(near)
        if not said or abs(max(seen) - max(said[-1])) >= 4:
          said.append(seen)
      assert abs(pedal_cal.aside(stock, stock, made, said)) < pedal_cal.ASIDE
      assert len(pedal_cal.curve(said, (rest[0], full[0]), (rest[1], full[1]))) > 8


def test_a_bend_on_the_way_shows_wherever_it_is():
  stock, raw, inputs, _ = synthetic(47.94, 171.36, 412., -19.)
  made, chance = pedal_cal.fit(stock, raw), random.Random(3)
  for frames in (15, 20, 30, 50):
    for phase in (.1, .5, .9):
      assert abs(pressed(stock, made, inputs, frames, phase=phase, noise=5., chance=chance)) < pedal_cal.ASIDE / 2
      for bent in range(12, 89, 3):
        for size in (-.065, .065):
          found = pressed(stock, made, inputs, frames, bent / 100, size, phase, 5., chance)
          assert frames == 15 and found is None or abs(found) > pedal_cal.ASIDE, (frames, bent, size)
  for frames in (6, 8, 10):                    # too fast for either
    for bent in (None, .21, .25):
      assert pressed(stock, made, inputs, frames, bent) is None


@pytest.mark.parametrize('off, loose', ((0, False), (2, False), (3, True), (5, True)))
def test_what_the_last_frames_say_counts(monkeypatch, off, loose):
  """It came off the accelerator while the new firmware was looked at."""
  class Off(Pedal):
    def can_recv(self):
      if self.erased and not self.loader:
        self.reads = getattr(self, 'reads', 0) + 1
        self.inputs = (lambda: (57, 25)) if self.reads > 81 - off else (lambda: (617, 305))
      return super().can_recv()
  status, record = run(Off())
  assert status['state'] == record['state'] == 'done' and record.get('loose', False) == loose
  assert status['tracks'] == ([57, 25] if loose else [617, 305])


def test_far_behind_where_the_output_was_seen_a_step_counts_for_less():
  stock, raw, inputs, out = synthetic(47.94, 171.36, 412., -19., (0., 1., 0., .965))
  made = pedal_cal.fit(stock, raw)
  check = {name: put_out(made, inputs(way), out) for name, way in (('rest', 0.), ('half', .5), ('full', 1.))}
  for value in check.values():
    value |= {'x': [(value[name] - made['out'][name][1]) / made['out'][name][0] for name in ('low', 'high')], 'most': 0}
  per_count, zero, first, last = made['out']['high']
  assert last < max(check['full']['x'])
  for name, off in (('full', {'out_high'}), ('half', {'half_high'})):
    x = max(check[name]['x'])
    line = per_count * x + zero + pedal_cal.MATCH + max(0., x - last) / (last - first) / 2
    for more, found in ((-.05, set()), (.05, off)):
      now = {**check, name: {**check[name], 'high': line + more}}
      assert {key for key in pedal_cal.judge(stock, now, made) if key.endswith('_high')} == found


def test_pressed_to_the_floor_at_the_end_no_board_is_much_stronger():
  """Any resistors, any wrong foot before: the last look is at the floor, and there it shows."""
  chance, passed = random.Random(7), 0
  for _ in range(6000):
    full = chance.uniform(209., 221.)
    rest = full * chance.uniform(.226, .244)
    feet = (chance.choice((0., chance.uniform(0., .08))), 1., 0., chance.choice((1., chance.uniform(.85, 1.))))
    stock, raw, inputs, out = synthetic(rest, full - rest, chance.uniform(370., 660.), chance.uniform(-45., 15.), feet)
    try:
      made = pedal_cal.fit(stock, raw)
    except pedal_cal.CalError:
      continue
    check = {name: put_out(made, inputs(way), out) for name, way in (('rest', 0.), ('half', .5), ('full', 1.))}
    check['full']['most'] = check['full']['high'] / out
    if not pedal_cal.judge(stock, check, made):
      passed += 1
      assert max(stronger(made, rest, full - rest, inputs, out)) < 5., (rest, full, feet)
  assert passed > 100


def test_a_verified_firmware_ends_the_warning():
  session = {'car': 'mine', 'touched': True, 'left': ['his']}
  assert pedal_flash.unfit(session, None) and pedal_flash.unfit(session, None, 'mine') and pedal_flash.unfit(session, None, 'his')
  assert not pedal_flash.unfit(session, None, 'hers') and not pedal_flash.unfit({}, None)
  assert not pedal_flash.unfit(session, {'image': 'bolt-2022', 'state': 'done', 'car': 'mine'})
  assert pedal_flash.unfit(session, {'image': 'bolt-2022', 'state': 'done', 'car': 'hers'})
  assert pedal_flash.unfit(session, {'image': 'bolt-2022', 'state': 'unfinished', 'car': 'mine'})      # not until it is on
  assert pedal_flash.unfit({'car': 'mine'}, {'image': 'bolt-2022', 'state': 'unfinished', 'car': 'mine'})      # over a fitted one
  assert not pedal_flash.unfit({}, {'image': 'bolt-2022', 'state': 'unfinished', 'car': 'mine'})
  assert pedal_flash.unfit({}, {'image': 'measure', 'state': 'done', 'car': 'mine'}, 'mine')
  assert pedal_flash.unfit({'car': 'mine'}, {'image': 'fitted', 'state': 'unfinished', 'car': 'mine'})
  fitted = {'image': 'fitted', 'state': 'done', 'car': 'mine'}
  for known in (session, {'car': 'mine'}, {}):
    assert pedal_flash.unfit(known, fitted) and pedal_flash.unfit(known, fitted, 'mine')      # not checked yet
  assert not pedal_flash.unfit({'car': 'mine'}, {**fitted, 'checked': True}) and not pedal_flash.unfit({}, {**fitted, 'checked': True})
  assert pedal_flash.unfit(session, {**fitted, 'checked': True})      # it begins once more


def synthetic(rest, travel, gain, zero, feet=(0., 1., 0., 1.), between=1., out=0.082):
  """What the calibration measures of an accelerator (steps). gain, zero: of the board, in counts. feet: how far it was pressed at
  rest and at the floor, first of the stock pedal and then of the comma pedal. between: what a comma pedal still in between made of
  the stock one. out: steps per count of its output."""
  gain = gain / 51
  def stock(way): return {'high': between * (rest + travel * way), 'low': between * (rest + travel * way) / 2}
  def inputs(way): return 0.5 * gain * (rest + travel * way), gain * (rest + travel * way) + zero   # low, high
  def raw(way):
    low, high = inputs(way)
    return {'high': out * high, 'low': out * low, 'x': [low, high]}
  up, down, raw_up, raw_down = feet
  value = {'rest': raw(raw_up), 'full': raw(raw_down), 'half': raw((raw_up + raw_down) / 2)}
  value['pairs'] = [inputs(raw_up + (raw_down - raw_up) * step / 99) for step in range(100)]
  return {'rest': stock(up), 'full': stock(down), 'half': stock((up + down) / 2)}, value, inputs, out


def stronger(made, rest, travel, inputs, out):
  """By how many steps it is over the stock pedal, at each hundredth of the way."""
  table = made['tables'][1]
  for step in range(101):
    at = inputs(step / 100)[1]
    knot = int(at) >> 5
    yield out * (table[knot] + (table[knot + 1] - table[knot]) * (at - 32 * knot) / 32) - (rest + travel * step / 100)


def put_out(made, counts, out):
  found = []
  for table, x in zip(made['tables'], counts, strict=True):
    knot = int(x) >> 5
    found.append(out * (table[knot] + (table[knot + 1] - table[knot]) * (x - 32 * knot) / 32))
  return {'low': found[0], 'high': found[1]}


def test_no_foot_makes_a_pedal_stronger_than_its_board_can():
  """Whatever was pressed and whatever was still plugged in, only the resistors decide: 5% more of them is 5% more pedal."""
  good, wrong, chance = 0, 0, random.Random(1225)
  for _ in range(6000):
    full = chance.uniform(209., 221.)
    rest = full * chance.uniform(.226, .244)
    (nominal, zero), spread = chance.choice(pedal_cal.BOARDS), chance.uniform(.95, 1.05)
    zero += chance.uniform(-6., 6.)
    feet = [0., 1., 0., 1.]
    for index, most in enumerate((.09, .15, .09, .3)):
      if chance.random() < .5:
        feet[index] += (-1 if index % 2 else 1) * chance.uniform(0., most)
    between = chance.choice((1., 1., chance.uniform(.9, 1.12)))
    right = feet == [0., 1., 0., 1.] and between == 1.
    stock, raw, inputs, out = synthetic(rest, full - rest, nominal * spread, zero, feet, between)
    try:
      made = pedal_cal.fit(stock, raw)
    except pedal_cal.CalError as error:
      assert not right or abs(spread - 1) > .03, (rest, full, nominal, spread, zero, error.code, str(error))
      continue
    over = list(stronger(made, rest, full - rest, inputs, out))
    if not made['known']:   # taken for another board: see the next one
      continue
    assert max(over) < max(0., spread - 1) * full + 1.5, (rest, full, nominal, spread, zero, feet, between)
    assert between > 1. or over[-1] < 3.5
    good, wrong = good + right, wrong + (not right)
  assert good > 100 and wrong > 300


@pytest.mark.parametrize('stock, x, known', [
  ((.941, 4.137), lambda volts: 618.6 * volts + .5, lambda x: ((1005 * x - 18720) / 1000 * 1.608e-3 + .0293)),     # Traverse
  ((1.04, 4.28), lambda volts: 393.8 * volts - 19.2, lambda x: (1.545 * x + 25) * 1.608e-3 + .012)])               # Bolt EUV
def test_the_firmwares_that_were_made_by_hand_come_out(stock, x, known):
  """The two that drive in cars, from what was measured there."""
  def at(way):
    volts = stock[0] + (stock[1] - stock[0]) * way
    return volts, x(volts)
  def steps(volts): return {'high': 51 * volts, 'low': 25.5 * volts}
  def raw(way): return {'high': .0821 * at(way)[1], 'low': .0821 * at(way)[1] / 2, 'x': [at(way)[1] / 2, at(way)[1]]}
  ways = {'rest': 0., 'half': .5, 'full': 1.}
  made = pedal_cal.fit({name: steps(at(way)[0]) for name, way in ways.items()},
                       {**{name: raw(way) for name, way in ways.items()}, 'pairs': [raw(step / 199)['x'] for step in range(200)]})
  for way in (0., .1, .3, .5, .7, .9, 1.):
    volts, count = at(way)
    table, knot = made['tables'][1], int(count) >> 5
    out = table[knot] + (table[knot + 1] - table[knot]) * (count % 32) / 32
    assert out * .0821 / 51 == pytest.approx(volts, abs=.08) and known(count) == pytest.approx(volts, abs=.1)


@pytest.mark.parametrize('out', [.0625, .082, .105])
def test_a_pedal_of_any_make_is_fitted_from_what_is_measured(out):
  for gain in (290., 310., 430., 460., 500., 690., 745., 827.):
    if not .75 < .082 / out * 619 / gain < 2.2 or out * gain * 219. / 51. > 250.:   # too steep or too flat, or more than a car reads
      continue
    for zero in (-3.5, -1.5, 0.):      # steps
      stock, raw, inputs, _ = synthetic(51., 168., gain, zero * gain / 51., out=out)
      made = pedal_cal.fit(stock, raw)
      over = list(stronger(made, 51., 168., inputs, out))
      assert -6. < min(over) and max(over) < (1. if not made['known'] else 9.), (gain, zero, made['input'], min(over), max(over))
  for gain in (360., 375., 585.):       # near a known one at rest, and less at the floor: that is how a short press looks
    if out * gain * 219. / 51. > 250.:
      continue
    with pytest.raises(pedal_cal.CalError) as error:
      pedal_cal.fit(*synthetic(51., 168., gain, 0., out=out)[:2])
    assert error.value.code == 'travel', gain
  with pytest.raises(pedal_cal.CalError) as error:      # nothing would be left to put out
    pedal_cal.fit(*synthetic(51., 168., 619., 0., out=.05)[:2])
  assert error.value.code == 'output'


def test_the_table_ends_before_the_converter_does():
  """Else no press can show at the end that the output stopped too early."""
  with pytest.raises(pedal_cal.CalError) as error:
    pedal_cal.fit(*synthetic(51., 173., 525., -20., (0., 1., 0., 1.), out=.0552)[:2])      # 227 / .0552 is 4112
  assert error.value.code == 'output'
  made = pedal_cal.fit(*synthetic(51., 173., 525., -20., (0., 1., 0., 1.), out=.0562)[:2])
  assert made['top'] < max(made['tables'][1]) <= 4095


def test_a_converter_at_its_end_is_not_a_measurement():
  made = pedal_cal.fit(*synthetic(50., 169.3, 930., -15., out=.0565)[:2])      # 3984 counts at the floor
  assert made['tables'][made['high']][4095 >> 5] > made['top']      # so a pedal that gets to the end of it is found too deep
  for gain, zero, feet in ((940., -15., (0., 1., 0., 1.)), (1000., 0., (0., 1., 0., 1.)), (1070., -10., (.035, 1., 0., .84))):
    stock, raw, _, _ = synthetic(48., 171., gain, zero, feet, out=.0565)      # the last one would get there only when it is pressed further
    assert raw['full']['x'][1] < 4095 or gain == 1000.
    raw['full'].update(x=[min(4095., x) for x in raw['full']['x']], high=.0565 * min(4095., raw['full']['x'][1]))
    with pytest.raises(pedal_cal.CalError) as error:
      pedal_cal.fit(stock, raw)
    assert error.value.code == ('board' if gain == 1000. else 'output'), gain      # at its end it looks bent
  with pytest.raises(pedal_cal.CalError) as error:      # nor is what the car does not read
    pedal_cal.fit(*synthetic(50., 169.3, 700., 0., out=.085)[:2])
  assert error.value.code == 'output'


@pytest.mark.parametrize('gain, zero', [(290., 11.), (290., 0.), (500., 0.), (700., -10.)])
def test_a_foot_on_the_stock_pedal_does_not_stay_in_the_finished_one(gain, zero):
  for up in range(2, 9):
    stock, raw, inputs, out = synthetic(48., 171., gain, zero, (up / 171., 1., 0., 1.), out=.0821)
    try:
      made = pedal_cal.fit(stock, raw)
    except pedal_cal.CalError as error:
      assert error.code in ('board', 'travel')
      continue
    assert up < 6 and next(stronger(made, 48., 171., inputs, out)) < 5.      # 0.1 V


@pytest.mark.parametrize('gain, zero, foot, depth', [(388., -23., 54., .85), (394., -19., 55., .85), (400., -19., 55., .85), (619., 0., 55., .87)])
def test_a_known_pedal_is_never_a_new_one(gain, zero, foot, depth):
  with pytest.raises(pedal_cal.CalError) as error:
    pedal_cal.fit(*synthetic(47.94, 172.06, gain, zero, ((foot - 47.94) / 172.06, 1., 0., depth))[:2])
  assert error.value.code in ('travel', 'board')


def test_a_short_press_of_an_unknown_pedal_is_seen_at_rest_or_costs_little():
  chance, made_up, refused = random.Random(1226), 0, 0
  for _ in range(6000):
    full = chance.uniform(209., 221.)
    rest = full * chance.uniform(.226, .244)
    gain, zero, depth = chance.uniform(280., 860.), chance.uniform(-3.5, .4), chance.uniform(.8, 1.)
    stock, raw, inputs, out = synthetic(rest, full - rest, gain, zero * gain / 51., (0., 1., 0., depth))
    try:
      made = pedal_cal.fit(stock, raw)
    except pedal_cal.CalError as error:
      refused += 1
      assert depth < .985 or str(error).endswith((' is known', ' at the floor')), (gain, zero, depth, str(error))
      continue
    if not made['known']:
      made_up += 1
      assert max(stronger(made, rest, full - rest, inputs, out)) < 15., (gain, zero, depth)      # 0.3 V, if the last look is as short
  assert made_up > 500 and refused > 500


def test_a_press_that_fits_no_board_is_not_taken():
  for feet in ((0., 1., 0., .88), (.06, 1., 0., 1.), (0., .9, 0., 1.), (0., 1., .06, 1.)):
    with pytest.raises(pedal_cal.CalError) as error:
      pedal_cal.fit(*synthetic(51., 168., 619., 0., feet)[:2])
    assert error.value.code in ('board', 'travel', 'stock'), feet
  with pytest.raises(pedal_cal.CalError) as error:   # one that is known, and as far off as it may be: not taken for a new one
    pedal_cal.fit(*synthetic(47.94, 171.36, 418., -16., (.0354, 1., 0., .884))[:2])
  assert error.value.code == 'board'
  with pytest.raises(pedal_cal.CalError) as error:   # so much less is rather a press
    pedal_cal.fit(*synthetic(51., 168., 394., -19., (0., 1., 0., .9))[:2])
  assert error.value.code == 'travel'
