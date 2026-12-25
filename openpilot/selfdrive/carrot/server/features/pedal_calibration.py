"""Tools > comma pedal > calibration: the steps that make a firmware for this pedal in this car.

For any GM car, also one there is a verified firmware for. The driver unplugs the pedal, presses the accelerator, plugs the pedal
back in and presses it again; this reads both (the engine computer over the OBD dongle, the pedal on CAN), lets
selfdrive/pandad/pedal_cal.py make the tables and has them flashed. One worker thread does the current step. What was measured is
kept on disk, so a page that was closed, a restarted server or the ignition going off costs at most the step it was in.

A finished one is kept (pedal_flash.keep). To put it back it is flashed again and has to pass the same last steps.
"""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, suppress
import hmac
import json
import os
from pathlib import Path
import secrets
import struct
import threading
import time

from aiohttp import web

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.carrot import obd_control as oc
from openpilot.selfdrive.pandad import pedal_cal, pedal_flash
from openpilot.selfdrive.pandad.pedal_cal import DEAD, CalError
from openpilot.system.manager import parked

from . import pedal
from .remote_support import STATE_KEY, response, validate_request

# 'confirm' steps wait for the button, the others run by themselves.
STEPS = ('power', 'off', 'unplug', 'direct', 'power_stock', 'stock_rest', 'stock_full', 'stock_half',
         'off_pedal', 'refit', 'power_pedal', 'measure', 'raw_rest', 'raw_full', 'raw_half',
         'fitted', 'codes', 'check_rest', 'check_full', 'check_half')   # the presses last: what they show is what the car drives with
RESTORE = ('power_pedal', 'fitted', *STEPS[-4:])   # what is left of them when one is put back
PLUGS = {'off': 'power_stock', 'off_pedal': 'power_pedal'}    # what follows once the driver has done what this began
CONFIRM = ('power', 'off', 'unplug', 'direct', 'power_stock', 'off_pedal', 'refit', 'power_pedal', 'measure')
# Where a group of presses begins. The tables go only onto the pedal that was on ever since it was measured.
AGAIN = {'stock': 'stock_rest', 'raw': 'raw_rest', 'fitted': 'measure', 'check': 'check_rest'}

FRESH_S = 0.3         # of CAN, for a last look
READ_S = 0.1          # of CAN at a time, while the dongle answers
IGNITION_S = 12.      # until the car says what it is, which it does once a second
ABSENT_S = 1.         # a pedal that is there speaks 50 times a second
IDLE_S = 90.          # without a page the dongle goes back to its other work
CONNECT_S = 30.
HOLD_S = 2.           # this long still counts as a position
MIN_SAMPLES = 8
STEADY = 2.           # steps of 5 V / 255 a resting or fully pressed pedal may move by
STEADY_HALF = 4.      # and a foot halfway
FULL_SAME = 3.        # two full presses
AGREE = 0.02          # and two measurements of a pedal of a kind nobody measured before
REST_SAME = 2.
SETTLE_S = 3.
SILENT_S = 3.         # without an answer from the dongle
NEXT_S = 0.05         # and so long, and some are missing: 0.044 at most in what a Traverse's said
THIN_S = 0.1          # so long without one of its 50 a second, and nobody knows how deep it was pressed meanwhile
MISSED = 3            # presses that nobody saw enough of
GAP_S = 2.            # without a word from the pedal, and it may be another one
LOST_S = 1.5          # without the car's gear and engine
BACK_S = 75.          # until openpilot is back after a flash
OFF_S = 6.            # until the car is off
MIN_VOLTS = 11.8
DONGLE_S = {True: 600., False: 20.}   # it is kept that long for a driver at the plugs, or in front of an error
NOTHING = 10.         # steps without an accelerator on the car's plug
FLOOR = {'stock': 0.55, 'raw': 0.95, 'check': 0.95}   # of the way that is expected. Not known yet for the stock pedal.
STUCK = 4             # times HOLD_S without getting anywhere
JUMP = 5.             # steps the second sensor may be off the first one, moving or not
SKEW = 0.25           # of what the first one moved between two answers: so far apart both may be within one
OFF_FOOT = 1.5        # steps the stock pedal may rest higher than when the driver had just turned the power on
SAME = 20.            # so near each other the stock and the comma pedal may be the same one: a foot may be on it one time and not the other
PAIRS = 3000
TRAVEL = 165.         # steps of a GM accelerator, until this one is known

PEDAL_CODES = {f'P{number}' for number in (*range(2120, 2129), 2138)}   # the accelerator's two sensors


class Ecm(oc.ElmLink):
  """The dongle, talking to the engine computer. Reads only, but for '04', which clears the trouble codes at the end."""
  INIT = ('ATE0', 'ATL0', 'ATS0', 'ATH0', 'ATSP6', 'ATCAF1', 'ATST32', 'ATAT1', 'ATSH7E0', 'ATCRA7E8')
  BOTH, HIGH, LOW = '01494A1', '01491', '014A1'
  ALLOWED = frozenset(('ATZ', *INIT, 'ATRV', 'ATSH7DF', BOTH, HIGH, LOW, '03', '07', '04'))

  def __init__(self, sock, address=''):
    super().__init__(sock, address)
    self.both = None

  def answer(self, text, wait=1.5):
    """The answer's bytes, several frames put together; b'' for none."""
    lines = [line.replace(' ', '').upper() for line in self.cmd(text, wait)]
    if any(error in line for line in lines for error in oc.BUS_ERRORS):
      raise OSError(f'{text}: {lines}')
    parts = [line.split(':', 1)[1] for line in lines if ':' in line]
    try:
      if parts:
        size = next(int(line, 16) for line in lines if ':' not in line and len(line) == 3)
        return bytes.fromhex(''.join(parts))[:size]
      return next((bytes.fromhex(line) for line in lines if len(line) % 2 == 0 and line[:2] == f'{int(text[:2], 16) + 0x40:02X}'), b'')
    except (ValueError, StopIteration):
      return b''

  def tracks(self):
    """(high, low) as the engine computer reads the two sensors, or None."""
    if self.both is not False:
      data = self.answer(self.BOTH)
      if len(data) == 5 and data[1] == 0x49 and data[3] == 0x4a:
        self.both = True
        return data[2], data[4]
      if self.both:
        return None
      self.both = False   # it takes only one at a time
    high, low = self.answer(self.HIGH), self.answer(self.LOW)
    return (high[2], low[2]) if high[1:2] == b'\x49' and low[1:2] == b'\x4a' and len(high) == len(low) == 3 else None

  def codes(self):
    """Stored and pending trouble codes of the engine computer."""
    found = []
    for mode in ('03', '07'):
      data = self.answer(mode)
      if len(data) < 2 or len(data) < 2 + 2 * data[1]:
        raise CalError('codes_read', data.hex())
      for a, b in zip(data[2:2 + 2 * data[1]:2], data[3:3 + 2 * data[1]:2], strict=False):
        code = f"{'PCBU'[a >> 6]}{a >> 4 & 3}{a & 15:X}{b:02X}"
        if code not in found:
          found.append(code)
    return found

  def clear(self):
    self.cmd('ATSH7DF')   # it takes this one only when everybody is asked
    try:
      return self.answer('04', 4.)[:1] == b'\x44'
    finally:
      self.cmd('ATSH7E0')

  def volts(self):
    try:
      return float(self.cmd('ATRV')[0].upper().rstrip('V'))
    except (IndexError, ValueError):
      return None


def open_ecm():
  address = oc.saved_address(oc.ADDRESS_PATH)
  if not address:
    raise CalError('no_scanner')
  return oc.dongle_connect(address, oc.saved_transport(oc.ADDRESS_PATH, address), link=Ecm)


def ignition_on():
  """None when nobody knows."""
  state = parked.read_state(max_age=parked.STALE_S)
  return bool(state.get('started') or state.get('ignition')) if state else None


def boot_id():
  try:
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()
  except OSError:
    return None


class Gone(Exception):
  """Nobody looks any more, or it was told to do something else."""


class Calibration:
  def __init__(self, eyes, open_link=open_ecm, is_on=ignition_on):
    self.eyes, self.open_link, self.is_on = eyes, open_link, is_on
    self.mutex = threading.RLock()
    self.thread = None
    self.go = threading.Event()
    self.turn = 0             # counts what was asked for, so a step notices that it is outdated
    self.link = self.lease = None
    self.seen = 0.            # by a page
    self.buses, self.bus, self.pedal_at, self.pair = {}, None, 0., None
    self.sure = None          # what ignition() found, while the car has been watched ever since
    self.same = None          # 'raw' while it is the pedal that got the measuring firmware here, 'check' while it is the one that got its own:
                              # it was never silent since
    self.heard = 0.           # when it last spoke
    self.consent = None       # the codes the driver lets go
    self.data = pedal_cal.session()
    self.error, self.show = None, {}
    self.serial = secrets.randbelow(1 << 30)   # of what the page shows, so that a late button does not count for the next step
    if self.data.get('step') in PLUGS and self.data.get('boot') != boot_id():   # the comma went off with the car
      self.data['step'] = PLUGS[self.data['step']]

  @property
  def car(self):
    """The newest frames of the bus with the pedal, or where the car says most."""
    return self.buses.get(max(self.buses, key=lambda bus: len(self.buses[bus]), default=None) if self.bus is None else self.bus, {})

  def touched(self):
    """The pedal of the session's car, or of the one the comma is in now."""
    record = pedal_flash.read(pedal_flash.RECORD)
    return pedal_flash.unfit(self.data, record) or pedal_flash.unfit(self.data, record, pedal.EYES.mark)

  # ***** the page *****

  def view(self):
    with self.mutex:
      self.seen = time.monotonic()
      step = self.data.get('step')
      running = bool(self.thread and self.thread.is_alive())
      error = self.error
      if step in STEPS and step not in CONFIRM and not running and not error:
        error = {'code': 'paused'}
      steps = RESTORE if self.data.get('restore') else STEPS
      return {'step': step or 'intro', 'index': steps.index(step) + 1 if step in steps else 0, 'total': len(steps),
              'confirm': step in CONFIRM, 'busy': running and not error and self.go.is_set(),
              'error': error, 'touched': self.touched() or self.show.get('phase') == 'flash', 'turn': self.serial, 'codes': self.data.get('codes'),
              'result': self.data.get('result'), 'back': self.back(), 'restore': (self.data.get('restore') or {}).get('at'),
              'scanner': bool(oc.saved_address(oc.ADDRESS_PATH)), **self.show}

  def back(self):
    """What can be put back once the measuring firmware is on: 'kept', what this comma flashed last, 'verified', what there is for this
    car, or ''."""
    record = pedal_flash.read(pedal_flash.RECORD) or {}
    if record.get('car') == self.data.get('car') and any(value['name'] == record.get('kept') for value in pedal_flash.kept()):
      return 'kept'
    return 'verified' if self.data.get('verified') else ''

  def act(self, action, turn=None, kept=None):
    """'' or why not. turn: of the view that the button was in. kept: the name of the one to 'restore'."""
    with self.mutex:
      self.seen = time.monotonic()
      step = self.data.get('step')
      if turn is not None and turn != self.serial:
        return 'step'
      if pedal_flash.busy() or pedal_flash.request() or self.go.is_set() and not self.error:
        return 'running'
      consent, before = None, (self.data, self.error, self.show, self.serial)
      self.data = dict(self.data)
      if action in ('start', 'restore'):
        made = next((value for value in pedal_flash.kept() if value['name'] == kept), None)
        if action == 'restore' and not made:
          return 'backup'
        self.data = {'version': 1, 'step': STEPS[0], 'touched': pedal_flash.unfit(self.data, pedal_flash.read(pedal_flash.RECORD)),
                     'owner': self.data.get('car') or self.data.get('owner'), 'left': self.data.get('left', [])}
        if action == 'restore':
          self.data.update(step=RESTORE[0], restore={name: made[name] for name in ('name', 'at')}, of=made['car'],
                           **{name: made[name] for name in ('fit', 'stock', 'low_first')})
      elif (self.error or {}).get('code') == 'replug':   # a question has its own answer
        if action != 'yes':
          return 'step'
        self.data['step'] = 'check_rest'
      elif action == 'again' and step in STEPS and (step not in CONFIRM or self.error and self.error.get('again')):
        begin = RESTORE[0] if self.data.get('restore') and step == 'fitted' else AGAIN.get(step.split('_')[0], step)
        self.data['step'] = (self.error or {}).get('again') or begin
        if self.data['step'] not in RESTORE:   # it does not fit any more: measured once more it will
          self.data.pop('restore', None)
        if self.data['step'] == 'raw_rest' and self.same != 'raw':
          self.data['step'] = 'measure'
      elif action == 'clear' and step == 'codes' and self.error and self.error['code'] in ('codes_other', 'codes_back'):
        consent = set(self.data['codes'])
      elif step not in CONFIRM or action != ('write' if step == 'measure' or step == RESTORE[0] and self.data.get('restore') else 'next'):
        # what was on the pedal is gone after 'write', and the page said so next to that button
        return 'step'
      self.serial += 1
      self.error, self.show = None, {}
      if action == 'yes':   # the one that is on now, and for as long as it is not silent again
        self.heard, self.same = time.monotonic(), 'check'
      try:
        self.save()
      except OSError as error:   # after a restart it would go on with what was asked for before
        cloudlog.warning(f'pedal calibration: {action}: {error}')
        self.data, self.error, self.show, self.serial = before
        self.same = None if action == 'yes' else self.same
        return 'storage'
      self.consent = consent
      self.turn += 1
      if action in ('start', 'restore') or self.data['step'] != step and self.data['step'] in CONFIRM:   # its own button comes first
        self.go.clear()
        return ''
      self.go.set()
      if not (self.thread and self.thread.is_alive()):
        self.thread = threading.Thread(target=self.work, name='pedal-calibration', daemon=True)
        self.thread.start()
      return ''

  def stop(self, timeout=5.):
    with self.mutex:
      thread = self.thread
      self.seen = float('-inf')
      self.go.clear()
    if thread:
      thread.join(timeout)

  def save(self):
    self.data['boot'] = boot_id()
    pedal_flash.write(pedal_cal.SESSION, self.data, sync=True)

  # ***** the worker *****

  def work(self):
    try:
      while True:
        waiting = time.monotonic()
        if not self.go.is_set():
          self.sure = None
          if self.data['step'] not in STEPS:
            self.hang_up()
        while not self.go.wait(1.):
          if time.monotonic() - self.seen > IDLE_S:
            with self.mutex:
              if not self.go.is_set():
                self.same = None
                self.hang_up()   # before there can be another worker
                self.thread = None
                return
          if (self.link or self.lease) and time.monotonic() - waiting > DONGLE_S[not self.error]:
            self.hang_up()
          self.still()
          if self.link:
            self.lend()
            if time.monotonic() - self.checked > 8.:   # it falls asleep without a word
              self.checked = time.monotonic()
              try:
                with self.watching():
                  self.link.cmd('ATRV')
              except OSError:
                self.hang_up()
        with self.mutex:
          turn, step = self.turn, self.data['step']
          self.mine = turn
        try:
          cloudlog.info(f'pedal calibration: {step}')
          following = getattr(self, f'do_{step}')()
          with self.mutex:
            if turn != self.turn:
              continue
            was, self.data = self.data, {**self.data, 'step': following or STEPS[STEPS.index(step) + 1]}
            try:
              if following == 'done':
                self.data['touched'] = False
                back = self.data.get('restore')
                name = pedal_flash.compared(self.record, back['name'] if back else None, self.data)
                if not name:
                  raise self.over('replaced', RESTORE[0] if back else 'measure')
              self.save()
              if following == 'done':
                pedal_flash.prune(self.data['car'], name)
            except CalError:
              self.data = was
              raise
            except OSError as error:
              self.data = was
              raise CalError('storage', str(error)) from error
            self.show = {}
            self.serial += 1
            if self.data['step'] in CONFIRM or self.data['step'] not in STEPS:
              self.go.clear()
        except Gone:
          self.sure = None
          with self.mutex:
            if turn == self.turn:
              self.go.clear()
              self.serial += 1
              self.error = {'code': 'paused'}
        except Exception as error:
          code = getattr(error, 'code', 'scanner' if isinstance(error, OSError) else 'unexpected')
          cloudlog.warning(f'pedal calibration: {step}: {code} {error}')
          self.sure = None
          if code in ('pedal_absent', 'pedal_loose', 'off'):
            self.same = None
          if code == 'scanner':
            self.hang_up()
          with self.mutex:
            if turn == self.turn:
              self.go.clear()
              self.serial += 1
              self.error = {'code': code, 'detail': str(error)[:200], **({'again': error.again} if getattr(error, 'again', None) else {})}
              self.show = {}
    finally:
      with self.mutex:
        if self.thread is threading.current_thread():
          self.go.clear()   # the next button begins another one
          self.thread = None
          self.hang_up()

  checked = 0.
  mine = 0
  record = None   # of the flash that is compared

  def alive(self):
    if self.turn != self.mine or time.monotonic() - self.seen > IDLE_S:
      raise Gone

  def lend(self):
    """obd_control lets go of the dongle while this file is fresh."""
    part = f'{oc.LENT_PATH}.{threading.get_ident()}'   # watching() does it too
    try:
      with open(part, 'w') as f:
        f.write(repr(time.monotonic()))
      os.replace(part, oc.LENT_PATH)
    except OSError:
      pass

  def hang_up(self):
    if self.link:
      self.link.close()
    if self.lease:
      self.lease.close()
    self.link = self.lease = None
    try:
      os.unlink(oc.LENT_PATH)
    except OSError:
      pass

  def scanner(self):
    """Connected, whoever had the dongle before."""
    if not oc.saved_address(oc.ADDRESS_PATH):
      raise CalError('no_scanner')
    with self.watching():
      return self.connected()

  def connected(self):
    end = time.monotonic() + CONNECT_S
    while True:
      self.alive()
      self.lend()
      try:
        if self.link is None:
          self.lease = self.lease or oc.dongle_lock(oc.ADDRESS_PATH, exclusive=True)
          self.link = self.open_link()
        self.link.cmd('ATRV')
        self.checked = time.monotonic()
        return self.link
      except Exception as error:   # BlockingIOError too: obd_control still hands its lamps back
        lease, self.lease = self.lease, None
        if self.link:
          self.link.close()
        self.link = None
        if lease:
          lease.close()
        if not isinstance(error, OSError):
          raise
        if time.monotonic() > end:
          raise CalError('scanner', str(error)) from error
        time.sleep(0.7)

  def look(self, frames):
    """Takes in what the car sent. Returns the pedal's newest input counts [(time, first, second)]."""
    session, pairs = self.data, {}   # a button may put another one in its place meanwhile
    for when, address, data, bus in frames:
      if address == pedal_flash.SENSOR:
        pairs.setdefault(bus, []).append((when, *struct.unpack('>HH', data[:4])))
      else:
        self.buses.setdefault(bus, {})[address] = (when, data)
    if self.bus is None and pairs:   # the pedal of the car that says most, and from then on only that one
      self.bus = max(pairs, key=lambda bus: len(self.buses.get(bus, {})))
    pairs = pairs.get(self.bus, [])
    for when in (*(pair[0] for pair in pairs), time.monotonic()):
      if when - self.heard > GAP_S:
        self.same = None
      if pairs and when <= pairs[-1][0]:
        self.gap = max(self.gap, when - self.heard)
        self.holes += when - self.heard > THIN_S
        self.heard = when
    for pair in pairs:
      depth = max(pair[1:])
      self.deepest, self.peak, self.depth = max(self.deepest, min(depth, self.depth)), max(self.peak, depth), depth
    if self.near is not None and session.get('step', '').startswith('check'):
      self.follow(session, pairs)
    if pairs:
      self.pedal_at, self.pair = pairs[-1][0], pairs[-1][1:]
    return pairs

  def follow(self, session, pairs):
    """Notes in self.fault where the finished pedal was not whole, in any frame since it was compared with the stock one."""
    rest = max(session.get('check', {}).get('rest', {}).get('x', (0.,)))
    # Below what it should be as well: a foot may have been on it when it was measured. Then release() says so.
    per_count, zero, *_ = session['fit']['out']['high']
    floor = min((1 - pedal_cal.SUNK) * rest, (1 - pedal_cal.SUNK / 2) * (session['stock']['rest']['high'] - zero) / per_count)
    if rest and self.least:   # of while it was measured
      self.sunk, self.least = self.least if max(self.least) < floor else None, None
    for pair in pairs:
      self.row = self.row + 1 if self.near and pair[0] - self.near[-1][0] <= NEXT_S else 1
      self.near.append(pair)
      depth = max(pair[1:])
      if not rest:
        self.least = min(self.least or pair[1:], pair[1:], key=max)
      elif depth < floor:
        self.sunk = pair[1:]
      rose = self.sunk and depth > (1 - pedal_cal.SUNK / 2) * rest
      near = [seen[1:] for seen in self.near]
      if not self.fault and (rose or pedal_cal.broke(session['stock'], session['fit'], near, self.row)):
        self.fault = [self.sunk, pair[1:]] if rose else near

  def whole(self):
    if self.fault and self.data['step'].startswith('check'):
      raise self.over('pedal_loose' if max(self.fault[-1]) <= DEAD else 'unsteady', 'check_rest', f'{self.fault}')

  def still(self):
    """Which pedal it is, see self.same. Somebody has to look all the time, or nobody knows."""
    if self.same:
      self.look(self.eyes.frames(READ_S).result())
    return self.same

  @contextmanager
  def watching(self):
    """Does that while the dongle keeps this thread waiting, and keeps obd_control away from it."""
    over = threading.Event()

    def watch():
      while not over.is_set():
        self.lend()
        if not self.still():
          over.wait(1.)

    thread = threading.Thread(target=watch, name='pedal-watch', daemon=True)
    thread.start()
    try:
      yield
    finally:
      over.set()
      thread.join()

  def meanwhile(self, ask):
    """What ask() returns, and all frames until then. The dongle may take longer than they wait for somebody to take them."""
    over = threading.Event()

    def take():
      frames = self.eyes.frames(READ_S).result()
      while not over.is_set():
        frames += self.eyes.frames(READ_S / 5).result()
      return frames

    with ThreadPoolExecutor(1, 'pedal-take') as pool:
      frames = pool.submit(take)
      try:
        answer = ask()
      finally:
        over.set()
      return answer, frames.result()

  def fresh(self):
    """In P, engine off, and the pedal on the accelerator, from what comes only now."""
    start = time.monotonic()
    self.look(self.eyes.frames(FRESH_S).result())   # some waited there: they count for whole(), but not here
    self.buses = {bus: {address: said for address, said in found.items() if said[0] >= start} for bus, found in self.buses.items()}
    code = pedal_flash.blocked(self.car, time.monotonic())
    if code:
      raise CalError(code)
    self.same_car()
    self.whole()
    if self.pedal_at < start or min(self.pair) <= DEAD:
      raise CalError('pedal_absent')

  def same_car(self):
    mark = pedal_cal.car_mark(self.car)
    if mark and mark != self.data.get('car'):
      raise CalError('car')

  def in_park(self):
    now = time.monotonic()
    code = pedal_flash.blocked(self.car, now)
    if code != 'off':
      self.car_at = now
    if code and (code != 'off' or now - self.car_at > LOST_S):
      raise CalError(code)

  car_at = 0.

  def ignition(self, pedal_there):
    """In P, engine off, the same car, and the pedal on the accelerator or out of the way."""
    self.show = {'phase': 'car'}
    self.buses, self.pedal_at, code = {}, 0., 'off'
    end = time.monotonic() + IGNITION_S
    while time.monotonic() < end:
      self.alive()
      self.bus = None   # until every bus has said what it knows
      self.look(self.eyes.frames(READ_S).result())
      code = pedal_flash.blocked(self.car, time.monotonic()) or ('' if pedal_cal.car_mark(self.car) else 'vin')
      if code in ('drive', 'engine') or not code and (self.pedal_at or not pedal_there):
        break
    if code:
      raise CalError(code)
    self.car_at = time.monotonic()
    mark = pedal_cal.car_mark(self.car)
    if self.data.get('of', mark) != mark:
      raise CalError('car')
    if 'car' not in self.data:
      self.take_over(mark)
    if self.data['car'] != mark:
      raise CalError('car')
    self.data['verified'] = pedal_flash.image_for(self.car)[1] is not None
    record = pedal_flash.read(pedal_flash.RECORD) or {}
    broken = pedal_there and not self.pedal_at and record.get('state') == 'unfinished' and record.get('car') == mark
    if pedal_there and not self.pedal_at and not broken:   # after a flash that broke off it is silent, and can be flashed
      raise CalError('pedal_absent')
    if pedal_there and not broken and min(self.pair) <= DEAD:   # on the harness box alone it says next to nothing
      raise CalError('pedal_loose')
    end = time.monotonic() + ABSENT_S
    while not pedal_there and time.monotonic() < end:
      if any(max(pair[1:]) > DEAD for pair in self.look(self.eyes.frames(READ_S).result())):
        raise CalError('pedal_there')
    self.show = {'phase': 'scanner'}
    link = self.scanner()
    end = time.monotonic() + 8.
    with self.watching():
      while (tracks := link.tracks()) is None:
        self.alive()
        if time.monotonic() > end:
          raise CalError('ecm')
        time.sleep(0.3)
      volts = link.volts()
    if tracks[0] < NOTHING and not broken:
      raise CalError('no_accelerator')
    if volts is not None and volts < MIN_VOLTS:
      raise CalError('battery', f'{volts:.1f} V')
    self.sure = pedal_there

  def certain(self, pedal_there):
    """Before anything is measured, written or cleared: nobody knows what happened while nothing ran."""
    if self.sure is not pedal_there:
      self.ignition(pedal_there)

  def take_over(self, car):
    """From now on it is about this car. Others with a pedal that is not for driving are not forgotten."""
    data, record = dict(self.data), pedal_flash.read(pedal_flash.RECORD) or {}
    owner, left = data.pop('owner', None), set(data.get('left', ()))
    if data.get('touched') and owner not in (None, car):
      left.add(owner)
      data['touched'] = False
    if record.get('car') not in (None, car) and pedal_flash.unfit({}, record):
      left.add(record['car'])
    data['touched'] = pedal_flash.unfit({**data, 'car': car, 'left': left}, record)
    with self.mutex:
      self.data = {**data, 'car': car, 'left': sorted(left - {car})}

  def do_power(self):
    self.ignition(True)
    self.data['low_first'] = pedal_cal.vin(self.car).startswith(pedal_cal.LOW_FIRST)
    self.data['before'] = self.reading() if self.pedal_at else None

  def reading(self):
    """With the foot off, as the driver is told. Whatever it is."""
    return self.hold(0, 255, STEADY, phase='release')

  def compare(self, code, stock, through):
    """A comma pedal in between that only lost its cable reads like itself, and a well fitted one that is out like the stock one: only
    the driver knows, and is asked once."""
    if through and not self.data.get('asked') and all(abs(through[name] - stock[name]) <= SAME for name in ('high', 'low')):
      self.data['asked'] = True
      raise CalError(code, f"{stock['high']:.1f} and {through['high']:.1f}")

  def do_off(self):
    """Some commas go off with the car: then the page tells the rest by itself, and __init__ goes on after it."""
    self.show = {'phase': 'off'}
    end = time.monotonic() + OFF_S
    while (on := self.is_on()) is not False:
      self.alive()
      if time.monotonic() > end:
        raise CalError('unknown' if on is None else 'still_on')
      time.sleep(0.2)

  do_off_pedal = do_off

  def do_unplug(self):
    pass

  def do_direct(self):
    pass

  def do_power_stock(self):
    self.ignition(False)
    self.data.pop('asked', None)
    self.data['off_foot'] = self.reading()['high']   # the hands were at the plugs and the start button until now

  def do_refit(self):
    pass

  def do_power_pedal(self):
    self.ignition(True)
    if self.data.get('restore'):
      return 'fitted'
    if self.pedal_at:   # before it is changed
      self.compare('same_back', self.data['stock']['rest'], self.reading())

  def hold(self, low, high, steady, done=0., share=1., phase='hold', counts=None):
    """Waits until the pedal stands still between low and high. Returns what the engine computer and the pedal read meanwhile.
    counts: of the pedal's own at rest, on the whole way and at least now, where nobody knows yet what it makes of them."""
    link = self.scanner()
    window, pairs, near = deque(), deque(maxlen=4000), deque(maxlen=pedal_cal.NEAR)
    answered = self.car_at = heard = time.monotonic()
    calm = last = None   # calm: since when the first sensor stands still, its least and its most, and how many
    recent, holes, thin = deque(maxlen=2), self.holes, 0.   # thin: when the pedal last said too little
    stock = self.data['step'].startswith('stock')
    while True:
      self.alive()
      self.lend()
      before = time.monotonic()
      (tracks, now), frames = self.meanwhile(lambda: (link.tracks(), time.monotonic()))
      new = self.look(frames)
      self.whole()
      pairs.extend(new)
      for pair in new:   # only on the way: a foot that rests somewhere adds nothing, nor does the low output, which spikes
        near.append(pair[1:])
        seen = pedal_cal.settled(near)
        if len(near) == pedal_cal.NEAR and (not self.pairs or abs(max(seen) - max(self.pairs[-1])) >= 4):
          self.pairs.append(seen)
      self.in_park()
      self.same_car()
      if stock and any(max(pair[1:]) > DEAD for pair in new):
        raise CalError('pedal_there')
      if tracks is None:
        if now - answered > SILENT_S:
          raise CalError('ecm')
        continue
      answered = self.checked = now
      if tracks[0] >= NOTHING:
        heard = now
      elif now - heard > SILENT_S:
        raise CalError('no_accelerator')
      recent.append(tracks)
      if self.relation:   # the second sensor belongs to the first one's reading or, asked for alone, between that and the next one
        slope, zero = self.relation
        ends = [recent[0][0], recent[-1][0]]
        both = getattr(link, 'both', True)
        if both:
          skew = SKEW * (ends[1] - ends[0])
          ends = [ends[1] - skew, ends[1] + skew]
        low_seen, span = recent[-1 if both else 0][1], sorted(slope * value + zero for value in ends)
        self.jump = max(self.jump, span[0] - low_seen, low_seen - span[1])
      last = tracks[0]
      short = last < low or counts and max(self.pair) < counts[2]
      if calm and max(calm[2], last) - min(calm[1], last) <= steady:
        calm = (calm[0], min(calm[1], last), max(calm[2], last), calm[3] + 1)
      else:
        calm = (now, last, last, 1)
      bottom = self.bottom if self.bottom is not None else tracks[0]
      if now - calm[0] > STUCK * HOLD_S and calm[3] > 2 * MIN_SAMPLES:
        if low <= calm[1] and calm[2] <= high and not short:
          raise CalError('lost', 'frames are missing') if now - thin <= HOLD_S else CalError('curve', 'the second sensor does not stand still')
        if short and bottom + (0.2 if counts else 0.4) * self.travel < calm[1]:
          raise CalError('travel', f'{max(self.pair)} of {counts[2]:.0f} counts' if counts else f'{calm[1]} of {low:.0f}')
        if phase == 'release' and calm[2] > high:
          raise CalError('rest', f'{last} instead of {high:.0f}')
      window.append(((before + now) / 2, *tracks))
      if self.holes != holes and self.speaks():
        holes, thin = self.holes, now
        window.clear()
      if short or last > high:
        window.clear()
      while window and max(max(value[index] for value in window) - min(value[index] for value in window) for index in (1, 2)) > steady:
        window.popleft()
      while len(window) > MIN_SAMPLES and window[-1][0] - window[1][0] >= HOLD_S:
        window.popleft()
      still = window[-1][0] - window[0][0] if window else 0.
      hint = 'lighter' if last > high else 'deeper' if short and last > bottom + 15 else 'again' if self.again and phase == 'hold' else None
      way = (max(self.pair) - counts[0]) / counts[1] if counts else (last - bottom) / self.travel
      self.show = {'phase': phase, 'press': round(min(100., max(0., 100 * way))), 'count': self.count,
                   'progress': round(done + share * min(1., still / HOLD_S), 2), 'hint': hint}
      if still >= HOLD_S and len(window) >= MIN_SAMPLES:
        start, stop = window[0][0], window[-1][0]
        value = {name: sum(item[index] for item in window) / len(window) for index, name in ((1, 'high'), (2, 'low'))}
        inside = [pair for pair in pairs if start <= pair[0] <= stop]
        if inside:
          value['x'] = [sum(pair[index] for pair in inside) / len(inside) for index in (1, 2)]
        if not self.speaks() or inside and max(inside[0][0] - start, stop - inside[-1][0]) <= THIN_S:
          return value
        thin = now

  def speaks(self):
    """The comma pedal is on in this step, and every frame of it counts."""
    return self.data['step'].startswith(('raw', 'check'))

  near = fault = sunk = least = None   # of what the finished pedal says: its newest frames, see follow()
  row = 0
  holes, gap = 0, 0.          # times it said nothing for too long, and the longest
  relation, jump = None, 0.   # of the two sensors, and how far they were off it
  bottom, travel = None, TRAVEL
  pairs = deque(maxlen=PAIRS)
  # Of its counts, whoever took them in, and whatever the averages became: the highest that two in a row reached in all presses of
  # full(), the highest of one press, which may be a spike, and the last.
  deepest = peak = depth = 0
  again = False          # another press, since nobody saw enough of one

  def rest(self, limits):
    self.bottom, self.pairs = None, deque(maxlen=PAIRS)
    self.count = 0
    return self.hold(*limits, STEADY)

  def release(self, rest, done):
    """The foot is off again, and the pedal back where it was."""
    value = self.hold(0, rest['high'] + 15, STEADY, done, 0., 'release')
    if abs(value['high'] - rest['high']) > REST_SAME:
      raise CalError('rest', f"{rest['high']:.1f} and then {value['high']:.1f}")

  def full(self, rest, travel, counts=None):
    """Presses to the floor until the two deepest agree. travel: how far that should be, or with counts at least is: see hold()."""
    floor = 0.9 if counts else FLOOR[self.data['step'].split('_')[0]]
    self.bottom, self.travel, self.count = rest['high'], travel, 0
    found, averages, missed, self.deepest, self.gap, self.again, before = [], [], 0, 0, 0., False, self.holes
    top = self.data['fit']['top'] if self.data['step'] == 'check_full' else 4096
    while True:
      done, holes, self.peak = 0.5 * min(1, len(found)), self.holes, 0
      value = self.hold(rest['high'] + floor * travel, 255, STEADY, done, 0.5, counts=counts)
      averages += [max(value['x'])] if 'x' in value else []
      self.count = len(found) + 1
      self.release(rest, min(1., 0.5 * self.count))
      silent, self.again = self.holes != holes and self.speaks(), False
      if silent or self.deepest <= top < self.peak:   # it may have been pressed deeper than anybody saw, or saw for certain: once more
        self.count, missed, self.again = len(found), missed + 1, True
        if missed > MISSED:
          raise CalError('lost' if silent else 'full', f'{self.gap:.2f} s without a frame, {self.peak} once')
        continue
      found.append(value)
      found.sort(key=lambda value: -value['high'])
      if len(found) > 1 and found[0]['high'] - found[1]['high'] <= FULL_SAME:
        more = {'most': max([self.deepest, *averages]), 'missed': missed, 'gap': round(self.gap, 3), 'holes': self.holes - before} if self.deepest else {}
        return {**found[0], **more}
      if len(found) > 5:
        raise CalError('full')

  count = 0

  def half(self, rest, full):
    self.count = 0
    self.bottom, self.travel = rest['high'], full['high'] - rest['high']
    value = self.hold(rest['high'] + 0.3 * self.travel, rest['high'] + 0.7 * self.travel, STEADY_HALF)
    self.release(rest, 1.)   # also after the last press, before the car is driven
    return value

  def keep(self, group, name, value):
    self.data.setdefault(group, {})[name] = value

  def do_stock_rest(self):
    self.certain(False)
    self.data.pop('new', None)
    value = self.rest((NOTHING, 130.))
    if not pedal_cal.inside(value['high'], pedal_cal.REST):
      raise CalError('rest_high', f"{value['high']:.1f}")   # a foot, or the pedal still in between
    if self.data.get('off_foot', 255.) < value['high'] - OFF_FOOT:
      raise CalError('rest', f"{self.data['off_foot']:.1f} and then {value['high']:.1f}")
    self.compare('same', value, self.data.get('before'))
    self.keep('stock', 'rest', value)

  def do_stock_full(self):
    self.certain(False)
    self.keep('stock', 'full', self.full(self.data['stock']['rest'], TRAVEL))

  def do_stock_half(self):
    self.certain(False)
    stock = self.data['stock']
    self.keep('stock', 'half', self.half(stock['rest'], stock['full']))
    pedal_cal.check_stock(stock)

  def flash(self, key):
    self.show = {'phase': 'flash', 'percent': None}
    # From now on, whatever becomes of the flasher's own note
    before, touched = pedal_flash.read(pedal_flash.RECORD), self.data.get('touched')
    self.data['touched'], self.same = True, None
    try:
      self.save()
    except OSError as error:
      self.data['touched'] = touched
      raise CalError('storage', str(error)) from error
    try:
      try:
        asked = pedal_flash.ask(key)
      except OSError as error:
        raise CalError('storage', str(error)) from error
      if not asked:
        raise CalError('running')
      while (status := pedal.job() or {}).get('state') == 'running':
        self.lend()
        self.seen = max(self.seen, time.monotonic() - IDLE_S / 2)   # not left halfway
        self.show = {'phase': 'flash', 'stage': status.get('stage'), 'percent': status.get('percent') if status.get('stage') == 'write' else None}
        time.sleep(0.2)
      if status.get('state') != 'done':
        raise CalError(status.get('code') or 'unexpected', status.get('detail') or '')
    except Exception:
      if pedal_flash.read(pedal_flash.RECORD) == before:   # it notes there what it is about to erase
        self.data['touched'] = touched
        with suppress(OSError):   # the first reason is the one to say, and the next button saves it too
          self.save()
      raise
    self.show = {'phase': 'back'}
    # From where the flasher heard it last, or not at all if it was off since its new firmware began. Until the C++ pandad is back
    # nobody hears it. That took 0.7 s when a pedal was flashed on a comma 4.
    self.heard, self.same = status.get('heard') or 0., 'raw' if key == pedal_cal.MEASURE else 'check'
    start, self.pedal_at, self.buses, self.bus = status['updated'], 0., {}, None
    while not (self.pedal_at and not pedal_flash.blocked(self.car, time.monotonic()) and pedal_cal.car_mark(self.car)):
      self.lend()
      self.look([frame for frame in self.eyes.frames(READ_S).result() if frame[0] >= start])
      if time.monotonic() > start + BACK_S:
        raise CalError('pedal_absent')
    self.same_car()
    self.scanner()
    self.sure = True

  def do_measure(self):
    self.certain(True)
    self.flash(pedal_cal.MEASURE)

  def passed(self):
    """Before the comma pedal is measured: any other firmware, or another pedal, would give other numbers and not say so."""
    self.certain(True)
    if self.still() != 'raw':
      raise self.over('lost', 'measure')

  def do_raw_rest(self):
    self.passed()
    self.data['raw'] = {}
    self.keep('raw', 'rest', self.rest((0, 110)))

  def do_raw_full(self):
    self.passed()
    stock, rest = self.data['stock'], self.data['raw']['rest']
    if 'x' not in rest:
      raise CalError('pedal_absent')
    # What comes in at rest tells what has to come in on the whole way. What that puts out is seen only once it is pressed.
    top = max(rest['x'])
    way = top / stock['rest']['high'] * (stock['full']['high'] - stock['rest']['high'])
    self.keep('raw', 'full', self.full(rest, pedal_cal.GAIN[0] * way, (top, way, top + FLOOR['raw'] * way)))
    self.keep('raw', 'pairs', list(self.pairs))

  def do_raw_half(self):
    self.passed()
    raw = self.data['raw']
    self.keep('raw', 'half', self.half(raw['rest'], raw['full']))
    try:
      if any('x' not in raw[name] for name in ('rest', 'half', 'full')):
        raise CalError('pedal_absent')
      made = self.data['fit'] = pedal_cal.fit(self.data['stock'], raw, not self.data.get('low_first'))
      if not made['known']:   # only these presses say what it is: once more, and the driver has a look at the plugs and the mat
        before, self.data['new'] = self.data.get('new', 0.), made['input']
        if abs(before / made['input'] - 1) > AGREE:
          raise CalError('new_pedal', f"{made['input']:.0f} counts per volt, {before:.0f} before")
    except CalError as error:
      error.again = 'measure' if error.code == 'output' else 'raw_rest'   # 'output': the measuring firmware is not on this one
      raise

  @staticmethod
  def over(code, again, detail=''):
    """An error whose button goes back to another step."""
    error = CalError(code, detail)
    error.again = again
    return error

  def do_fitted(self):
    """Right after the press it was made from. After any break nobody knows whether that pedal is still the one: see AGAIN. One that is
    put back is compared with the stock pedal before the car is driven, and that shows it."""
    if self.data.get('restore'):
      self.certain(True)
      self.original()
    elif self.sure is not True or self.still() != 'raw':
      raise self.over('lost', 'measure')
    self.flash(pedal_cal.FITTED)

  def original(self):
    """What is put back comes from where it was kept: the session's copy lay around since."""
    if back := self.data.get('restore'):
      made = next((value for value in pedal_flash.kept() if value['name'] == back['name']), None)
      if not made:
        raise CalError('backup')
      if made['car'] != self.data['car']:
        raise CalError('car')
      self.data.update({name: made[name] for name in ('fit', 'stock', 'low_first')})

  def compared(self):
    """The one that is called done is the one that was pressed."""
    if self.still() != 'check':
      raise CalError('replug')

  def do_check_rest(self):
    self.certain(True)
    self.record = pedal_flash.read(pedal_flash.RECORD) or {}
    if [self.record.get(name) for name in ('image', 'state', 'car')] != [pedal_cal.FITTED, 'done', self.data['car']]:
      raise self.over('replaced', RESTORE[0] if self.data.get('restore') else 'measure')   # by the verified one
    self.compared()   # what is on a pedal nobody can read, so only the driver knows which one it is
    self.original()
    if 'out' not in self.data['fit']:   # begun before that was noted
      made = pedal_cal.fit(self.data['stock'], self.data['raw'], not self.data.get('low_first'))
      if made['tables'] != self.data['fit']['tables']:
        raise self.over('lost', 'measure')
      self.data['fit'] = made
    self.data['check'], self.near = {}, deque(maxlen=pedal_cal.NEAR)
    self.fault = self.sunk = self.least = None
    self.relation, self.jump = pedal_cal.check_stock(self.data['stock']), 0.
    self.keep('check', 'rest', self.rest((0, 110)))

  def do_check_full(self):
    self.certain(True)
    self.compared()
    stock = self.data['stock']
    self.keep('check', 'full', self.full(self.data['check']['rest'], stock['full']['high'] - stock['rest']['high']))

  def do_check_half(self):
    self.certain(True)
    self.compared()
    check = self.data['check']
    self.keep('check', 'half', self.half(check['rest'], check['full']))
    if any('x' not in check[name] for name in ('rest', 'half', 'full')):
      raise CalError('pedal_absent')
    off = pedal_cal.judge(self.data['stock'], check, self.data['fit'])
    first, second = check['full']['x']
    if (first < second) != bool(self.data.get('low_first')):   # as openpilot reads it
      off['order'] = round(first - second)
    if self.jump > JUMP:
      off['jump'] = round(self.jump, 1)
    try:
      if abs(aside := pedal_cal.aside(self.data['stock'], check, self.data['fit'], self.pairs)) > pedal_cal.ASIDE:
        off['aside'] = round(aside, 1)
    except CalError as error:   # too fast to see it
      if not off:
        raise self.over(error.code, 'check_rest', str(error)) from error
    self.relation, holes = None, self.holes
    if off:
      raise self.over('mismatch', 'check_rest' if set(off) <= {'jump', 'half_high', 'half_low'} else 'measure', json.dumps(off))   # the foot, or the pedal
    link = self.scanner()
    with self.watching():
      codes = self.data['codes'] = link.codes()
    if set(codes) & PEDAL_CODES:   # the presses brought them
      raise self.over('codes_back', 'codes', ' '.join(codes))
    self.fresh()
    self.compared()
    rest = check['rest']['x']
    last = self.settle(rest)
    silent = time.monotonic() - self.heard
    if self.holes != holes or silent > THIN_S:   # shorter than it takes to change it, but its cable may be loose
      raise self.over('lost', 'check_rest', f'{max(self.gap, silent):.2f} s without a frame')
    if last:
      raise self.over('rest', 'check_rest', f'{last} instead of {rest}')
    self.data['result'] = {'gain': self.data['fit']['gain'], 'stock': self.data['stock'], 'check': check}
    return 'done'

  def settle(self, rest):
    """Until it has been at rest for a while, up to its newest frame. Else returns what it gave last that
    was not, and the middle of the frames there, which goes on for longer."""
    near, calm, off = deque(maxlen=pedal_cal.NEAR), None, None
    end = time.monotonic() + pedal_flash.REST_S + pedal_flash.REST_HOLD_S
    while calm is None or self.pedal_at - calm < pedal_flash.REST_HOLD_S:
      if time.monotonic() > end:
        return off or self.pair
      self.alive()
      new = self.look(self.eyes.frames(READ_S).result())
      self.whole()
      for when, *pair in new:
        near.append(pair)
        if not pedal_flash.resting(near, rest):
          calm, off = None, (pair, pedal_cal.settled(near))
        elif calm is None:
          calm = when
      self.in_park()
      self.same_car()

  def do_codes(self):
    """Unplugging and flashing left codes of the accelerator, and their warning light: they go. The others would go with them, so
    then the driver decides."""
    self.certain(True)
    self.show = {'phase': 'codes'}
    link = self.scanner()
    with self.watching():
      codes, consent = link.codes(), self.consent or set()
    self.consent = None
    clear = bool(set(codes) & PEDAL_CODES) and set(codes) <= PEDAL_CODES | consent
    if clear:
      self.fresh()
      with self.watching():
        if not link.clear():
          raise CalError('codes_clear')
        time.sleep(SETTLE_S)   # a fault that is still there comes back at once
        codes = link.codes()
    self.data['codes'] = codes
    if set(codes) & PEDAL_CODES:
      raise CalError('codes_back' if clear else 'codes_other', ' '.join(codes))


CALIBRATION = web.AppKey('pedal_calibration', Calibration)


async def get_status(request):
  tailnet = validate_request(request, jetson=True)
  state = request.app[STATE_KEY]
  return response({'ok': True, 'csrf': state.jetson_csrf if tailnet else state.csrf, **request.app[CALIBRATION].view()})


async def action(request):
  tailnet = validate_request(request, mutate=True, jetson=True)
  state = request.app[STATE_KEY]
  if not hmac.compare_digest(request.headers.get('X-HL-CSRF', ''), state.jetson_csrf if tailnet else state.csrf):
    raise web.HTTPForbidden(text='Refresh this page before continuing.')
  if request.content_type != 'application/json' or (request.content_length or 0) > 1024:
    raise web.HTTPBadRequest(text='Expected a small JSON request.')
  try:
    body = json.loads(await request.content.read(1025))
    restore = isinstance(body, dict) and body.get('action') == 'restore'
    if set(body) != {'action', 'turn', *(('kept',) if restore else ())} or type(body['turn']) is not int:
      raise ValueError
    if not (restore and isinstance(body['kept'], str) or body['action'] in ('start', 'next', 'write', 'again', 'clear', 'yes')):
      raise ValueError
  except (ValueError, TypeError):
    raise web.HTTPBadRequest(text='Invalid operation.') from None
  code = request.app[CALIBRATION].act(body['action'], body['turn'], body.get('kept'))
  return response({'ok': False, 'code': code, 'error': code}, 409) if code else response({'ok': True})


def register(app):
  app[CALIBRATION] = Calibration(pedal.EYES)
  app.router.add_get('/api/pedal/calibration', get_status)
  app.router.add_post('/api/pedal/calibration', action)
