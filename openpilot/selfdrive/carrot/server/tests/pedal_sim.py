"""A car with a comma pedal for the calibration: the accelerator, both plugs, the engine computer behind a dongle and the pedal's
firmware, whose tables come out of the very image that would be flashed."""
from concurrent.futures import ThreadPoolExecutor
import random
import struct
import threading
import time

from openpilot.selfdrive.pandad import pedal_cal, pedal_flash

LSB = 5 / 255
MILLIVOLT = 1.61e-3      # per DAC count


class Car:
  """high_first: how the plug is wired. gain: how much of the sensors' volts the pedal's inputs see."""
  def __init__(self, vin=b'LAZA0000J0000000', high_first=False, gain=0.65, hz=100., foot_s=1., cable=False):
    self.vin, self.high_first, self.gain, self.hz, self.foot_s = vin, high_first, gain, hz, foot_s
    self.power, self.engine, self.gear, self.plugged = True, False, 1, True
    self.cable = cable       # the pedal is left on the harness box when it comes off the accelerator
    self.silent = False      # a flash broke off: no app runs
    self.loose = False       # nothing on the car's plug
    self.zero = -12.         # counts of the high sensor's input at 0 V
    self.volts_at = lambda way: (1.0 + 3.3 * way, 0.51 + 1.65 * way)      # of the accelerator, high and low
    self.shift = 0.01, -0.012       # volts its two outputs are off
    self.out = 1.                   # of MILLIVOLT per count
    self.foot, self.target, self.rested = 0., 0., 0.
    self.jump = 0.03                # of the way between two frames at most, however busy this computer is
    self.tables = [[min(4095, 80 * knot) for knot in range(pedal_cal.KNOTS)]] * 2     # what came with it
    self.swap = False
    self.cleared = 0
    self.codes, self.fault, self.volts, self.dongle = [], [], 12.4, True
    self.flashed, self.flash_error = [], None
    self.pool = ThreadPoolExecutor(1)
    self.at = time.monotonic()

  # ***** the accelerator *****

  def move(self):
    now = time.monotonic()
    step, self.at = min(self.jump, (now - self.at) / self.foot_s), now
    self.foot += max(-step, min(step, self.target - self.foot))

  def sensors(self):
    return self.volts_at(max(self.rested, self.foot))

  def adc(self):
    high, low = self.sensors()
    high, low = high * self.gain / MILLIVOLT + self.zero, low * self.gain / MILLIVOLT * (1 - 0.06 * max(0., self.foot) ** 2) - 6
    high, low = high + random.gauss(0, 0.6), low + random.gauss(0, 0.6)
    return (high, low) if self.high_first else (low, high)

  def pedal(self):
    """What it puts out for its ADC10 and ADC11."""
    found = []
    for table, value in zip(self.tables, self.adc(), strict=True):
      value = min(4095, max(0, round(value)))
      a, b = table[value >> 5], table[(value >> 5) + 1]
      found.append(a + ((b - a) * (value & 31) + 16 >> 5))
    return found

  def ecm(self):
    if self.loose:
      high = low = 0.
    elif self.plugged and self.silent:
      high = low = 0.
    elif self.plugged:
      out = self.pedal()
      high, low = (out[0], out[1]) if self.high_first else (out[1], out[0])
      high, low = (value * self.out * MILLIVOLT + shift for value, shift in zip((high, low), self.shift, strict=True))
    else:
      high, low = self.sensors()
    return tuple(min(255, max(0, int(value / LSB + random.gauss(0, 0.2) + 0.5))) for value in (high, low))

  # ***** CAN *****

  def frames(self, seconds):
    return self.pool.submit(self._frames, seconds)

  def _frames(self, seconds):
    found, end = [], time.monotonic() + seconds
    while time.monotonic() < end:
      time.sleep(1 / self.hz)
      self.move()
      if not self.power or pedal_flash.busy():
        continue
      now = time.monotonic()
      found += [(now, 0x1f5, bytes([0, 0, 0, self.gear, 0, 0, 0, 0]), 0),
                (now, 0x0c9, bytes([0]) + struct.pack('>H', 2800 if self.engine else 0) + bytes(5), 0),
                (now, 0x514, self.vin[:8], 0), (now, 0x4e1, self.vin[8:], 0)]
      if self.plugged and self.silent:
        pass
      elif self.plugged:
        first, second = self.pedal()[::-1 if self.swap else 1]
        found.append((now, 0x201, struct.pack('>HH', first, second) + b'\0\0', 0))
      elif self.cable:
        found.append((now, 0x201, struct.pack('>HH', 25, 57) + b'\0\0', 0))
    return found

  # ***** the dongle *****

  def connect(self):
    if not self.dongle:
      raise OSError('no dongle')
    return Dongle(self)

  # ***** flashing *****

  def ask(self, key):
    code = pedal_flash.load(key)
    pedal_flash.report('waiting', image=key)
    threading.Thread(target=self.write, args=(key, code), daemon=True).start()
    return True

  def write(self, key, code):
    time.sleep(0.02 * self.foot_s)
    if self.flash_error == 'refused':
      pedal_flash.report('error', state='error', code=self.flash_error)
      return
    pedal_flash.write(pedal_flash.RECORD, {'image': key, 'state': 'unfinished', 'car': pedal_cal.session().get('car')})
    for percent in range(0, 101, 20):
      pedal_flash.report('write', image=key, percent=percent)
      time.sleep(0.25 * self.foot_s)
    if self.flash_error:
      pedal_flash.report('error', state='error', code=self.flash_error)
      return
    app = code[:-128]
    values = struct.unpack(f'<{2 * pedal_cal.KNOTS}H', app[pedal_cal.TABLES:-8])
    self.tables = [values[:pedal_cal.KNOTS], values[pedal_cal.KNOTS:]]
    self.swap = app[0x414:0x416] == bytes.fromhex(pedal_cal.SWAP[0][2])
    self.codes = sorted({*self.codes, 'P2122', 'P2127'})
    self.flashed.append(key)
    self.silent = False
    pedal_flash.write(pedal_flash.RECORD, {'image': key, 'state': 'done', 'car': pedal_cal.session().get('car')})
    pedal_flash.report('done', state='done', image=key, heard=time.monotonic())


class Dongle:
  def __init__(self, car): self.car = car
  def close(self): pass
  def volts(self): return self.car.volts

  def cmd(self, text, wait=0.):
    if not self.car.dongle:
      raise OSError('gone')
    return ['12.4V']

  def tracks(self):
    self.cmd('')
    time.sleep(0.03 * self.car.foot_s)
    return self.car.ecm() if self.car.power else None

  def codes(self): return [*self.car.codes, *self.car.fault]

  def clear(self):
    self.car.codes = []
    self.car.cleared += 1
    return True


def drive(car, view):
  """The driver does what the page says."""
  step, phase = view['step'], view.get('phase')
  if step.endswith('_full'):
    car.target = 1. if phase == 'hold' else 0.
  elif step.endswith('_half'):
    car.target = 0.5 if phase == 'hold' else 0.
  else:
    car.target = 0.
  car.power = step not in ('off', 'unplug', 'direct', 'off_pedal', 'refit')
  if step in ('direct', 'power_stock'):
    car.plugged = False
  if step in ('power', 'refit', 'power_pedal'):
    car.plugged = True
