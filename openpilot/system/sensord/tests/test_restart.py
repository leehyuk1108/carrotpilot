"""An IMU that comes up silent is set up again. The real sensor drivers and interrupt loop run against a fake LSM6DS3TR-C."""
import importlib
import os
import sys
import threading
import time
import types

import pytest

from openpilot.common.gpio import gpioevent_data

CTRL1_XL, CTRL2_G, CTRL3_C, INT1_CTRL = 0x10, 0x11, 0x12, 0x0D
SW_RESET, BOOT = 0x01, 0x80


@pytest.fixture
def sensord(monkeypatch):
  try:
    import msgq.ipc_pyx  # noqa: F401
  except ImportError:  # a PC without the native build: only the sockets are missing, and the tests replace those
    messaging = types.ModuleType("openpilot.cereal.messaging")
    monkeypatch.setitem(sys.modules, "openpilot.cereal.messaging", messaging)
    monkeypatch.setattr(importlib.import_module("openpilot.cereal"), "messaging", messaging, raising=False)
    monkeypatch.delitem(sys.modules, "openpilot.system.sensord.sensord", raising=False)
  return importlib.import_module("openpilot.system.sensord.sensord")


class FakeChip:
  """Enough of the chip for the drivers: registers, one data ready bit per half, and halves that can be stuck."""

  def __init__(self, stuck=(), cured_by=BOOT, boots_needed=1):
    self.stuck, self.cured_by, self.boots_needed = set(stuck), cured_by, boots_needed
    self.boots = self.resets = 0
    self.writes: list[tuple[int, int]] = []
    self.fail_writes = False
    self.reg = bytearray(256)
    self._defaults()

  def _defaults(self):
    self.reg[:] = bytes(256)
    self.reg[0x0F], self.reg[CTRL3_C] = 0x6A, 0x04

  def write(self, addr, value):
    if self.fail_writes:
      raise OSError("i2c")
    self.writes.append((addr, value))
    if addr != CTRL3_C:
      self.reg[addr] = value
      return
    assert value & (SW_RESET | BOOT) != SW_RESET | BOOT, "never both at once"
    if value & SW_RESET:
      self.resets += 1
      self._defaults()
    elif value & BOOT:
      assert self.reg[CTRL2_G] == 0 and self.reg[CTRL1_XL] >> 4, "ST's order: gyro off, accelerometer on"
      self.boots += 1
    else:
      self.reg[addr] = value
    if value & self.cured_by and max(self.boots, self.resets) >= self.boots_needed:
      self.stuck.clear()

  def ready(self) -> int:
    accel = bool(self.reg[CTRL1_XL] >> 4) and "accel" not in self.stuck
    gyro = bool(self.reg[CTRL2_G] >> 4) and "gyro" not in self.stuck
    return accel | gyro << 1

  def read(self, addr, length):
    self.reg[0x1E] = self.ready()
    return bytes(self.reg[addr:addr + length])


class Rig:
  def __init__(self, sensord, chip, monkeypatch):
    self.chip, self.sent, self.log = chip, [], []
    rig = self

    class Bus:
      def __init__(self, bus): pass
      def close(self): pass
      def write_byte_data(self, addr, reg, value): chip.write(reg, value)
      def read_i2c_block_data(self, addr, reg, length): return list(chip.read(reg, length))

    class PubMaster:
      def __init__(self, services): pass
      def send(self, service, msg): rig.sent.append((time.monotonic(), service))

    monkeypatch.setattr("openpilot.system.sensord.sensors.i2c_sensor.SMBus", Bus)
    monkeypatch.setattr(sensord.messaging, "PubMaster", PubMaster, raising=False)
    monkeypatch.setattr(sensord.messaging, "new_message", lambda *a, **k: types.SimpleNamespace(), raising=False)
    monkeypatch.setattr(sensord, "sudo_write", lambda *a: None)
    monkeypatch.setattr(sensord, "cloudlog", types.SimpleNamespace(
      error=lambda m: self.log.append(m), warning=lambda m: self.log.append(m), exception=lambda m: self.log.append(m)))
    self.r, self.w = os.pipe()
    monkeypatch.setattr(sensord, "gpiochip_get_ro_value_fd", lambda *a: self.r)

    self.sensors = [(sensord.LSM6DS3_Accel(1), "accelerometer", True), (sensord.LSM6DS3_Gyro(1), "gyroscope", True),
                    (sensord.LSM6DS3_Temp(1), "temperatureSensor", False)]
    for sensor, _, _ in self.sensors:
      sensor.reset()
    for sensor, _, _ in self.sensors:
      sensor.init()
    chip.boots = chip.resets = 0
    chip.writes.clear()
    self.stop = threading.Event()
    self.threads = [threading.Thread(target=self._irq, daemon=True),
                    threading.Thread(target=sensord.interrupt_loop, args=(self.sensors, self.stop), daemon=True)]

  def _irq(self):
    while not self.stop.wait(0.01):  # an edge for whichever half has data and its interrupt on
      if self.chip.ready() & self.chip.reg[INT1_CTRL]:
        os.write(self.w, bytes(gpioevent_data(timestamp=time.time_ns(), id=2)))

  def run(self, seconds):
    for t in self.threads:
      t.start()
    time.sleep(seconds)
    self.close()

  def close(self):
    self.stop.set()
    for t in self.threads:
      t.join(2)
      assert not t.is_alive()
    os.close(self.r)
    os.close(self.w)

  def count(self, service, since=0.0):
    return sum(s == service and t >= since for t, s in self.sent)

  def logged(self, text):
    return [m for m in self.log if text in m]


@pytest.fixture
def rig(sensord, monkeypatch):
  monkeypatch.setattr(sensord, "SILENT_S", 0.4)
  return lambda chip: Rig(sensord, chip, monkeypatch)


def test_a_working_imu_is_left_alone(rig):
  r = rig(FakeChip())
  r.run(1.5)
  assert r.chip.writes == [] and not r.logged("restarting")
  assert r.count("accelerometer") > 50 and r.count("gyroscope") > 50


def test_an_accelerometer_silent_from_the_start_comes_back(rig):
  r = rig(FakeChip(stuck=["accel"]))
  assert r.chip.ready() == 2  # as in the drive: the gyro is fine
  r.run(2.5)
  assert (r.chip.boots, r.chip.stuck) == (1, set())
  assert r.count("accelerometer") > 50 and r.count("gyroscope") > 50
  assert len(r.logged("no accelerometer data")) == 1 and len(r.logged("IMU data is back after restart 1")) == 1
  # what the chip looked like goes to the log: INT1_CTRL first, WHO_AM_I third
  assert r.logged("registers from 0x0D: 03006a40")


def test_a_silent_gyro_and_a_dead_chip_come_back(rig):
  for stuck in (["gyro"], ["accel", "gyro"]):  # with both silent there is no interrupt at all
    r = rig(FakeChip(stuck=stuck))
    r.run(2.5)
    assert r.chip.boots == 1
    assert r.count("accelerometer") > 50 and r.count("gyroscope") > 50


def test_it_stops_in_the_middle_of_a_drive(rig):
  r = rig(FakeChip())
  threading.Timer(1.0, lambda: r.chip.stuck.add("accel")).start()
  end = time.monotonic() + 3.0
  r.run(3.0)
  assert r.chip.boots == 1 and r.count("accelerometer", end - 0.5) > 20


def test_it_keeps_trying_less_and_less_often(rig):
  r = rig(FakeChip(stuck=["accel"], boots_needed=2))
  r.run(3.2)  # tries at 0.4 s and, 0.8 s after the first one ended, again
  assert r.chip.boots == 2 and r.logged("IMU data is back after restart 2")


def test_a_failing_bus_does_not_end_the_loop(rig):
  r = rig(FakeChip(stuck=["accel"]))
  r.chip.fail_writes = True
  threading.Timer(1.0, lambda: setattr(r.chip, "fail_writes", False)).start()
  r.run(3.2)
  assert r.logged("Error in reboot") and r.logged("IMU data is back")


def test_watch_waits(sensord):
  w = sensord.SilenceWatch(["accelerometer", "gyroscope"], 0.0)
  now, tries = 0.0, []
  while now < 200:
    now += 0.01
    w.got("gyroscope", now)
    if w.silent(now):
      tries.append(round(now))
      w.restarted(now)
  assert tries == [2, 6, 14, 30, 60, 90, 120, 150, 180]
  # then the sensor works for a minute and the next outage is noticed as fast as the first
  assert not w.got("gyroscope", now) and w.got("accelerometer", now)
  for i in range(1, 7000):
    w.got("gyroscope", now + i / 100)
    w.got("accelerometer", now + i / 100)
    assert not w.silent(now + i / 100)
  end = now + 69.99
  assert not w.silent(end + 1.9) and w.silent(end + 2.1) == ["accelerometer", "gyroscope"]
