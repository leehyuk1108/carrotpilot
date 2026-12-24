#!/usr/bin/env python3
import os
import time
import ctypes
import select
import threading

import openpilot.cereal.messaging as messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.utils import sudo_write
from openpilot.common.realtime import config_realtime_process, Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.common.gpio import gpiochip_get_ro_value_fd, gpioevent_data

from openpilot.system.sensord.sensors.i2c_sensor import Sensor
from openpilot.system.sensord.sensors.lsm6ds3_accel import LSM6DS3_Accel
from openpilot.system.sensord.sensors.lsm6ds3_gyro import LSM6DS3_Gyro
from openpilot.system.sensord.sensors.lsm6ds3_temp import LSM6DS3_Temp

I2C_BUS_IMU = 1

SILENT_S = 2.0            # no sample for this long: set the IMU up again
SILENT_MAX_S = 30.0       # each restart that doesn't help doubles the wait, up to this
STEADY_S = 60.0           # this long without a restart: back to SILENT_S


class SilenceWatch:
  """Finds the interrupt sensors that sent nothing for a while and spaces out the restarts of the IMU.

  A comma 3X once came up with a silent accelerometer while the gyro of the same chip was fine. Nothing raised an error,
  so openpilot could not be used until the driver rebooted the device (2026-12-25)."""

  def __init__(self, services: list[str], now: float) -> None:
    self.last = dict.fromkeys(services, now)
    self.wait = SILENT_S
    self.restarts = 0
    self.restarted_at = now
    self.missing: set[str] = set()  # not heard since the last restart

  def got(self, service: str, now: float) -> bool:
    """Notes a sample. True when it is the one that completes the IMU after a restart."""
    self.last[service] = now
    if service not in self.missing:
      return False
    self.missing.remove(service)
    return not self.missing

  def silent(self, now: float) -> list[str]:
    if now - self.restarted_at > STEADY_S:
      self.wait = SILENT_S
    return [service for service, last in self.last.items() if now - last > self.wait]

  def restarted(self, now: float) -> None:
    self.restarts += 1
    self.restarted_at = now
    self.wait = min(self.wait * 2, SILENT_MAX_S)
    self.last = dict.fromkeys(self.last, now)
    self.missing = set(self.last)


def restart_sensors(sensors: list[tuple[Sensor, str, bool]]) -> None:
  # The accelerometer and the gyro are one chip: a reset stops both, so both are set up again.
  for step in ("reboot", "reset"):
    for sensor, service, _ in sensors:
      try:
        getattr(sensor, step)()
      except Exception:
        cloudlog.exception(f"Error in {step} of {service} sensor")
  for sensor, service, interrupt in sensors:
    if interrupt:
      sensor.start_ts = 0.  # drop the first samples again, see is_data_valid
      try:
        sensor.init()
      except Exception:
        cloudlog.exception(f"Error initializing {service} sensor")


def imu_registers(sensors: list[tuple[Sensor, str, bool]]) -> str:
  # INT1_CTRL (0x0D) to the accelerometer's output (0x2C), to see in a log what a silent chip looked like
  try:
    return sensors[0][0].read(0x0D, 32).hex()
  except Exception as e:
    return repr(e)


def interrupt_loop(sensors: list[tuple[Sensor, str, bool]], event) -> None:
  pm = messaging.PubMaster([service for sensor, service, interrupt in sensors if interrupt])

  # NOTE: the gyro and accelerometer share an IRQ due to the comma three
  # routing only one GPIO from the LSM to the SOC, but comma 3X and four
  # have two. if we want better timestamps in the future, we can use both.

  # Requesting both edges as the data ready pulse from the lsm6ds sensor is
  # very short (75us) and is mostly detected as falling edge instead of rising.
  # So if it is detected as rising the following falling edge is skipped.
  fd = gpiochip_get_ro_value_fd("sensord", 0, 84)

  # Configure IRQ affinity
  irq_path = "/proc/irq/336/smp_affinity_list"
  if not os.path.exists(irq_path):
    irq_path = "/proc/irq/335/smp_affinity_list"
  if os.path.exists(irq_path):
    sudo_write('1\n', irq_path)

  offset = time.time_ns() - time.monotonic_ns()

  poller = select.poll()
  poller.register(fd, select.POLLIN | select.POLLPRI)
  watch = SilenceWatch([service for _, service, interrupt in sensors if interrupt], time.monotonic())
  while not event.is_set():
    silent = watch.silent(time.monotonic())
    if silent:
      cloudlog.error(f"no {', '.join(silent)} data for {watch.wait:.0f}s, restarting the IMU " +
                     f"(restart {watch.restarts + 1}), registers from 0x0D: {imu_registers(sensors)}")
      restart_sensors(sensors)
      watch.restarted(time.monotonic())

    events = poller.poll(100)
    if not events:
      cloudlog.error("poll timed out")
      continue
    if not (events[0][1] & (select.POLLIN | select.POLLPRI)):
      cloudlog.error("no poll events set")
      continue

    dat = os.read(fd, ctypes.sizeof(gpioevent_data)*16)
    evd = gpioevent_data.from_buffer_copy(dat)

    cur_offset = time.time_ns() - time.monotonic_ns()
    if abs(cur_offset - offset) > 10 * 1e6:  # ms
      cloudlog.warning(f"time jumped: {cur_offset} {offset}")
      offset = cur_offset
      continue

    ts = evd.timestamp - cur_offset
    for sensor, service, interrupt in sensors:
      if interrupt:
        try:
          evt = sensor.get_event(ts)
          if watch.got(service, time.monotonic()):
            cloudlog.warning(f"IMU data is back after restart {watch.restarts}")
          if not sensor.is_data_valid():
            continue
          msg = messaging.new_message(service, valid=True)
          setattr(msg, service, evt)
          pm.send(service, msg)
        except Sensor.DataNotReady:
          pass
        except Exception:
          cloudlog.exception(f"Error processing {service}")


def polling_loop(sensor: Sensor, service: str, event: threading.Event) -> None:
  pm = messaging.PubMaster([service])
  rk = Ratekeeper(SERVICE_LIST[service].frequency, print_delay_threshold=None)
  while not event.is_set():
    try:
      evt = sensor.get_event()
      if not sensor.is_data_valid():
        continue
      msg = messaging.new_message(service, valid=True)
      setattr(msg, service, evt)
      pm.send(service, msg)
    except Exception:
      cloudlog.exception(f"Error in {service} polling loop")
    rk.keep_time()

def main() -> None:
  config_realtime_process([1, ], 1)

  sensors_cfg = [
    (LSM6DS3_Accel(I2C_BUS_IMU), "accelerometer", True),
    (LSM6DS3_Gyro(I2C_BUS_IMU), "gyroscope", True),
    (LSM6DS3_Temp(I2C_BUS_IMU), "temperatureSensor", False),
  ]

  # Reset sensors
  for sensor, _, _ in sensors_cfg:
    try:
      sensor.reset()
    except Exception:
      cloudlog.exception(f"Error initializing {sensor} sensor")

  # Initialize sensors
  exit_event = threading.Event()
  threads = [
    threading.Thread(target=interrupt_loop, args=(sensors_cfg, exit_event), daemon=True)
  ]
  for sensor, service, interrupt in sensors_cfg:
    try:
      sensor.init()
      if not interrupt:
        # Start polling thread for sensors without interrupts
        threads.append(threading.Thread(
          target=polling_loop,
          args=(sensor, service, exit_event),
          daemon=True
        ))
    except Exception:
      cloudlog.exception(f"Error initializing {service} sensor")

  try:
    for t in threads:
      t.start()
    while any(t.is_alive() for t in threads):
      time.sleep(1)
  except KeyboardInterrupt:
    pass
  finally:
    exit_event.set()
    for t in threads:
      if t.is_alive():
        t.join()

    for sensor, _, _ in sensors_cfg:
      try:
        sensor.shutdown()
      except Exception:
        cloudlog.exception("Error shutting down sensor")

if __name__ == "__main__":
  main()
