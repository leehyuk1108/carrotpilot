import threading
import time
from types import SimpleNamespace as NS

from openpilot.selfdrive.modeld.device_status import DeviceStatus


def test_poll_is_off_frame_thread_coalesces_and_recovers():
  started, release = threading.Event(), threading.Event()
  calls, writes = [], []

  class Writer:
    def put_bool_nonblocking(self, key, value):
      writes.append((key, value))

  def probe():
    calls.append(threading.current_thread())
    if len(calls) == 1:
      started.set()
      release.wait(3)
      raise OSError("temporary disconnect")
    return True

  status = DeviceStatus(Writer, probe, lambda: 'ready')
  status.request()
  try:
    assert started.wait(2)
    for _ in range(20):
      status.request()
    assert calls == [status.worker] and not writes
  finally:
    release.set()
  deadline = time.monotonic() + 3
  while not status.count and time.monotonic() < deadline:
    time.sleep(.01)
  assert status.count == status.errors == 1
  assert calls == [status.worker] * 2
  assert writes == [('UsbGpuPresent', True), ('UsbGpuHardwareSeen', True), ('UsbGpuCompiled', True)]


def test_what_is_plugged_in_is_told_before_the_model_is_looked_for():
  writes = []

  def compiled():
    assert writes == [('UsbGpuPresent', False)]
    raise OSError("the disk does not answer")

  status = DeviceStatus(lambda: NS(put_bool_nonblocking=lambda *a: writes.append(a)), lambda: False, compiled)
  status.request()
  deadline = time.monotonic() + 3
  while not status.errors and time.monotonic() < deadline:
    time.sleep(.01)
  assert writes == [('UsbGpuPresent', False)] and status.errors == 1


def test_without_a_thread_it_looks_itself(monkeypatch):
  def no_thread(self):
    raise RuntimeError("can't start new thread")
  monkeypatch.setattr(threading.Thread, 'start', no_thread)
  writes = []
  DeviceStatus(lambda: NS(put_bool_nonblocking=lambda *a: writes.append(a)), lambda: False, lambda: None).request()
  assert writes == [('UsbGpuPresent', False), ('UsbGpuCompiled', False)]


def test_an_unplugged_gpu_is_told_while_the_look_for_the_model_hangs():
  looking, release, writes, plugged = threading.Event(), threading.Event(), [], [True]

  def compiled():
    looking.set()
    release.wait(3)
  status = DeviceStatus(lambda: NS(put_bool_nonblocking=lambda *a: writes.append(a)), lambda: plugged[0], compiled)
  status.request()
  try:
    assert looking.wait(2)
    plugged[0] = False
    status.request()
    assert writes[-1] == ('UsbGpuPresent', False)
  finally:
    release.set()


def test_the_last_look_is_told_last():
  """The loop looks itself, and the thread comes back meanwhile."""
  looking, release, seen, back = (threading.Event() for _ in range(4))
  writes, plugged = [], [True]

  def present():
    value = plugged[0]
    if threading.current_thread() is threading.main_thread():
      plugged[0] = False   # unplugged right after this look
      release.set()
      back.wait(.2)        # time for the thread to overtake
    elif not value:
      seen.set()
    return value

  def compiled():
    looking.set()
    release.wait(3)
  status = DeviceStatus(lambda: NS(put_bool_nonblocking=lambda *a: writes.append(a)), present, compiled)
  status.request()
  assert looking.wait(2)
  status.request()
  assert seen.wait(2)
  deadline = time.monotonic() + 3
  while status.count < 2 and time.monotonic() < deadline:
    time.sleep(.01)
  assert [value for key, value in writes if key == 'UsbGpuPresent'] == [True, True, False]
