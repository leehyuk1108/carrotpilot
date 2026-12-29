"""Keep USB enumeration and cached-model filesystem checks off the model thread."""
import os
import threading


class DeviceStatus:
  def __init__(self, factory, present, compiled):
    self.factory = factory
    self.present = present
    self.compiled = compiled
    self.writer = None
    self.pending = threading.Event()
    self.lock = threading.Lock()
    self.looking = False   # for the model
    self.count = self.errors = 0
    self.worker = threading.Thread(name="model-status", target=self._run, daemon=True)
    try:
      self.worker.start()
    except RuntimeError:
      pass

  def request(self):
    if not self.worker.is_alive():
      self._check()   # no thread: here, as without this
      return
    # Not back from the last look for the model: what is plugged in does not wait for that.
    if self.looking and self.lock.acquire(False):
      try:
        self._plugged()
      except Exception:
        self.errors += 1
      finally:
        self.lock.release()
    self.pending.set()

  def _plugged(self):
    if self.writer is None:
      self.writer = self.factory()
    plugged = self.present()
    self.writer.put_bool_nonblocking("UsbGpuPresent", plugged)
    if plugged:
      self.writer.put_bool_nonblocking("UsbGpuHardwareSeen", True)

  def _check(self):
    try:
      with self.lock:   # looked and told by one at a time, the last look last
        self._plugged()
      self.looking = True
      self.writer.put_bool_nonblocking("UsbGpuCompiled", self.compiled() is not None)
      self.count += 1
    except Exception:
      self.errors += 1
    finally:
      self.looking = False

  def _run(self):
    # A thread created by modeld can inherit its FIFO priority and CPU mask.
    try:
      if hasattr(os, 'sched_setscheduler'):
        os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    except OSError:
      return
    while True:
      self.pending.wait()
      self.pending.clear()
      self._check()
