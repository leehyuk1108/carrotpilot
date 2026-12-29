"""Normal-priority I/O scheduling by latency class.

All registrations precede start(). A producer publishes a complete tuple by
reference. Consumers never wait, perform a retry, or run a missed I/O job.
"""
from collections import deque
import os
from pathlib import Path
import sys
import threading
import time


class ControlIO:
  def __init__(self, clock=time.monotonic, *, split=False):
    # Only native Kick needs its lease renewal isolated from slow storage.
    self._background = ControlIO(clock) if split else None
    self.clock = clock
    self.jobs = []
    self.errors = 0
    self.last_report = -float("inf")
    self.stop = threading.Event()
    self.thread = None

  @property
  def background(self):
    return self._background or self

  def every(self, callback, interval=0.):
    assert self.thread is None
    self.jobs.append([callback, interval, 0.])

  def watch(self, read, interval=0., *, changes=()):
    sample = Sample(self.clock, read, changes)
    self.every(sample.refresh, interval)
    return sample

  def writer(self, write):
    # Only for replaceable state, never for button edges or ordered operations.
    pending = deque(maxlen=1)

    def flush():
      if pending:
        write(pending.popleft())

    self.every(flush)
    return pending.append

  def service(self):
    for job in self.jobs:
      now = self.clock()
      if now < job[2]:
        continue
      job[2] = now + job[1]
      error = None
      try:
        job[0]()
      except Exception as exc:
        # A broken endpoint must not stop lease renewal or the other readers.
        self.errors += 1
        error = type(exc).__name__
      elapsed = self.clock() - now
      if self.thread is not None and (error or elapsed >= .01) and now - self.last_report >= 5.:
        self.last_report = now
        try:
          from openpilot.common.swaglog import cloudlog
          callback = job[0]
          if isinstance(getattr(callback, '__self__', None), Sample):
            callback = callback.__self__.read
          cloudlog.event('controlIO', job=callback.__qualname__, duration_ms=round(elapsed * 1000, 2),
                         error=error, errors=self.errors)
        except Exception:
          pass

  def start(self, period=.01, *, name='control-io'):
    assert self.thread is None
    if self._background is not None:
      self._background.start(period, name='settings-io')
    self.thread = threading.Thread(target=self._run, args=(period,), name=name, daemon=True)
    self.thread.start()

  def _run(self, period):
    if hasattr(os, 'sched_setscheduler'):
      try:
        os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
      except OSError:
        pass  # at the priority of the loop, as the settings threads were before: better than not at all
    while not self.stop.is_set():
      start = self.clock()
      self.service()
      self.stop.wait(max(.001, period - (self.clock() - start)))

  def close(self):
    self.stop.set()
    if self._background is not None:
      self._background.close()
    if self.thread is not None:
      self.thread.join(timeout=.1)


class Sample:
  def __init__(self, clock, read, changes):
    from openpilot.common.command_revision import CommandRevision
    self.clock, self.read = clock, read
    self.revision = CommandRevision(*changes) if changes else None
    self.latest = None

  def refresh(self):
    started = self.clock()
    try:
      revision = self.revision.current() if self.revision else 0
      if revision is not None:
        self.latest = (started, self.read(), revision)
    except Exception:
      self.latest = None
      raise

  def current(self, item):
    return self.revision is None or item[2] == self.revision.current()

  def snapshot(self, max_age):
    item = self.latest
    # Include time spent reading. Never extend a producer's own TTL here.
    if item is not None and 0 <= self.clock() - item[0] <= max_age and self.current(item):
      return item
    return None

  def get(self, max_age, default=None):
    item = self.snapshot(max_age)
    return item[1] if item is not None else default


class Tuning:
  """Settings a loop reads, taken off it: the I/O thread reads the files, the loop has their values. raw: the keys read with a plain get().

  A value never outlives its file. The directory of the settings is watched, and from the moment one of these is written until the
  thread has read them again the loop reads them itself, as it did without this; so it does once the thread has stood still for
  max_age. Where there is no watch (not on a comma) they are up to interval old, and those of live always read from the file."""
  RECHECK_S = 1.   # read them again that often in any case
  MAX_AGE_S = 5.

  def __init__(self, io, params, *, ints=(), floats=(), bools=(), raw=(), live=(), live_floats=(), interval=.1):
    self.source = params
    self.fields = [(kind, key) for kind, keys in (('get_int', ints), ('get_float', floats), ('get_bool', bools), ('get', raw))
                   for key in keys]
    paths = ()
    if sys.platform == 'linux' and hasattr(params, 'get_param_path'):
      self.fields += [('get_bool', key) for key in live] + [('get_float', key) for key in live_floats]
      paths = tuple(Path(params.get_param_path(key)) for _, key in self.fields)
    self.sample = Sample(io.clock, self._read, paths)
    self.max_age = self.MAX_AGE_S if paths else interval + self.RECHECK_S
    self.sample.refresh()
    if self.fields:
      io.background.every(self._refresh_changed if paths else self.sample.refresh, min(interval, .05) if paths else interval)

  def _read(self):
    values = {}
    for kind, key in self.fields:
      try:
        values[kind, key] = getattr(self.source, kind)(key)
      except Exception:
        pass  # (a key the native registry does not know yet) read through below, so its reader gets the error as without this
    return values

  def _refresh_changed(self):
    if self.sample.snapshot(self.RECHECK_S) is None:
      self.sample.refresh()

  def __getattr__(self, name):
    # Writes, readback and non-tuning keys retain the original Params contract.
    return getattr(self.source, name)

  def _value(self, kind, key):
    item = self.sample.snapshot(self.max_age)
    return item[1].get((kind, key)) if item is not None else None

  def _get(self, kind, key):
    value = self._value(kind, key)
    return value if value is not None else getattr(self.source, kind)(key)

  def get(self, key, *args, **kwargs):
    value = self._value('get', key)
    # Never written, waiting for a write, or not one of ours: as Params does it.
    if value is None or args or kwargs.get('block'):
      return self.source.get(key, *args, **kwargs)
    return value

  def get_int(self, key):
    return self._get('get_int', key)

  def get_float(self, key):
    return self._get('get_float', key)

  def get_bool(self, key):
    return self._get('get_bool', key)
