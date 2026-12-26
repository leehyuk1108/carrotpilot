"""Prepare the optional camera adapter without sharing modeld's tinygrad state."""
from concurrent.futures import Future, InvalidStateError
from contextlib import suppress
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time

PREPARE_TIMEOUT = 60
# The adapter takes 19-21 s to build, the same one on every drive. A driver who left earlier drove without the Jetson until
# the first stop (2026-12-26 19:22: ready 11 s after the car had moved, used 11 minutes later).
CACHE = Path('/data/jetlink-warp')
CACHE_MAX_BYTES = 64 << 20
TRYING = 'trying'
IN_PLACE = Path('/dev/shm/carrot-jetlink-warp-in-place')  # one that could not be moved to TRYING, until the next boot
MODELD = Path(__file__).resolve().parents[1]
SOURCES = ('jetlink/model.py', 'jetlink/warp.py', 'jetlink/prepare.py', 'compile_modeld.py', 'helpers.py')


def cache_key(width, height):
  """Everything the compiled adapter depends on: code, tinygrad, operating system, camera layout and model contract."""
  import tinygrad
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
  from openpilot.system.hardware import HARDWARE
  from openpilot.selfdrive.modeld.jetlink.link import SPEC
  digest = hashlib.sha256()
  digest.update(repr((1, sys.version, HARDWARE.get_device_type(), HARDWARE.get_os_version(), width, height,
                      tuple(get_nv12_info(width, height)), SPEC.sha256)).encode())
  root = Path(tinygrad.__file__).parent
  for path in [MODELD / name for name in SOURCES] + sorted(root.rglob('*.py')):
    data = path.read_bytes()
    digest.update(f'{path.name}:{len(data)}:'.encode())
    digest.update(data)
  return digest.hexdigest()


def read_prepared(key):
  """The adapter an earlier drive built and checked, or None."""
  path = CACHE / key
  try:
    if IN_PLACE.exists() and IN_PLACE.read_text() == key:
      return None  # used before, and nothing said that it worked
    if path.stat().st_size > CACHE_MAX_BYTES:
      return None
    data = path.read_bytes()
  except OSError:
    return None
  if len(data) <= 32 or hashlib.sha256(data[32:]).digest() != data[:32]:
    return None
  return data[32:]


def try_prepared(key):
  """modeld is about to use it: set aside until confirm_prepared(), one that breaks modeld is built anew by the next start."""
  try:
    os.replace(CACHE / key, CACHE / TRYING)
  except OSError:
    try:
      IN_PLACE.write_text(key)
    except OSError:
      pass


def confirm_prepared(key):
  """It has produced an image in modeld: keep it for the next drive."""
  try:
    IN_PLACE.unlink(missing_ok=True)
    os.replace(CACHE / TRYING, CACHE / key)
  except OSError:
    pass


def write_prepared(key, prepared):
  """True when it is there: the next drive will find it, unless its first use breaks modeld."""
  try:
    CACHE.mkdir(mode=0o700, exist_ok=True)
    temporary = CACHE / f'new-{os.getpid()}'
    with temporary.open('wb') as output:
      output.write(hashlib.sha256(prepared).digest() + prepared)
      output.flush()
      os.fsync(output.fileno())
    os.replace(temporary, CACHE / key)
  except OSError:
    return False  # The next drive builds it again.
  with suppress(OSError):
    IN_PLACE.unlink(missing_ok=True)
    for path in CACHE.iterdir():
      if path.name != key:
        path.unlink()
  return True


def leave_realtime():
  """A thread otherwise inherits modeld's realtime policy and core."""
  if hasattr(os, 'sched_setscheduler'):
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    os.sched_setaffinity(0, {0, 1, 2})


def background(target, *args):
  """For the disk, which modeld's own thread must not wait for."""
  def run():
    leave_realtime()
    target(*args)
  thread = threading.Thread(target=run, name='jetlink-warp-file', daemon=True)
  thread.start()
  return thread


class WarpPreparation:
  def __init__(self, width, height):
    self.future = Future()
    self.cancelled = threading.Event()
    self.kept = None  # the key it has in CACHE
    self.trial = None
    self.thread = threading.Thread(target=self._prepare, args=(width, height), name='jetlink-prepare', daemon=True)
    self.thread.start()

  def _prepare(self, width, height):
    try:
      leave_realtime()  # for the supervisor and the compiler
      started = time.monotonic()
      try:
        key = cache_key(width, height)
        prepared = read_prepared(key)
      except Exception:
        key = prepared = None  # Build it, as without a kept one.
      if prepared is not None:
        self.kept = key
        self.future.set_result((prepared, time.monotonic() - started))
        return
      with tempfile.TemporaryDirectory(prefix='jetlink-warp-', dir='/dev/shm' if sys.platform == 'linux' else None) as directory:
        target = Path(directory) / 'warp.pkl'
        env = dict(os.environ, PYTHONPATH=os.pathsep.join(str(Path(p or '.').resolve()) for p in sys.path))
        # This adapter always targets the local QCOM GPU, regardless of any
        # unrelated default-device discovery or optional external model backend.
        env.update(DEV='QCOM', WARP_DEV='QCOM')
        process = None
        try:
          with (Path(directory) / 'prepare.log').open('w+b') as output:
            process = subprocess.Popen([sys.executable, '-m', __name__, str(width), str(height), str(os.getpid()), str(target)],
                                       cwd=directory, env=env, stdout=output, stderr=subprocess.STDOUT)
            while process.poll() is None:
              if self.cancelled.wait(.05):
                raise InterruptedError('Jetlink adapter preparation cancelled')
              if time.monotonic() - started > PREPARE_TIMEOUT:
                raise TimeoutError('Jetlink adapter preparation timed out')
            if process.returncode:
              output.seek(0)
              raise RuntimeError('Jetlink adapter preparation failed: ' + output.read().decode(errors='replace')[-2000:])
            prepared = target.read_bytes()
            if key is not None and write_prepared(key, prepared):
              self.kept = key
            self.future.set_result((prepared, time.monotonic() - started))
        finally:
          if process is not None and process.poll() is None:
            process.kill()
            process.wait()
    except InvalidStateError:
      pass  # Disconnected after preparation finished, before delivery.
    except Exception as exc:
      try:
        self.future.set_exception(exc)
      except InvalidStateError:
        pass

  def set_aside(self):
    """Before the first use of the finished adapter: True once CACHE is ready for one that breaks modeld. The realtime
    thread asks again with the next frame instead of waiting for the disk."""
    if self.kept is None:
      return True
    if self.trial is None:
      self.trial = background(try_prepared, self.kept)
    return not self.trial.is_alive()

  def close(self):
    self.cancelled.set()
    self.future.cancel()


def main():
  import ctypes
  import signal
  width, height, parent = map(int, sys.argv[1:4])
  # A manager/modeld restart must not leave an orphan GPU compiler running.
  if ctypes.CDLL(None).prctl(1, signal.SIGKILL, 0, 0, 0) != 0 or os.getppid() != parent:
    raise RuntimeError('Jetlink preparation parent unavailable')
  os.nice(19)
  from openpilot.selfdrive.modeld.jetlink.model import Warp
  Warp(width, height).save_prepared(Path(sys.argv[4]), width, height)


if __name__ == '__main__':
  main()
