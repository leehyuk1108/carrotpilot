import importlib
import multiprocessing
import multiprocessing.forkserver
import os
import signal
import threading
import time
import subprocess
import sys
import traceback
from collections.abc import Callable, ValuesView
from abc import ABC, abstractmethod
from multiprocessing import Process, get_context

import psutil
from setproctitle import setproctitle

from openpilot.cereal import car, log
import openpilot.cereal.messaging as messaging
import openpilot.system.sentry as sentry
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.manager.process_crash import enable_fault_handler, flush_crash_reports, report_process_exit


def launcher(proc: str, name: str) -> None:
  enable_fault_handler()
  try:
    # import the process
    mod = importlib.import_module(proc)

    # rename the process
    setproctitle(proc)

    # create new context since we forked
    messaging.reset_context()

    # add daemon name tag to logs
    cloudlog.bind(daemon=name)
    sentry.set_tag("daemon", name)

    # exec the process
    mod.main()
  except KeyboardInterrupt:
    cloudlog.warning(f"child {proc} got SIGINT")
  except Exception:
    # Print before Sentry/Params/network handling, which can itself wait or fail.
    traceback.print_exc()
    # can't install the crash handler because sys.excepthook doesn't play nice
    # with threads, so catch it here.
    sentry.capture_exception()
    raise


def nativelauncher(pargs: list[str], cwd: str, name: str) -> None:
  os.environ['MANAGER_DAEMON'] = name

  # exec the process
  os.chdir(cwd)
  os.execvp(pargs[0], pargs)


# spawn=True daemons are forked from the forkserver once it has answered (start_forkserver, wait_forkserver). Before
# that, and for good once it has failed or is gone, they start as fresh interpreters ('spawn'), as before it existed.
FORKSERVER_READY_TIMEOUT_S = 30.0
FORKSERVER_START_TIMEOUT_S = 2.0   # a forkserver that has answered once forks and answers in milliseconds
_forkserver_ready = False
_forkserver_probe: threading.Thread | None = None
_forkserver_answered = threading.Event()


def _noop() -> None:
  pass


def _forkserver_pid() -> int | None:
  return getattr(getattr(multiprocessing.forkserver, '_forkserver', None), '_forkserver_pid', None)


PROCFS = os.path.isdir('/proc/self')


def process_identity(pid: int | None) -> tuple[int, float] | None:
  """(pid, start time) while pid runs; None once it has exited. Tells a process from a later one reusing its pid.
  The start time counts from boot: a wall-clock start time moves when the comma sets its clock, which it does after
  these daemons have started (timesyncd), and psutil's create_time follows it."""
  if not pid:
    return None
  if PROCFS:
    try:
      with open(f'/proc/{pid}/stat') as f:
        fields = f.read().rsplit(')', 1)[1].split()
      return None if fields[0] in ('Z', 'X') else (pid, float(fields[19]))   # state, starttime (clock ticks)
    except (OSError, IndexError, ValueError):
      return None
  try:
    proc = psutil.Process(pid)
    return None if proc.status() == psutil.STATUS_ZOMBIE else (pid, proc.create_time())
  except psutil.Error:
    return None


def start_forkserver(preload: list[str]) -> None:
  """Start the forkserver and, in a thread, a first child: that child starts only once the preload has finished."""
  global _forkserver_probe
  try:
    multiprocessing.set_forkserver_preload(preload)
    probe = get_context('forkserver').Process(target=_noop, name='forkserver_probe')
  except Exception:
    cloudlog.exception("forkserver setup failed")
    return

  def run() -> None:
    try:
      probe.start()
      _forkserver_answered.set()
    except Exception:
      cloudlog.exception("forkserver failed its first start")

  _forkserver_probe = threading.Thread(target=run, name='forkserver_probe', daemon=True)
  _forkserver_probe.start()


def wait_forkserver(timeout: float = FORKSERVER_READY_TIMEOUT_S) -> bool:
  """Bounded wait for the first child. A forkserver that does not answer is killed rather than left to block a start."""
  global _forkserver_ready
  if _forkserver_probe is None:
    return False
  _forkserver_probe.join(timeout)
  if _forkserver_answered.is_set():
    _forkserver_ready = True
    return True
  cloudlog.error(f"forkserver did not answer in {timeout:.0f} s, spawn=True daemons spawn instead")
  _kill_forkserver()
  _forkserver_probe.join(2)   # the waiting start now fails with EOFError
  return False


def _kill_forkserver() -> None:
  global _forkserver_ready
  _forkserver_ready = False
  pid = _forkserver_pid()
  if pid:
    try:
      os.kill(pid, signal.SIGKILL)
    except OSError:
      pass


def _start_bounded(proc: Process, timeout: float) -> None:
  """proc.start() waits for the forkserver to send the child's pid, with no limit. Bound it: a forkserver that does not
  answer is killed, which ends the wait with EOFError, and the caller spawns instead."""
  errors: list[BaseException] = []

  def run() -> None:
    try:
      proc.start()
    except BaseException as e:
      errors.append(e)

  thread = threading.Thread(target=run, name='forkserver_start', daemon=True)
  thread.start()
  thread.join(timeout)
  if thread.is_alive():
    _kill_forkserver()
    thread.join(2)
    raise TimeoutError(f"forkserver did not answer in {timeout} s")
  if errors:
    raise errors[0]


def forkserver_usable() -> bool:
  global _forkserver_ready
  if _forkserver_ready and process_identity(_forkserver_pid()) is None:
    cloudlog.error("forkserver is gone, spawn=True daemons spawn from now on")
    _forkserver_ready = False
  return _forkserver_ready


def start_spawned(name: str, target: Callable, args: tuple) -> tuple[Process, tuple[int, float] | None]:
  """Start a spawn=True daemon. Returns it and, when the forkserver forked it, its identity (PythonProcess.stop)."""
  global _forkserver_ready
  if forkserver_usable():
    proc = get_context('forkserver').Process(name=name, target=target, args=args)
    try:
      _start_bounded(proc, FORKSERVER_START_TIMEOUT_S)
      return proc, process_identity(proc.pid)
    except Exception:
      # e.g. EOFError when the forkserver died before answering: a start must not take the manager down or wait on it
      cloudlog.exception(f"forkserver could not start {name}, spawning it instead")
      _forkserver_ready = False
  proc = get_context('spawn').Process(name=name, target=target, args=args)
  proc.start()
  return proc, None


# Forking the live manager once a drive is under way can leave it spinning in the kernel with no child: managerState
# stops, cruise drops 5 s later and cannot be engaged again until a reboot. Seen with xiaoge_data and carrot_man
# (docs/xiaoge_onroad_startup.md, docs/kona_manager_restart_20261014.md), the RC 2 switch, carrot_cluster (2026-12-16)
# and qcomgpsd, which died when its modem dropped off USB (2026-12-22). The burst of forks that starts a drive has not
# done it. So ensure_running() lets the manager fork only in that burst: a process that starts later in the drive, or
# died in it, is executed directly instead (ExecProcess), unless its own spawn setting already avoids the fork.
ONROAD_FORK_WINDOW_S = 5.0
_onroad_since: float | None = None


def fork_window_over(started: bool) -> bool:
  """Whether a drive is under way and past its starting burst. Asked once per ensure_running()."""
  global _onroad_since
  if not started:
    _onroad_since = None
    return False
  if _onroad_since is None:
    _onroad_since = time.monotonic()
  return time.monotonic() - _onroad_since > ONROAD_FORK_WINDOW_S


class ExecProcess:
  """A program the manager executes without forking itself (Popen uses vfork), with the parts of multiprocessing.Process
  the manager uses. It is the manager's own child: unlike one from the forkserver, its exit code and its life do not
  depend on another process."""
  def __init__(self, name: str, args: list[str], cwd: str | None = None):
    self.name = name
    self._popen: subprocess.Popen | None = None
    try:
      # stdin and the signals (a Python parent ignores SIGPIPE) as a forked child has them. No preexec_fn: Popen would fork
      self._popen = subprocess.Popen(args, cwd=cwd, env={**os.environ, 'MANAGER_DAEMON': name}, stdin=subprocess.DEVNULL,
                                     restore_signals=False)
    except OSError:
      cloudlog.exception(f"could not execute {name}")   # e.g. no such file: reads as a child that exited at once

  @property
  def pid(self) -> int | None:
    return self._popen.pid if self._popen is not None else None

  @property
  def exitcode(self) -> int | None:
    return self._popen.poll() if self._popen is not None else 1

  def is_alive(self) -> bool:
    return self.exitcode is None

  def join(self, timeout: float | None = None) -> None:
    if self._popen is not None:
      try:
        self._popen.wait(timeout)
      except subprocess.TimeoutExpired:
        pass


def exec_launcher(proc: str, name: str) -> None:
  """launcher() in a fresh interpreter. A forked child has the manager's SIGTERM handler: exit through Python's cleanup."""
  signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(1))
  launcher(proc, name)


def exec_python(module: str, name: str) -> ExecProcess:
  return ExecProcess(name, [sys.executable, '-c', f"from {__name__} import exec_launcher; exec_launcher({module!r}, {name!r})"])


def join_process(process: Process | ExecProcess, timeout: float) -> None:
  # Process().join(timeout) will hang due to a python 3 bug: https://bugs.python.org/issue28382
  # We have to poll the exitcode instead
  t = time.monotonic()
  while time.monotonic() - t < timeout and process.exitcode is None:
    time.sleep(0.001)


class ManagerProcess(ABC):
  daemon = False
  sigkill = False
  should_run: Callable[[bool, Params, car.CarParams], bool]
  proc: Process | ExecProcess | None = None
  enabled = True
  name = ""
  shutting_down = False
  restart_if_crash = False
  avoid_fork = False   # set by ensure_running() before each start
  stop_deadline: float | None = None   # stop_soon(): when it is killed instead

  @abstractmethod
  def prepare(self) -> None:
    pass

  @abstractmethod
  def start(self) -> None:
    pass

  def restart(self) -> None:
    self.stop(sig=signal.SIGKILL)
    self.start()

  def stop(self, retry: bool = True, block: bool = True, sig: signal.Signals | None = None) -> int | None:
    if self.proc is None:
      return None

    if self.proc.exitcode is None:
      if not self.shutting_down:
        cloudlog.info(f"killing {self.name}")
        if sig is None:
          sig = signal.SIGKILL if self.sigkill else signal.SIGINT
        self.signal(sig)
        self.shutting_down = True

        if not block:
          return None

      join_process(self.proc, 5)

      # If process failed to die send SIGKILL
      if self.proc.exitcode is None and retry:
        cloudlog.info(f"killing {self.name} with SIGKILL")
        self.signal(signal.SIGKILL)
        self.proc.join()

    ret = self.proc.exitcode
    if ret not in (None, 0) and not self.shutting_down:
      report_process_exit(self.name, self.proc.pid, ret)
    cloudlog.info(f"{self.name} is dead with {ret}")

    if self.proc.exitcode is not None:
      self.shutting_down = False
      self.proc = None

    return ret

  def stop_soon(self) -> None:
    """stop() for a manager loop that has to keep its pace: asks once, kills after 5 s, and never waits in between.
    (A second stop(block=False) waits up to 5 s for the process to exit.)"""
    if self.proc is None:
      return
    if self.proc.exitcode is not None:
      self.stop()   # gone: nothing to wait for
    elif not self.shutting_down or self.stop_deadline is None:
      self.stop_deadline = time.monotonic() + 5
      if not self.shutting_down:
        self.stop(block=False)
    elif time.monotonic() > self.stop_deadline:
      self.signal(signal.SIGKILL)
    if self.proc is None:
      self.stop_deadline = None

  def signal(self, sig: int) -> None:
    if self.proc is None:
      return

    # Don't signal if already exited
    if self.proc.exitcode is not None and self.proc.pid is not None:
      return

    # Can't signal if we don't have a pid
    if self.proc.pid is None:
      return

    cloudlog.info(f"sending signal {sig} to {self.name}")
    try:
      os.kill(self.proc.pid, sig)
    except ProcessLookupError:
      pass   # a forkserver child is reaped there before its exit code arrives here; this must not end the manager

  def get_process_state_msg(self):
    state = log.ManagerState.ProcessState.new_message()
    state.name = self.name
    if self.proc:
      state.running = self.proc.is_alive()
      state.shouldBeRunning = self.proc is not None and not self.shutting_down
      state.pid = self.proc.pid or 0
      state.exitCode = self.proc.exitcode or 0
    return state


class NativeProcess(ManagerProcess):
  def __init__(self, name, cwd, cmdline, should_run, enabled=True, sigkill=False):
    self.name = name
    self.cwd = cwd
    self.cmdline = cmdline
    self.should_run = should_run
    self.enabled = enabled
    self.sigkill = sigkill
    self.launcher = nativelauncher

  def prepare(self) -> None:
    pass

  def start(self) -> None:
    # In case we only tried a non blocking stop we need to stop it before restarting
    if self.shutting_down:
      self.stop()

    if self.proc is not None:
      return

    cwd = os.path.join(BASEDIR, self.cwd)
    cloudlog.info(f"starting process {self.name}")
    if self.avoid_fork:
      self.proc = ExecProcess(self.name, self.cmdline, cwd)
    else:
      self.proc = Process(name=self.name, target=self.launcher, args=(self.cmdline, cwd, self.name))
      self.proc.start()
    self.shutting_down = False


class PythonProcess(ManagerProcess):
  def __init__(self, name, module, should_run, enabled=True, sigkill=False, restart_if_crash=False, spawn=False):
    self.name = name
    self.module = module
    self.should_run = should_run
    self.enabled = enabled
    self.sigkill = sigkill
    self.launcher = launcher
    # spawn: True/False, or a callable asked at each start that spawns when it returns True. A process that would fork is
    # executed instead (exec_python) once ensure_running() says a drive is under way (ONROAD_FORK_WINDOW_S).
    # A spawned daemon is forked from the forkserver instead when it is up: a separate, idle interpreter that never runs
    # the manager's loop and preloads these daemons' modules once, so they share them (forkserver_preload.py; ~160 MB on
    # the comma 4). Otherwise it is a fresh interpreter (start_spawned).
    self.spawn = spawn
    self.process_factory = Process
    self.restart_if_crash = restart_if_crash
    self.server_child: tuple[int, float] | None = None

  def prepare(self) -> None:
    if self.enabled:
      cloudlog.info(f"preimporting {self.module}")
      try:
        importlib.import_module(self.module)
      except Exception as e:
        print(f"failed to import {self.module}: {e}")

  def start(self) -> None:
    # In case we only tried a non blocking stop we need to stop it before restarting
    if self.shutting_down:
      self.stop()

    if self.proc is not None:
      return

    # TODO: this is just a workaround for this tinygrad check:
    # https://github.com/tinygrad/tinygrad/blob/ac9c96dae1656dc220ee4acc39cef4dd449aa850/tinygrad/device.py#L26
    name = self.name if "modeld" not in self.name else "MainProcess"

    cloudlog.info(f"starting python {self.module}")
    self.server_child = None
    if self.spawn is True or (callable(self.spawn) and self.spawn()):
      self.proc, self.server_child = start_spawned(name, self.launcher, (self.module, self.name))
    elif self.avoid_fork:
      self.proc = exec_python(self.module, self.name)
    else:
      self.proc = self.process_factory(name=name, target=self.launcher, args=(self.module, self.name))
      self.proc.start()
    self.shutting_down = False

  def stop(self, retry: bool = True, block: bool = True, sig: signal.Signals | None = None) -> int | None:
    child = self.server_child
    ret = super().stop(retry, block, sig)
    if self.proc is None:
      self.server_child = None
      if child is not None:
        self.kill_orphan(child)
    return ret

  def kill_orphan(self, child: tuple[int, float]) -> None:
    """A forkserver child reads as exited (255) once the forkserver is gone, also in the middle of a stop, even while it
    runs on, and is no longer signalled. Kill it, or the restart would run a second copy beside it, untracked (and e.g.
    fail to bind its port)."""
    if process_identity(child[0]) != child:
      return   # it really exited
    cloudlog.error(f"{self.name} outlived the forkserver, killing pid {child[0]}")
    try:
      os.kill(child[0], signal.SIGKILL)
    except OSError:
      return
    deadline = time.monotonic() + 1.0
    while process_identity(child[0]) == child and time.monotonic() < deadline:
      time.sleep(0.01)


class DaemonProcess(ManagerProcess):
  """Python process that has to stay running across manager restart.
  This is used for athena so you don't lose SSH access when restarting manager."""
  def __init__(self, name, module, param_name, enabled=True):
    self.name = name
    self.module = module
    self.param_name = param_name
    self.enabled = enabled
    self.params = None

  @staticmethod
  def should_run(started, params, CP):
    return True

  def prepare(self) -> None:
    pass

  def start(self) -> None:
    if self.params is None:
      self.params = Params()

    pid = self.params.get(self.param_name)
    if pid is not None:
      try:
        os.kill(int(pid), 0)
        with open(f'/proc/{pid}/cmdline') as f:
          if self.module in f.read():
            # daemon is running
            return
      except (OSError, FileNotFoundError):
        # process is dead
        pass

    cloudlog.info(f"starting daemon {self.name}")
    proc = subprocess.Popen(['python', '-m', self.module],
                               stdin=open('/dev/null'),
                               stdout=open('/dev/null', 'w'),
                               stderr=open('/dev/null', 'w'),
                               process_group=0)   # not preexec_fn, which makes Popen fork the manager (ONROAD_FORK_WINDOW_S)

    self.params.put(self.param_name, proc.pid)

  def stop(self, retry=True, block=True, sig=None) -> None:
    pass


def ensure_running(procs: ValuesView[ManagerProcess], started: bool, params=None, CP: car.CarParams=None,
                   not_run: list[str] | None=None, stop_soon: tuple[str, ...]=()) -> list[ManagerProcess]:
  """not_run: do not run these. stop_soon: nor these, stopped without ever waiting for one (ManagerProcess.stop_soon)."""
  flush_crash_reports()
  if not_run is None:
    not_run = []

  late = fork_window_over(started)
  running = []
  for p in procs:
    if p.name in stop_soon:
      p.stop_soon()
      continue
    p.avoid_fork = late
    if p.proc is not None and p.proc.exitcode is not None:
      p.avoid_fork = started   # what died in the drive is not forked again either, also early on
      p.stop(block=False)

    if p.enabled and p.name not in not_run and p.should_run(started, params, CP):
      if p.restart_if_crash and p.proc is not None and not p.proc.is_alive():
        cloudlog.error(f'Restarting {p.name} (exitcode {p.proc.exitcode})')
        p.avoid_fork = started
        p.restart()
      running.append(p)
    else:
      p.stop(block=False)

  for p in running:
    p.start()

  return running


def finish_stops(procs: list[ManagerProcess]) -> None:
  """Before processes stopped with stop_soon run again: wait for all of them first. A camera reader started while the
  old camerad is still going away attaches to its streams and never sees the new one's (camera_handed_over)."""
  for p in procs:
    if p.proc is not None and p.shutting_down:
      join_process(p.proc, max(0.0, (p.stop_deadline or 0.0) - time.monotonic()))   # 5 s for all: asked at once
      if p.proc.exitcode is None:
        p.signal(signal.SIGKILL)
      p.stop()
    p.stop_deadline = None
