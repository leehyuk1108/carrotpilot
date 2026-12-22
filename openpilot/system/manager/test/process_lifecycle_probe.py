"""Isolated real-process test of production supervision with a harmless worker.

Only device imports/logging/Cap'n Proto allocation are substituted. Start, crash
cleanup, restart, duplicate-start prevention and stop use the production classes.
The outer pytest process bounds the entire experiment if a launch ever hangs.
"""
import ast
import json
import multiprocessing
import os
from pathlib import Path
import signal
import sys
import threading
import time
from types import SimpleNamespace


PARENT_ONLY = False


def worker(directory, name):
  if os.name == 'posix':
    import resource
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
  signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
  Path(directory, f'{os.getpid()}.json').write_text(json.dumps([PARENT_ONLY, os.getppid()]))
  while True:
    time.sleep(0.01)


def stubborn_worker(directory, name):
  signal.signal(signal.SIGINT, signal.SIG_IGN)   # keeps running through a stop's SIGINT, until SIGKILL
  Path(directory, f'{os.getpid()}.json').write_text(json.dumps([PARENT_ONLY, os.getppid()]))
  while True:
    time.sleep(0.01)


def native_launcher(cmdline, cwd, name):
  # process.py's nativelauncher
  os.environ['MANAGER_DAEMON'] = name
  os.chdir(cwd)
  os.execvp(cmdline[0], cmdline)


NATIVE = """
import json, os, sys, time
with open(os.path.join(sys.argv[1], f'{os.getpid()}.json'), 'w') as f:
  f.write(json.dumps([os.environ.get('MANAGER_DAEMON'), os.getppid(), os.getcwd()]))
while True:
  time.sleep(0.01)
"""


def exec_launcher(proc, name):
  # what a child of the production exec_python() imports and calls
  production(Path(__file__).parents[1] / 'process.py')[0]['exec_launcher'](proc, name)


def _noop():
  pass


def production(path):
  """process.py's supervision code and forkserver helpers, with device-only imports substituted."""
  tree = ast.parse(path.read_text(encoding='utf-8'))
  names = {'ManagerProcess', 'PythonProcess', 'NativeProcess', 'ExecProcess', 'exec_python', 'exec_launcher',
           'fork_window_over', 'ensure_running', 'join_process', 'start_forkserver', 'wait_forkserver',
           'forkserver_usable', 'start_spawned', 'process_identity', '_forkserver_pid', '_kill_forkserver', '_start_bounded'}
  definitions = [n for n in tree.body if (isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in names) or
                 (isinstance(n, (ast.Assign, ast.AnnAssign)) and
                  any(k in ast.unparse(n).split('=')[0].upper() for k in ('FORKSERVER', 'PROCFS', 'ONROAD')))]
  reports = []
  namespace = {'__name__': Path(__file__).stem, 'launcher': worker, 'nativelauncher': native_launcher, 'BASEDIR': '/',
               'Params': object, '_noop': _noop,
               'report_process_exit': lambda *args: reports.append(args), 'flush_crash_reports': lambda: None,
               'cloudlog': SimpleNamespace(info=lambda *_: None, error=lambda *_: None, exception=lambda *_: None),
               'car': SimpleNamespace(CarParams=object),
               'log': SimpleNamespace(ManagerState=SimpleNamespace(ProcessState=SimpleNamespace(new_message=SimpleNamespace)))}
  exec('import os, signal, subprocess, sys, threading, time, multiprocessing, multiprocessing.forkserver, psutil\n'
       + 'from abc import ABC, abstractmethod\n'
       + 'from collections.abc import Callable, ValuesView\nfrom multiprocessing import Process, get_context', namespace)
  exec(compile(ast.Module(body=definitions, type_ignores=[]), str(path), 'exec'), namespace)
  return namespace, reports


def main(directory, mode):
  global PARENT_ONLY
  PARENT_ONLY = True
  signal.signal(signal.SIGINT, signal.default_int_handler)   # a shell's background job starts, and its children too, ignoring it
  path = Path(__file__).parents[1] / 'process.py'
  namespace, reports = production(path)
  config = ast.parse(path.with_name('process_config.py').read_text(encoding='utf-8'))
  call = next(n for n in ast.walk(config) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
              and n.func.id == 'PythonProcess' and n.args[0].value == 'carrot_man')
  namespace['always_run'] = lambda *_: True
  process = eval(compile(ast.Expression(call), 'process_config.py', 'eval'), namespace)
  process.module = directory
  os.environ['PYTHONPATH'] = os.pathsep.join([str(Path(__file__).parent), os.environ.get('PYTHONPATH', '')])
  if mode in ('fork', 'late', 'server_dies'):
    process.spawn = False
    process.process_factory = multiprocessing.get_context('fork').Process
  if mode == 'native':
    namespace['Process'] = multiprocessing.get_context('fork').Process
    process = namespace['NativeProcess']('loggerd', directory.lstrip('/'), [sys.executable, '-c', NATIVE, directory],
                                         lambda *_: True)
  server = None
  if mode in ('forkserver', 'orphan', 'stop_orphan', 'stuck', 'server_dies'):
    namespace['start_forkserver']([])
    assert namespace['wait_forkserver'](20), 'forkserver did not answer'
    server = namespace['_forkserver_pid']()
  if os.name == 'nt':
    # Windows cannot deliver POSIX SIGINT to a standalone child PID.
    process.signal = lambda _: process.proc.terminate()

  forks = []
  if hasattr(os, 'register_at_fork'):
    os.register_at_fork(before=lambda: forks.append(time.monotonic()))
  stopped = threading.Event()
  threads = [threading.Thread(target=stopped.wait) for _ in range(3)]
  for thread in threads:
    thread.start()
  calls = []
  children = []

  def supervise(not_run=None):
    start = time.monotonic()
    namespace['ensure_running']([process], True, not_run=not_run)
    calls.append(time.monotonic() - start)

  def ready():
    child = process.proc
    children.append(child)
    deadline = time.monotonic() + 5
    marker = Path(directory, f'{child.pid}.json')
    while not marker.exists() and time.monotonic() < deadline:
      supervise()
      assert process.proc is child, 'duplicate child while launch is pending'
      time.sleep(0.01)
    assert marker.exists(), 'child did not initialize'
    state = process.get_process_state_msg()
    assert state.running and state.shouldBeRunning and state.pid == child.pid
    return child

  def info(child):
    return json.loads(Path(directory, f'{child.pid}.json').read_text())

  def gone(pid, timeout=3):
    deadline = time.monotonic() + timeout
    while namespace['process_identity'](pid) is not None and time.monotonic() < deadline:
      time.sleep(0.01)
    return namespace['process_identity'](pid) is None

  try:
    if mode in ('native', 'server_dies'):
      # Forked when the drive starts; killed in the drive, it is executed again without a fork
      supervise()
      first = ready()
      started_forks = len(forks)
      os.kill(first.pid, signal.SIGKILL)
      first.join(3)
      supervise()
      second = ready()
      result = {'first': info(first), 'second': info(second), 'me': os.getpid(), 'forks': [started_forks, len(forks)]}
      if mode == 'server_dies':   # unlike a forkserver child, it neither reads as exited nor is replaced
        os.kill(server, signal.SIGKILL)
        assert gone(server)
        supervise()
        result['kept'] = process.proc is second and second.is_alive()
      time.sleep(0.2)
      stop_code = process.stop()
      print(json.dumps({**result, 'stop_code': stop_code, 'gone': gone(second.pid), 'reports': reports}))
      return
    if mode == 'late':
      # No crash: a process whose condition turns true later in the drive must not fork either
      supervise(not_run=['carrot_man'])                  # onroad starts
      namespace['_onroad_since'] -= namespace['ONROAD_FORK_WINDOW_S'] + 0.1
      supervise()
      signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))   # the manager's; a forked child would have it too
      child = ready()
      os.kill(child.pid, signal.SIGTERM)
      child.join(3)
      print(json.dumps({'fork_callbacks': len(forks), 'inherited': info(child)[0], 'sigterm_exit': child.exitcode}))
      return
    if mode == 'stop_orphan':
      # The forkserver dies while a stop waits for the child to exit (it ignores SIGINT): the wait ends with 255
      process.launcher = stubborn_worker
      supervise()
      first = ready()
      threading.Timer(0.5, os.kill, (server, signal.SIGKILL)).start()
      t = time.monotonic()
      process.stop()
      print(json.dumps({'stop_s': time.monotonic() - t, 'child_gone': gone(first.pid), 'released': process.proc is None}))
      return
    if mode == 'stuck':
      # A forkserver that answered once stops answering: a start must not wait on it for good
      os.kill(server, signal.SIGSTOP)
      t = time.monotonic()
      proc, ident = namespace['start_spawned']('w', worker, (directory, 'w'))
      took = time.monotonic() - t
      children.append(proc)
      time.sleep(0.5)
      print(json.dumps({'took': took, 'ident': ident, 'alive': proc.is_alive(), 'server_gone': gone(server),
                        'parent': info(proc)[1], 'me': os.getpid(), 'ready': namespace['_forkserver_ready']}))
      return
    supervise()
    first = ready()
    if mode == 'orphan':
      # The forkserver dies under a running child: the child reads as exited (255) but runs on. The next pass must
      # kill it before starting the replacement, which can no longer come from the forkserver.
      os.kill(server, signal.SIGKILL)
      deadline = time.monotonic() + 3
      while namespace['process_identity'](server) is not None and time.monotonic() < deadline:
        time.sleep(0.01)
      supervise()
      second = ready()
      deadline = time.monotonic() + 3
      while namespace['process_identity'](first.pid) is not None and time.monotonic() < deadline:
        time.sleep(0.01)
      alive = [c.pid for c in (first, second) if namespace['process_identity'](c.pid) is not None]
      print(json.dumps({'first_parent_was_server': info(first)[1] == server, 'alive': alive, 'second': second.pid,
                        'second_parent': info(second)[1], 'me': os.getpid(), 'ready': namespace['_forkserver_ready'],
                        'reports': reports}))
      return
    if os.name == 'posix':
      os.kill(first.pid, signal.SIGABRT)
    else:
      first.terminate()
    first.join(3)
    assert first.exitcode is not None and first.exitcode != 0
    state = process.get_process_state_msg()
    assert not state.running and state.shouldBeRunning
    supervise()
    second = ready()
    assert second.pid != first.pid
    supervise(not_run=['carrot_man'])
    second.join(3)
    supervise(not_run=['carrot_man'])
    assert process.proc is None
    assert reports == [('carrot_man', first.pid, first.exitcode)], reports
    result = {'pids': [first.pid, second.pid], 'crash_exitcode': first.exitcode,
              'max_supervision_s': max(calls), 'fork_callbacks': len(forks),
              'inherited_parent_state': [info(p)[0] for p in children],
              'parents_are_server': [info(p)[1] == server for p in children],
              'stopped': process.proc is None}
    print(json.dumps(result))
  finally:
    for child in children + ([process.proc] if process.proc is not None else []):
      if child.is_alive():
        child.terminate()
      child.join(3)
    stopped.set()
    for thread in threads:
      thread.join(1)


if __name__ == '__main__':
  main(sys.argv[1], sys.argv[2])
