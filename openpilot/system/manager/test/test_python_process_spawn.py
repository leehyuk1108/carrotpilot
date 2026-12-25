"""Exercise the production PythonProcess without importing device-only services."""
import ast
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from collections.abc import Callable, ValuesView
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock  # noqa: TID251 - use pytest with stdlib call assertions

import pytest


@pytest.fixture
def factories():
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  definition = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'PythonProcess')
  default, spawned = Mock(), Mock(return_value=(Mock(), None))
  namespace = {'ManagerProcess': type('Base', (), {'proc': None, 'shutting_down': False, 'avoid_fork': False}),
               'exec_python': Mock(), 'Process': default, 'start_spawned': spawned, 'launcher': Mock(), 'cloudlog': Mock()}
  exec('import signal', namespace)
  exec(compile(ast.Module(body=[definition], type_ignores=[]), str(path), 'exec'), namespace)
  return namespace, default, spawned


@pytest.fixture
def supervision():
  """ensure_running() and its fork window with a clock the test sets."""
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  body = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name in {'ensure_running', 'fork_window_over'})
          or (isinstance(n, (ast.Assign, ast.AnnAssign)) and 'onroad' in ast.unparse(n).split('=')[0].lower())]
  clock = Mock(return_value=100.0)
  ns = {'time': Mock(monotonic=clock), 'flush_crash_reports': Mock(), 'cloudlog': Mock(), 'Params': object,
        'ManagerProcess': object, 'ValuesView': list, 'car': Mock()}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), ns)
  return ns, clock


class FakeProcess:
  """The parts of a ManagerProcess ensure_running() uses. starts records avoid_fork at each start."""
  enabled = True

  def __init__(self, name='worker', wanted=True, restart_if_crash=False):
    self.name, self.wanted, self.restart_if_crash = name, wanted, restart_if_crash
    self.proc, self.starts, self.avoid_fork = None, [], None

  def should_run(self, *_):
    return self.wanted

  def start(self):
    if self.proc is None:
      self.proc = Mock(exitcode=None)
      self.starts.append(self.avoid_fork)

  def stop(self, block=True):
    if not self.wanted or (self.proc is not None and self.proc.exitcode is not None):
      self.proc = None

  def restart(self):
    self.proc = None
    self.start()


def test_the_manager_forks_only_offroad_and_in_the_burst_that_starts_a_drive(supervision):
  ns, clock = supervision
  window = ns['ONROAD_FORK_WINDOW_S']
  always, onroad, late = FakeProcess('always'), FakeProcess('onroad', False), FakeProcess('late', False)
  run = lambda started: ns['ensure_running']([always, onroad, late], started)   # noqa: E731
  run(False)
  assert always.starts == [False]
  clock.return_value += 1000
  always.proc.exitcode = 1                        # died with the car off: as before
  run(False)
  assert always.starts == [False, False]

  onroad.wanted = True                            # the drive starts, long after boot: forks, as before
  run(True)
  assert onroad.starts == [False]
  clock.return_value += window - 1
  onroad.proc.exitcode = 1                        # died in the drive, even this early: no fork
  run(True)
  assert onroad.starts == [False, True]
  clock.return_value += 2
  late.wanted = True                              # wanted only later in the drive
  run(True)
  assert late.starts == [True]
  always.proc.exitcode = -6                       # a process from before the drive died in it
  run(True)
  assert always.starts == [False, False, True]

  onroad.wanted = late.wanted = False
  run(False)
  onroad.wanted = True
  run(True)                                       # the next drive starts with forks again
  assert onroad.starts == [False, True, False]


@pytest.mark.parametrize('started', [False, True])
def test_a_process_that_dies_between_the_two_checks_is_not_forked_in_a_drive(supervision, started):
  ns, _ = supervision
  process = FakeProcess(restart_if_crash=True)
  ns['ensure_running']([process], started)
  process.proc.is_alive.return_value = False      # exitcode was still None at the first check
  ns['ensure_running']([process], started)
  assert process.starts == [False, started]


@pytest.mark.parametrize('spawn', [False, lambda: False])
def test_avoid_fork_executes_a_process_that_would_fork(factories, spawn):
  ns, default, spawned = factories
  process = ns['PythonProcess']('modeld', 'worker.module', lambda *_: True, spawn=spawn)
  process.avoid_fork = True
  process.start()
  process.start()
  ns['exec_python'].assert_called_once_with('worker.module', 'modeld')
  default.assert_not_called()
  spawned.assert_not_called()


def test_avoid_fork_leaves_a_process_that_spawns_as_it_was(factories):
  ns, default, spawned = factories
  process = ns['PythonProcess']('worker', 'worker.module', lambda *_: True, spawn=True)
  process.avoid_fork = True
  process.start()
  check_started(ns, default, spawned, True)
  ns['exec_python'].assert_not_called()


@pytest.fixture
def stops(tmp_path):
  """ManagerProcess with real child processes, and the functions that stop them for compile now."""
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  names = {'ManagerProcess', 'ExecProcess', 'join_process', 'ensure_running', 'finish_stops', 'fork_window_over'}
  body = [n for n in tree.body if getattr(n, 'name', None) in names
          or (isinstance(n, (ast.Assign, ast.AnnAssign)) and 'onroad' in ast.unparse(n).split('=')[0].lower())]
  ns = {'ABC': object, 'abstractmethod': lambda f: f, 'Callable': Callable, 'ValuesView': ValuesView,
        'Process': object, 'Params': object, 'car': Mock(), 'signal': signal, 'time': time, 'os': os, 'subprocess': subprocess,
        'cloudlog': Mock(), 'flush_crash_reports': Mock(), 'report_process_exit': Mock()}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), ns)

  class Child(ns['ManagerProcess']):
    def __init__(self, name, script):
      self.name, self.script, self.should_run = name, script, lambda *_: True

    def start(self):
      if self.shutting_down:
        self.stop()
      if self.proc is None:
        self.up = tmp_path / f'{self.name}.up'
        self.up.unlink(missing_ok=True)
        self.proc = ns['ExecProcess'](self.name, [sys.executable, '-c', self.script, str(self.up)])
        self.shutting_down = False

  children = []
  def child(name, script):
    children.append(Child(name, script))
    return children[-1]
  yield ns, child
  for c in children:
    if c.proc is not None:
      c.proc._popen.kill()
      c.proc.join(5)


STUBBORN = "import signal, sys, time; signal.signal(signal.SIGINT, signal.SIG_IGN); open(sys.argv[1], 'w'); time.sleep(60)"
WILLING = "import sys, time\ntry:\n  open(sys.argv[1], 'w'); time.sleep(60)\nexcept KeyboardInterrupt:\n  sys.exit(0)"


def manager_loop_part(first, last):
  """The statements of the manager's own loop from one to another, to run them here."""
  tree = ast.parse((Path(__file__).parents[1] / 'manager.py').read_text())
  loop = next(n for n in ast.walk(tree) if isinstance(n, ast.While) and any(ast.unparse(m).startswith(first) for m in n.body))
  start, end = (next(i for i, n in enumerate(loop.body) if ast.unparse(n).startswith(words)) for words in (first, last))
  return compile(ast.Module(body=loop.body[start:end], type_ignores=[]), 'manager.py', 'exec')


def loop_until(done, step=lambda: None, limit=20.0):
  slowest, end = 0.0, time.monotonic() + limit
  while not done():
    assert time.monotonic() < end
    t = time.monotonic()
    step()
    slowest = max(slowest, time.monotonic() - t)
    time.sleep(0.05)
  return slowest


@pytest.mark.skipif(os.name != 'posix', reason='POSIX signals')
def test_stop_soon_never_holds_up_the_manager_loop_and_kills_what_does_not_exit(stops):
  ns, child = stops
  stubborn, willing, kept = child('camerad', STUBBORN), child('loggerd', WILLING), child('ui', WILLING)
  procs = [stubborn, willing, kept]
  assert ns['ensure_running'](procs, True) == procs
  loop_until(lambda: all(p.up.exists() for p in procs))
  first = kept.proc
  asked = time.monotonic()
  run = lambda: ns['ensure_running'](procs, True, stop_soon=('camerad', 'loggerd'))   # noqa: E731
  slowest = loop_until(lambda: stubborn.proc is None, run)
  assert slowest < 1.0                              # the parked gate allows a loop 1.5 s (parked.MAX_LOOP_GAP_S)
  assert 4.5 < time.monotonic() - asked < 10        # asked first, killed 5 s later
  assert willing.proc is None and kept.proc is first and kept.proc.is_alive()
  run()
  assert stubborn.proc is None and not stubborn.shutting_down and stubborn.stop_deadline is None   # and stays off
  ns['ensure_running'](procs, True)
  assert stubborn.proc.is_alive() and willing.proc.is_alive() and kept.proc is first


@pytest.mark.skipif(os.name != 'posix', reason='POSIX signals')
def test_finish_stops_waits_for_all_of_them_five_seconds_in_total(stops):
  ns, child = stops
  procs = [child(f'worker{i}', STUBBORN) for i in range(3)]
  ns['ensure_running'](procs, True)
  loop_until(lambda: all(p.up.exists() for p in procs))
  ns['ensure_running'](procs, True, stop_soon=[p.name for p in procs])
  assert all(p.proc is not None and p.shutting_down for p in procs)
  t = time.monotonic()
  ns['finish_stops'](procs)                         # left P right after the start: nothing starts beside an old one
  assert time.monotonic() - t < 10                  # not 5 s for each of the three
  assert all(p.proc is None and not p.shutting_down and p.stop_deadline is None for p in procs)
  t = time.monotonic()
  ns['finish_stops'](procs)                         # the usual case, all gone long ago
  assert time.monotonic() - t < 0.1


@pytest.fixture
def exec_process():
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  ns = {'os': os, 'subprocess': subprocess, 'cloudlog': Mock()}
  body = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ExecProcess']
  exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), ns)
  return ns['ExecProcess'], ns['cloudlog']


@pytest.mark.skipif(os.name != 'posix', reason='POSIX signals')
def test_exec_process_looks_like_a_forked_one(exec_process, tmp_path):
  ExecProcess, _ = exec_process
  # survives SIGPIPE as a child forked by Python does, has its name, an empty stdin and its own directory
  (tmp_path / 'here').touch()
  p = ExecProcess('loggerd', ['/bin/sh', '-c', 'kill -PIPE $$; [ "$MANAGER_DAEMON" = loggerd ] && ! read x && [ -f here ] && exit 7'],
                  str(tmp_path))
  p.join()
  assert p.exitcode == 7 and not p.is_alive()

  p = ExecProcess('loggerd', ['/bin/sleep', '30'])
  assert p.is_alive() and p.exitcode is None and p.pid
  p.join(0.01)                  # returns on a child that runs on
  os.kill(p.pid, signal.SIGKILL)
  p.join(5)
  assert p.exitcode == -9


def test_a_program_that_cannot_be_executed_reads_as_an_exit_and_does_not_raise(exec_process, tmp_path):
  ExecProcess, cloudlog = exec_process
  for args in ([str(tmp_path / 'missing')], None), (['/bin/ls'], str(tmp_path / 'missing')):
    p = ExecProcess('loggerd', *args)
    assert (p.pid, p.exitcode, p.is_alive()) == (None, 1, False)
    p.join()
  assert cloudlog.exception.call_count == 2


@pytest.mark.skipif(os.name != 'posix', reason='POSIX signals')
def test_signalling_a_child_reaped_elsewhere_does_not_raise():
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ManagerProcess')
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'signal')
  ns = {'os': os, 'cloudlog': Mock()}
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), ns)
  gone = subprocess.Popen([sys.executable, '-c', ''])
  gone.wait()
  ns['signal'](Mock(proc=Mock(pid=gone.pid, exitcode=None)), signal.SIGINT)


def test_the_daemon_process_starts_without_forking_the_manager():
  # Popen forks for a preexec_fn and uses vfork without one; process_group=0 is the same setpgrp()
  tree = ast.parse((Path(__file__).parents[1] / 'process.py').read_text(encoding='utf-8'))
  popens = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and ast.unparse(n.func) == 'subprocess.Popen']
  assert len(popens) == 2   # DaemonProcess and ExecProcess
  assert all('preexec_fn' not in {k.arg for k in n.keywords} for n in popens)
  assert any({k.arg: ast.unparse(k.value) for k in n.keywords}.get('process_group') == '0' for n in popens)


def check_started(ns, default, spawned, spawn):
  if spawn:
    spawned.assert_called_once_with('worker', ns['launcher'], ('worker.module', 'worker'))
    default.assert_not_called()
  else:
    default.assert_called_once_with(name='worker', target=ns['launcher'], args=('worker.module', 'worker'))
    default.return_value.start.assert_called_once_with()
    spawned.assert_not_called()


@pytest.mark.parametrize('spawn', [False, True])
def test_start_uses_selected_context_and_does_not_duplicate_child(factories, spawn):
  ns, default, spawned = factories
  process = ns['PythonProcess']('worker', 'worker.module', lambda *_: True, spawn=spawn)
  process.start()
  process.start()
  check_started(ns, default, spawned, spawn)


@pytest.mark.parametrize('late', [False, True])
def test_a_callable_spawn_is_asked_at_each_start(factories, late):
  ns, default, spawned = factories
  process = ns['PythonProcess']('worker', 'worker.module', lambda *_: True, spawn=lambda: late)
  process.start()
  check_started(ns, default, spawned, late)


@pytest.fixture
def helpers():
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  body = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name in {'start_spawned', 'forkserver_usable',
                                                                                   '_start_bounded', '_kill_forkserver'})
          or (isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) in ('_forkserver_ready', 'FORKSERVER_START_TIMEOUT_S'))]
  contexts = {'forkserver': Mock(), 'spawn': Mock()}
  for ctx in contexts.values():
    ctx.Process.return_value.pid = 7
  ns = {'get_context': lambda name: contexts[name], 'cloudlog': Mock(), 'Callable': object, 'Process': object,
        'process_identity': lambda pid: (pid, 1.0) if pid else None, '_forkserver_pid': lambda: None,
        'threading': __import__('threading'), 'os': os, 'signal': __import__('signal')}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), ns)
  return ns, contexts


def test_spawned_daemons_use_the_forkserver_only_once_it_answered_and_while_it_lives(helpers):
  ns, ctx = helpers
  assert ns['start_spawned']('w', print, ()) == (ctx['spawn'].Process.return_value, None)   # not started: spawn
  ns['_forkserver_ready'] = True
  ns['_forkserver_pid'] = lambda: 5
  assert ns['start_spawned']('w', print, ()) == (ctx['forkserver'].Process.return_value, (7, 1.0))
  ns['_forkserver_pid'] = lambda: None   # the forkserver is gone
  assert ns['start_spawned']('w', print, ())[1] is None and ns['_forkserver_ready'] is False


def test_a_forkserver_failing_mid_start_does_not_take_the_manager_down(helpers):
  ns, ctx = helpers
  ns['_forkserver_ready'] = True
  ns['_forkserver_pid'] = lambda: 5
  ctx['forkserver'].Process.return_value.start.side_effect = EOFError
  assert ns['start_spawned']('w', print, ()) == (ctx['spawn'].Process.return_value, None)
  ctx['spawn'].Process.return_value.start.assert_called_once_with()
  assert ns['_forkserver_ready'] is False


def spawn_keywords():
  path = Path(__file__).parents[1] / 'process_config.py'
  calls = [n for n in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
           if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'PythonProcess']
  return {n.args[0].value: k.value for n in calls for k in n.keywords if k.arg == 'spawn'}


def test_deferred_and_restart_sensitive_services_select_spawn():
  always = {name for name, value in spawn_keywords().items() if isinstance(value, ast.Constant) and value.value is True}
  # joystickd and rc2_joystick start when the RC 2 switch is flipped, also in the middle of a drive;
  # carrot_cluster when ClusterHud is turned on from Carrot Web (a mid-drive fork hung the manager, 2026-12-16)
  assert {'signalcolord', 'carrot_man', 'xiaoge_data', 'joystickd', 'rc2_joystick', 'carrot_cluster'} <= always


def test_controlsd_spawns_only_after_an_rc2_switch_mid_drive():
  value = spawn_keywords()['controlsd']
  assert isinstance(value, ast.Lambda) and ast.unparse(value.body) == 'rc2_drive.switched_onroad'


def run_probe(tmp_path, mode):
  probe = Path(__file__).with_name('process_lifecycle_probe.py')
  result = subprocess.run([sys.executable, str(probe), str(tmp_path), mode], capture_output=True, text=True, timeout=40)
  assert result.returncode == 0, result.stdout + result.stderr
  return json.loads(result.stdout.strip().splitlines()[-1])


@pytest.mark.parametrize('mode', ['spawn', 'fork', 'forkserver'])
def test_real_crash_restart_and_supervisor_responsiveness(tmp_path, mode):
  if mode == 'fork' and not hasattr(os, 'fork'):
    pytest.skip('fork comparison requires POSIX')
  data = run_probe(tmp_path, mode)
  assert data['pids'][0] != data['pids'][1]
  assert data['crash_exitcode'] != 0
  assert data['max_supervision_s'] < 2.0
  # a process set to fork still does when the drive starts, but not when it is restarted after dying in the drive
  assert data['fork_callbacks'] == (1 if mode == 'fork' else 0)
  assert data['inherited_parent_state'] == [mode == 'fork', False]
  assert data['parents_are_server'] == [mode == 'forkserver'] * 2   # without start_forkserver: a fresh interpreter
  assert data['stopped']


@pytest.mark.skipif(not hasattr(os, 'fork'), reason='fork comparison requires POSIX')
def test_a_process_restarted_in_a_drive_does_not_depend_on_the_forkserver(tmp_path):
  # qcomgpsd, 2026-12-22: this restart forked the manager, which never came back
  data = run_probe(tmp_path, 'server_dies')
  assert data['first'] == [True, data['me']] and data['second'] == [False, data['me']]
  assert data['forks'] == [1, 1] and data['kept']
  assert data['stop_code'] == 0 and data['gone']
  assert [(r[0], r[2]) for r in data['reports']] == [('carrot_man', -9)]   # the crash, not the requested stop


@pytest.mark.skipif(not hasattr(os, 'fork'), reason='fork comparison requires POSIX')
def test_a_native_process_restarted_in_a_drive_is_executed_directly(tmp_path):
  data = run_probe(tmp_path, 'native')
  assert data['first'] == data['second'] == ['loggerd', data['me'], os.path.realpath(tmp_path)]
  assert data['forks'] == [1, 1]
  assert data['stop_code'] in (-2, 1) and data['gone']                     # ended by the stop's SIGINT
  assert [(r[0], r[2]) for r in data['reports']] == [('loggerd', -9)]


@pytest.mark.skipif(not hasattr(os, 'fork'), reason='fork comparison requires POSIX')
def test_a_process_that_starts_late_in_a_drive_does_not_fork_the_manager(tmp_path):
  assert run_probe(tmp_path, 'late') == {'fork_callbacks': 0, 'inherited': False, 'sigterm_exit': 1}


def test_a_child_that_outlives_the_forkserver_is_killed_not_duplicated(tmp_path):
  data = run_probe(tmp_path, 'orphan')
  assert data['first_parent_was_server']
  assert data['alive'] == [data['second']]          # one copy runs: the orphan was killed
  assert data['second_parent'] == data['me']        # spawned, since the forkserver is gone
  assert data['ready'] is False
  assert [r[2] for r in data['reports']] == [255]   # reported once, as the exit code multiprocessing gave it


def test_a_forkserver_dying_while_a_stop_waits_does_not_leave_the_child_running(tmp_path):
  data = run_probe(tmp_path, 'stop_orphan')
  assert data['released'] and data['child_gone'] and data['stop_s'] < 4


def test_a_start_does_not_wait_for_good_on_a_forkserver_that_stopped_answering(tmp_path):
  data = run_probe(tmp_path, 'stuck')
  assert data['took'] < 5 and data['ident'] is None and data['alive']
  assert data['server_gone'] and data['parent'] == data['me'] and data['ready'] is False


def test_a_forkserver_that_does_not_answer_is_killed_and_daemons_spawn(tmp_path):
  hang = tmp_path / 'hang_preload.py'
  hang.write_text('import time\ntime.sleep(60)\n')
  code = "\n".join([
    'import sys, time, psutil',
    f'sys.path.insert(0, {str(Path(__file__).parent)!r})',
    'from process_lifecycle_probe import production, worker',
    f'ns, _ = production(__import__("pathlib").Path({str(Path(__file__).parents[1] / "process.py")!r}))',
    'ns["start_forkserver"](["hang_preload"])',
    't = time.monotonic()',
    'ok = ns["wait_forkserver"](1.5)',
    'waited = time.monotonic() - t',
    'server = ns["_forkserver_pid"]()',
    't = time.monotonic()',
    f'proc, ident = ns["start_spawned"]("w", worker, ({str(tmp_path)!r}, "w"))',
    'started = time.monotonic() - t',
    'time.sleep(0.5)',
    'alive = proc.is_alive()',
    'proc.kill(); proc.join(3)',
    'print(ok, waited < 5, ns["process_identity"](server) is None, ident, started < 2, alive)',
  ])
  env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(tmp_path), os.environ.get('PYTHONPATH', '')]))
  result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=30, env=env)
  assert result.returncode == 0, result.stdout + result.stderr
  assert result.stdout.strip().splitlines()[-1] == 'False True True None True True'


def test_forkserver_preloads_spawned_daemons_and_freezes_even_when_an_import_fails():
  preload = Path(__file__).parents[1] / 'forkserver_preload.py'
  tree = ast.parse(preload.read_text(encoding='utf-8'))
  modules = ast.literal_eval(next(n.value for n in tree.body if isinstance(n, ast.Assign) and n.targets[0].id == 'MODULES'))
  config = ast.parse((Path(__file__).parents[1] / 'process_config.py').read_text(encoding='utf-8'))
  spawned = {n.args[1].value for n in ast.walk(config) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
             and n.func.id == 'PythonProcess' and any(k.arg == 'spawn' and isinstance(k.value, ast.Constant)
                                                      and k.value.value is True for k in n.keywords)}
  assert modules[0] == 'openpilot.system.manager.manager'
  assert set(modules[1:]) <= spawned and 'openpilot.selfdrive.carrot.carrot_man' in modules

  code = "\n".join([
    'import gc, sys, types',
    'sys.modules["openpilot"] = types.ModuleType("openpilot")',
    f'src = open({str(preload)!r}).read().replace("\\npreload()\\n", "\\n")',
    'ns = {}',
    'exec(src, ns)',
    'print(ns["preload"](("json", "no_such_module_x")), gc.get_freeze_count() > 0)',
  ])
  result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=30)
  assert result.returncode == 0, result.stderr
  assert result.stdout.strip() == "['no_such_module_x'] True"


def test_a_process_keeps_its_identity_when_the_wall_clock_is_set():
  # The comma sets its clock after the daemons start; a wall-clock start time would then no longer match
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  body = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name == 'process_identity')]
  ns = {'os': os, 'PROCFS': True, 'psutil': None}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), ns)
  stat = {}

  def fake_open(name):
    from io import StringIO
    if name not in stat:
      raise FileNotFoundError(name)
    return StringIO(stat[name])
  ns['open'] = fake_open
  stat['/proc/42/stat'] = '42 (python3) S 1 42 42 0 -1 4194560 0 0 0 0 1 2 0 0 20 0 1 0 1234 0 0'
  assert ns['process_identity'](42) == (42, 1234.0)
  stat['/proc/42/stat'] = stat['/proc/42/stat'].replace(' S ', ' Z ')
  assert ns['process_identity'](42) is None
  assert ns['process_identity'](43) is None and ns['process_identity'](None) is None


def test_the_manager_says_room_only_after_the_last_program_has_exited(stops, monkeypatch, tmp_path):
  """Making a Jetson SSD waits for this: a program that was only asked to stop still has its memory."""
  from openpilot.system.manager import parked
  procs, child = stops
  slow, other = child('modeld', STUBBORN), child('ui', WILLING)
  for process in (slow, other):
    process.start()
  loop_until(lambda: slow.up.exists() and other.up.exists())
  state = tmp_path / 'state.json'
  monkeypatch.setattr(parked, 'state_path', lambda: str(state))
  part, seen = manager_loop_part('parked = parked_gate.update', 'running = '), []
  scope = {'started': True, 'ignition': True, 'sm': MagicMock(seen={'deviceState': True}), 'params': Mock(),
           'parked_gate': SimpleNamespace(update=lambda *_: True), 'compile_now': SimpleNamespace(update=lambda *_, **__: True, job='jetson-disk'),
           'track_drive': parked.track_drive, 'egpu_in_use': lambda _: False, 'ignition_heard': lambda _: True,
           'BLOCK_PARAM': parked.BLOCK_PARAM, 'publish_parked': parked.publish,
           'parked_prev': True, 'compile_now_prev': True, 'cloudlog': Mock(), 'COMPILE_NOW_STOPS': parked.COMPILE_NOW_STOPS, 'xiaoge_startup': Mock(),
           'ignore': [], 'managed_processes': {'modeld': slow, 'ui': other}, 'ensure_running': procs['ensure_running']}

  def loop():
    alive = slow.proc is not None and slow.proc.is_alive()
    scope['now'] = time.monotonic()
    exec(part, scope)
    seen.append((alive, json.loads(state.read_text())['room']))
  loop_until(lambda: seen and seen[-1][1], loop)
  assert seen[0] == (True, False) and all(room is not alive for alive, room in seen)
  assert other.proc.is_alive()                                           # what has to stay does not count
