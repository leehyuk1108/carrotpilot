"""control_io.py, and that every setting the driving loops take through it is one they read, and one that exists."""
import ast
import re
import threading
import time
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.common import control_io
from openpilot.common.command_revision import notify_local
from openpilot.common.control_io import ControlIO, Tuning

ROOT = Path(__file__).parents[3]
KINDS = {'ints': 'get_int', 'floats': 'get_float', 'bools': 'get_bool', 'raw': 'get', 'live': 'get_bool',
         'live_floats': 'get_float'}


class Store:
  """Params: the values, and which thread read what."""
  def __init__(self, **values):
    self.values, self.reads, self.block = values, [], None

  def _read(self, key):
    if self.block is not None and threading.current_thread() is not threading.main_thread():
      self.block.wait(5)
    self.reads.append((threading.current_thread(), key))
    return self.values[key]

  def get_int(self, key):
    return int(self._read(key))

  def get_float(self, key):
    return float(self._read(key))

  def get_bool(self, key):
    return self._read(key) in (1, True)

  def get(self, key, block=False, return_default=False):
    value = self._read(key)
    return 'default' if value is None and return_default else value

  def put_bool(self, key, value):
    self.values[key] = value


# as upstream's selfdrive/car/tests/test_control_io.py
def test_worker_isolation():
  now = [10.]
  io = ControlIO(lambda: now[0])
  source = {'offset': 1, 'override': 0}
  tuning = Tuning(io, NS(get_int=source.__getitem__), ints=('offset',))
  source.update(offset=2, override=1)
  stale = io.watch(lambda: 3)

  def fail():
    raise OSError
  io.every(fail)
  written = []
  publish = io.writer(written.append)
  publish(1)
  publish(2)
  io.service()
  assert io.errors == 1 and written == [2]
  assert tuning.get_int('offset') == 2 and tuning.get_int('override') == 1
  assert stale.get(.1) == 3
  now[0] += .11
  assert stale.get(.1) is None


def test_the_same_values_as_reading_them():
  now = [0.]
  store = Store(i=3, f=2.5, b=1, r=0, n=None, other=9, flag=False)
  io = ControlIO(lambda: now[0])
  tuning = Tuning(io, store, ints=('i',), floats=('f',), bools=('b',), raw=('r', 'n', 'unknown'), live=('flag',))
  for values in ({}, {'i': -7, 'f': 0., 'b': 0, 'r': 12, 'n': 4, 'flag': True}):
    store.values.update(values)
    now[0] += .2
    io.service()
    for kind, key in (('get_int', 'i'), ('get_float', 'f'), ('get_bool', 'b'), ('get', 'r'), ('get', 'n'), ('get_int', 'other'), ('get_bool', 'flag')):
      assert getattr(tuning, kind)(key) == getattr(store, kind)(key), key
    assert tuning.get('n', return_default=True) == store.get('n', return_default=True)
  with pytest.raises(KeyError):   # its reader gets the error, not the process that sets this up
    tuning.get('unknown')
  tuning.put_bool('flag', False)
  assert store.values['flag'] is False and tuning.get_bool('flag') is False
  assert not io.errors


def test_a_blocked_disk_does_not_hold_the_loop():
  store = Store(a=1, b=2.)
  io = ControlIO()
  tuning = Tuning(io, store, ints=('a',), raw=('b',), interval=.01)
  store.block = threading.Event()
  store.values.update(a=5)
  io.start()
  try:
    time.sleep(.05)
    start = time.monotonic()
    for _ in range(100):
      assert (tuning.get_int('a'), tuning.get('b')) == (1, 2.)   # what was last read
    assert time.monotonic() - start < .5
    store.reads.clear()
    store.block.set()
    deadline = time.monotonic() + 3
    while tuning.get_int('a') != 5 and time.monotonic() < deadline:
      time.sleep(.01)
    assert tuning.get_int('a') == 5
    assert all(thread is io.thread for thread, _ in store.reads)
  finally:
    store.block.set()
    io.close()
  assert not io.errors


class Files:
  """Params over a directory that is watched: inotify on Linux, elsewhere told by notify_local."""
  def __init__(self, path, monkeypatch, **values):
    self.path, self.reads = path, []
    monkeypatch.setattr(control_io, 'sys', NS(platform='linux'))
    for key, value in values.items():
      self.put(key, value)

  def get_param_path(self, key):
    return str(self.path / key)

  def put(self, key, value):
    (self.path / '.tmp').write_text(str(value))
    (self.path / '.tmp').rename(self.path / key)
    notify_local(self.path / key)

  def get(self, key):
    self.reads.append(key)
    return (self.path / key).read_text()

  def get_int(self, key):
    return int(self.get(key))

  def get_float(self, key):
    return float(self.get(key))

  def get_bool(self, key):
    return self.get(key) == '1'


def test_a_value_never_outlives_its_file(tmp_path, monkeypatch):
  store, now = Files(tmp_path, monkeypatch, a=1, b=2, flag=0, limit=.5, other=1), [0.]
  io = ControlIO(lambda: now[0])
  tuning = Tuning(io, store, ints=('a',), raw=('b',), live=('flag',), live_floats=('limit',))

  def seen():
    return tuning.get_int('a'), tuning.get('b'), tuning.get_bool('flag'), tuning.get_float('limit')
  store.reads.clear()
  now[0] += .9 * Tuning.MAX_AGE_S     # the thread stands still, and so do the files
  assert seen() == (1, '2', False, .5) and not store.reads
  store.put('a', 5)
  assert seen() == (5, '2', False, .5) and set(store.reads) == {'a', 'b', 'flag', 'limit'}   # at once: by the loop, the thread being behind
  store.put('flag', 1)
  store.put('limit', .1)
  assert seen() == (5, '2', True, .1)
  now[0] += .06
  io.service()
  store.reads.clear()
  assert seen() == (5, '2', True, .1) and not store.reads
  now[0] += .06
  io.service()
  assert not store.reads               # nothing has changed: nothing is read
  now[0] += Tuning.RECHECK_S
  io.service()
  assert set(store.reads) == {'a', 'b', 'flag', 'limit'} and not io.errors


def test_a_change_nobody_was_told_of(tmp_path, monkeypatch):
  """The watch has missed it, and the thread stands still as well."""
  store, now = Files(tmp_path, monkeypatch, a=1), [0.]
  tuning = Tuning(ControlIO(lambda: now[0]), store, ints=('a',))
  monkeypatch.setattr(store, 'get_int', lambda key: 7)
  assert tuning.get_int('a') == 1
  now[0] += Tuning.MAX_AGE_S + .1
  assert tuning.get_int('a') == 7


def test_a_change_while_the_thread_reads_is_not_missed(tmp_path, monkeypatch):
  store, now = Files(tmp_path, monkeypatch, a=1, b=1), [0.]
  io = ControlIO(lambda: now[0])
  tuning = Tuning(io, store, ints=('a', 'b'))
  read = store.get_int

  def slow(key):
    value = read(key)
    if key == 'b':
      store.put('a', 9)                # already read in this round
    return value
  monkeypatch.setattr(store, 'get_int', slow)
  store.put('b', 2)
  now[0] += .06
  io.service()
  monkeypatch.setattr(store, 'get_int', read)
  assert (tuning.get_int('a'), tuning.get_int('b')) == (9, 2)


def test_without_a_watch_a_stopped_thread_is_noticed():
  now, store = [0.], Store(a=1)
  tuning = Tuning(ControlIO(lambda: now[0]), store, ints=('a',))
  store.values.update(a=2)
  now[0] += 1.
  assert tuning.get_int('a') == 1
  now[0] += .2
  assert tuning.get_int('a') == 2


def test_the_thread_runs_even_if_its_priority_cannot_be_set(monkeypatch):
  def refuse(*args):
    raise PermissionError
  for name, value in (('sched_setscheduler', refuse), ('SCHED_OTHER', 0), ('sched_param', lambda priority: priority)):
    monkeypatch.setattr(control_io.os, name, value, raising=False)
  ran, io = threading.Event(), ControlIO()
  io.every(ran.set)
  io.start()
  assert ran.wait(3)
  io.close()


# --- the loops ---

LOOPS = ('openpilot/selfdrive/car/card.py', 'openpilot/selfdrive/controls/controlsd.py', 'openpilot/selfdrive/controls/plannerd.py',
         'openpilot/selfdrive/modeld/modeld.py', 'openpilot/selfdrive/selfdrived/selfdrived.py')
CONSTANTS = {'ALWAYS_LATERAL_PARAM': 'openpilot/selfdrive/car/cruise.py', 'AUTOSPEED_PARAM': 'openpilot/selfdrive/controls/lib/autospeed.py',
             'CUTIN_EARLY_PARAM': 'openpilot/selfdrive/controls/lib/cutin_early_brake.py',
             'LEAD2_PREDECEL_PARAM': 'openpilot/selfdrive/controls/lib/lead2_predecel.py',
             'CURVE_SMOOTH_PARAM': 'openpilot/selfdrive/controls/lib/latcontrol_torque.py',
             'LOW_SPEED_SMOOTH_PARAM': 'openpilot/selfdrive/controls/lib/latcontrol_torque.py',
             'TURN_EXIT_DAMP_PARAM': 'openpilot/selfdrive/controls/lib/latcontrol_torque.py',
             'BOLT_LOW_SPEED_BRAKE_PARAM': 'opendbc_repo/opendbc/car/gm/bolt_low_speed_brake.py',
             'PARAM': 'openpilot/selfdrive/carrot/signal_mode.py',
             'SETTING': 'openpilot/selfdrive/controls/lib/parallax.py', 'STEER_SETTING': 'openpilot/selfdrive/controls/lib/parallax.py'}


def source(path):
  return (ROOT / path).read_text(encoding='utf-8')


def keys_taken(path):
  """(kind, key) of every setting a loop takes through Tuning: the strings and *_PARAM names in the call, or in the names passed to it."""
  tree = ast.parse(source(path))
  groups = {}

  def names(node):
    for item in ast.walk(node):
      if isinstance(item, ast.Constant) and isinstance(item.value, str):
        yield item.value
      elif isinstance(item, (ast.Name, ast.Attribute)):
        name = item.id if isinstance(item, ast.Name) else item.attr
        if name in CONSTANTS:
          yield re.search(rf"^{name} = ['\"](\w+)['\"]", source(CONSTANTS[name]), re.M)[1]
  for node in ast.walk(tree):
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'Tuning':
      for keyword in node.keywords:
        if keyword.arg in KINDS:
          groups.setdefault(keyword.arg, set()).update(names(keyword.value))
    if path.endswith('card.py') and isinstance(node, (ast.Assign, ast.AugAssign)):   # _vehicle_tuning
      target = node.target if isinstance(node, ast.AugAssign) else node.targets[0]
      if isinstance(target, ast.Name) and target.id in ('ints', 'floats', 'bools', 'raw'):
        groups.setdefault(target.id, set()).update(names(node.value))
  return {(kind, key) for kind, keys in groups.items() for key in keys}


@pytest.mark.parametrize('path', LOOPS)
def test_every_key_is_registered(path):
  registered = dict(re.findall(r'\{"(\w+)", \{[^,]+, (\w+)', source('openpilot/common/params_keys.h')))
  taken = keys_taken(path)
  assert taken
  assert {key for _, key in taken} <= registered.keys()
  # a native int or float parse ends the process on anything else
  assert {(kind, key): registered[key] for kind, key in taken
          if kind in ('ints', 'floats', 'live_floats') and registered[key] not in ('INT', 'FLOAT')} == {}


def test_every_key_is_read_that_way():
  """A key in a group it is not read from would be read in the loop after all."""
  files = [p for d in ('openpilot/selfdrive', 'openpilot/common', 'opendbc_repo/opendbc/car') for p in (ROOT / d).rglob('*.py')
           if 'tests' not in p.parts and p.name not in ('control_io.py',)]
  text = '\n'.join(p.read_text(encoding='utf-8', errors='replace') for p in files)
  for name, path in CONSTANTS.items():
    key = re.search(rf"^{name} = ['\"](\w+)['\"]", source(path), re.M)[1]
    text = re.sub(rf'\b(?:parallax\.)?{name}\b', f'"{key}"', text)
  text = text.replace("'", '"')
  # get("X"), read_int_param(params, "X"), and the readers with a name of their own (_read_int_param("X"))
  reads = {kind: set(re.findall(rf'\b{name}\("(\w+)"', text)) for kind, name in KINDS.items()}
  own = set(re.findall(r'(?:_param|_bool|_int|_setting|read_switch)\w*\([^)"]*"(\w+)"', text))
  reads['ints'] |= {f'LeadAccelResponseTF{i}' for i in range(1, 5)}
  assert {(path, kind, key) for path in LOOPS for kind, key in keys_taken(path) if key not in reads[kind] | own} == set()
