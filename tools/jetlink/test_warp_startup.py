from concurrent.futures import Future
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.modeld.jetlink import model, prepare
from test_hotplug_resources import joining_model


def test_constructor_never_prepares_gpu_or_connects(monkeypatch):
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.modeld.parse_model_outputs', NS(Parser=lambda: None))
  monkeypatch.setitem(sys.modules, 'openpilot.system.hardware', NS(HARDWARE=NS(get_device_type=lambda: 'mici')))
  monkeypatch.setattr(model, 'Warp', lambda *a, **k: pytest.fail('eager GPU preparation'))
  buffers = object()
  monkeypatch.setattr(model, 'make_warp_inputs', lambda: buffers)
  monkeypatch.setattr(model, 'ClientConnection', lambda: pytest.fail('eager connection'))
  m = model.JoiningModel(NS(), 1344, 760)
  assert m.warp is None and m.preparation is None and m.small_runs == 0
  assert m.warp_inputs is buffers


def test_prepared_warp_never_discovers_default_gpu(monkeypatch):
  class Device:
    @property
    def DEFAULT(self):
      pytest.fail('live model must not probe unrelated GPU backends')
    def __getitem__(self, key):
      assert key == 'QCOM'
      return NS(device='QCOM')
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
  executable, transforms, inputs = object(), object(), object()
  identity = (1344, 760, get_nv12_info(1344, 760)[3], model.SPEC.sha256)
  monkeypatch.setitem(sys.modules, 'tinygrad', NS(Device=Device()))
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.modeld.helpers',
                      NS(load_oob=lambda _: {'identity': identity, 'warp': executable, 'cached': True}))
  monkeypatch.setattr(model, 'make_warp_inputs', lambda: pytest.fail('late buffer allocation'))
  warp = model.Warp(1344, 760, prepared=b'captured', input_buffers=(transforms, inputs))
  assert warp.run_warp is executable and warp.transforms is transforms and warp.inputs is inputs
  assert warp.images is None  # not a warp whose output it knows: it is read as before


@pytest.mark.parametrize('ready,allowed,outputs', [(False, True, 3), (True, False, 3), (True, True, 0), (True, True, 2)])
def test_preparation_waits_for_internal_outputs_and_ready_peer(monkeypatch, ready, allowed, outputs):
  m = joining_model(monkeypatch)
  m.warp = None
  m.ready, m.join_allowed, m.small_runs = ready, allowed, outputs
  monkeypatch.setattr(model, 'WarpPreparation', lambda *a: pytest.fail('premature preparation'))
  monkeypatch.setattr(model, 'ClientConnection', lambda: pytest.fail('premature connection'))
  assert m.run({}, {}, {}, False) == 'local'


def test_slow_preparation_keeps_internal_frames_and_gates_connection(monkeypatch):
  m = joining_model(monkeypatch)
  m.warp = None
  pending = NS(future=Future(), close=lambda: None)
  starts = []
  def start(*args):
    starts.append(args)
    return pending
  monkeypatch.setattr(model, 'WarpPreparation', start)
  monkeypatch.setattr(model, 'ClientConnection', lambda: pytest.fail('connection before warp ready'))
  for _ in range(100):
    assert m.run({}, {}, {}, False) == 'local'
  assert starts == [(1344, 760)] and m.small_runs == 103


def test_completed_preparation_obeys_current_join_permission(monkeypatch):
  m = joining_model(monkeypatch)
  m.warp = None
  future = Future()
  future.set_result((b'validated', 6.8))
  m.preparation = NS(future=future, kept=None, set_aside=lambda: True)
  m.join_allowed = False
  installed = []
  def install(*args, prepared, input_buffers):
    assert input_buffers is m.warp_inputs
    installed.append(prepared)
    return lambda *a: None
  monkeypatch.setattr(model, 'Warp', install)
  monkeypatch.setattr(model, 'ClientConnection', lambda: NS(future=Future()))
  assert m.run({}, {}, {}, False) == 'local'
  assert not installed and m.connection is None
  m.join_allowed = True
  assert m.run({}, {}, {}, False) == 'local'
  assert installed == [b'validated'] and m.preparation is None and m.connection is not None


def test_disconnect_cancels_preparation_and_keeps_local_model(monkeypatch):
  m = joining_model(monkeypatch)
  m.warp = None
  closed = []
  m.preparation = NS(future=Future(), close=lambda: closed.append(True))
  m.ready = False
  assert m.run({}, {}, {}, False) == 'local'
  assert closed == [True] and m.preparation is None and not m.active


@pytest.mark.parametrize('stage', ['worker', 'install'])
def test_failed_preparation_has_bounded_retry_and_never_enters_external_model(monkeypatch, stage):
  m = joining_model(monkeypatch)
  m.warp = None
  future = Future()
  if stage == 'worker':
    future.set_exception(ValueError('GPU unavailable'))
  else:
    future.set_result((b'bad', 1))
    def fail(*a, **k): raise ValueError('invalid executable')
    monkeypatch.setattr(model, 'Warp', fail)
  closed = []
  m.preparation = NS(future=future, close=lambda: closed.append(True))
  monkeypatch.setattr(model, 'WarpPreparation', lambda *a: pytest.fail('retry before deadline'))
  monkeypatch.setattr(model, 'ClientConnection', lambda: pytest.fail('failed preparation must keep local'))
  for _ in range(5):
    assert m.run({}, {}, {}, False) == 'local'
  assert len(closed) == 1 and m.next_join > 0 and m.warp is None and not m.active


@pytest.mark.parametrize('outcome', ['success', 'failure', 'cancel', 'timeout'])
def test_worker_is_bounded_reaped_and_cleans_private_artifacts(monkeypatch, tmp_path, outcome):
  entered, release = threading.Event(), threading.Event()
  calls = []
  class Process:
    returncode = None
    def __init__(self, args, **kwargs):
      assert kwargs['env']['DEV'] == kwargs['env']['WARP_DEV'] == 'QCOM'
      self.target = Path(args[-1])
      calls.append(self.target.parent)
      self.target.write_bytes(b'executable')
      if outcome == 'failure':
        kwargs['stdout'].write(b'compiler failed')
      entered.set()
    def poll(self):
      if self.returncode is None and release.is_set():
        self.returncode = 1 if outcome == 'failure' else 0
      return self.returncode
    def kill(self):
      calls.append('killed')
      self.returncode = -9
    def wait(self):
      calls.append('reaped')
      return self.returncode
  monkeypatch.setattr(prepare.subprocess, 'Popen', Process)
  monkeypatch.setattr(prepare, 'CACHE', tmp_path / 'kept')
  monkeypatch.setattr(prepare, 'cache_key', lambda *a: 'key')
  if hasattr(prepare.os, 'sched_setscheduler'):
    monkeypatch.setattr(prepare.os, 'sched_setscheduler', lambda *a: None)
    monkeypatch.setattr(prepare.os, 'sched_setaffinity', lambda *a: None)
  if outcome == 'timeout':
    monkeypatch.setattr(prepare, 'PREPARE_TIMEOUT', -.1)
  worker = prepare.WarpPreparation(1344, 760)
  assert entered.wait(2)
  try:
    if outcome == 'cancel':
      worker.close()
    elif outcome != 'timeout':
      release.set()
    worker.thread.join(2)
    assert not worker.thread.is_alive() and not calls[0].exists()
    if outcome == 'success':
      assert worker.future.result()[0] == b'executable' and worker.kept == 'key'
      assert prepare.read_prepared('key') == b'executable'
    elif outcome == 'failure':
      with pytest.raises(RuntimeError, match='compiler failed'):
        worker.future.result()
    elif outcome == 'timeout':
      with pytest.raises(TimeoutError):
        worker.future.result()
    else:
      assert worker.future.cancelled()
    if outcome != 'success':
      assert prepare.read_prepared('key') is None
    if outcome in ('cancel', 'timeout'):
      assert calls[-2:] == ['killed', 'reaped']
  finally:
    release.set()
    worker.close()
    worker.thread.join(2)


def test_kept_adapter_is_used_once_per_start_and_kept_only_after_it_worked(monkeypatch, tmp_path):
  monkeypatch.setattr(prepare, 'CACHE', tmp_path / 'kept')
  assert prepare.read_prepared('a') is None
  assert prepare.write_prepared('a', b'adapter')
  assert prepare.read_prepared('a') == b'adapter' == prepare.read_prepared('a')  # read, not used
  prepare.try_prepared('a')
  assert prepare.read_prepared('a') is None  # modeld died with it: the next start builds it anew
  prepare.confirm_prepared('a')
  assert prepare.read_prepared('a') == b'adapter'
  prepare.write_prepared('b', b'newer')
  assert prepare.read_prepared('a') is None and prepare.read_prepared('b') == b'newer'
  prepare.write_prepared('b', b'newer')
  assert [p.name for p in (tmp_path / 'kept').iterdir()] == ['b']


def test_an_adapter_that_cannot_be_set_aside_is_not_read_again_until_it_worked(monkeypatch, tmp_path):
  """Codex 2026-12-26: on a full or read-only disk modeld would have died with the same file at every start."""
  monkeypatch.setattr(prepare, 'CACHE', tmp_path / 'kept')
  monkeypatch.setattr(prepare, 'IN_PLACE', tmp_path / 'in-place')
  prepare.write_prepared('a', b'adapter')

  def full(*_):
    raise OSError('read-only')
  with monkeypatch.context() as m:
    m.setattr(prepare.os, 'replace', full)
    prepare.try_prepared('a')
    assert (tmp_path / 'kept' / 'a').exists() and prepare.read_prepared('a') is None
    prepare.confirm_prepared('a')
  assert prepare.read_prepared('a') == b'adapter'
  prepare.IN_PLACE.write_text('b')
  assert prepare.read_prepared('a') == b'adapter'  # another one
  prepare.IN_PLACE.write_text('a')
  assert prepare.read_prepared('a') is None and prepare.write_prepared('a', b'newer') and prepare.read_prepared('a') == b'newer'


def test_an_adapter_built_anew_is_set_aside_too_where_the_old_one_could_not_be(monkeypatch, tmp_path):
  """Codex 2026-12-26: what blocked the first one was still there, so the new file was in use without anyone keeping track of it."""
  monkeypatch.setattr(prepare, 'CACHE', tmp_path / 'kept')
  monkeypatch.setattr(prepare, 'IN_PLACE', tmp_path / 'in-place')
  prepare.write_prepared('a', b'adapter')
  (tmp_path / 'kept' / prepare.TRYING).mkdir()
  prepare.try_prepared('a')
  assert prepare.read_prepared('a') is None
  assert prepare.write_prepared('a', b'newer') and prepare.read_prepared('a') == b'newer'
  prepare.try_prepared('a')
  assert prepare.read_prepared('a') is None
  prepare.confirm_prepared('a')
  assert prepare.read_prepared('a') == b'newer'


@pytest.mark.parametrize('damage', [lambda b: b[:-1], lambda b: b[:20], lambda b: b'', lambda b: b[:40] + b'x' + b[41:]])
def test_damaged_adapter_is_built_again(monkeypatch, tmp_path, damage):
  monkeypatch.setattr(prepare, 'CACHE', tmp_path)
  prepare.write_prepared('a', bytes(100))
  (tmp_path / 'a').write_bytes(damage((tmp_path / 'a').read_bytes()))
  assert prepare.read_prepared('a') is None


def test_oversized_adapter_is_not_read(monkeypatch, tmp_path):
  monkeypatch.setattr(prepare, 'CACHE', tmp_path)
  prepare.write_prepared('a', bytes(100))
  monkeypatch.setattr(prepare, 'CACHE_MAX_BYTES', 50)
  assert prepare.read_prepared('a') is None


def fake_versions(monkeypatch, root, os_version='20'):
  (root / 'engine').mkdir(parents=True, exist_ok=True)
  (root / '__init__.py').write_text('')
  monkeypatch.setitem(sys.modules, 'tinygrad', NS(__file__=str(root / '__init__.py')))
  monkeypatch.setitem(sys.modules, 'openpilot.system.hardware',
                      NS(HARDWARE=NS(get_device_type=lambda: 'mici', get_os_version=lambda: os_version)))


def test_key_follows_everything_the_adapter_depends_on(monkeypatch, tmp_path):
  fake_versions(monkeypatch, tmp_path)
  (tmp_path / 'engine' / 'jit.py').write_text('a')
  first = prepare.cache_key(1344, 760)
  assert prepare.cache_key(1344, 760) == first and prepare.cache_key(1928, 1208) != first
  (tmp_path / 'engine' / 'jit.py').write_text('b')
  changed = prepare.cache_key(1344, 760)
  assert changed != first
  fake_versions(monkeypatch, tmp_path, os_version='21')
  assert prepare.cache_key(1344, 760) != changed


def test_kept_adapter_needs_no_compiler(monkeypatch, tmp_path):
  fake_versions(monkeypatch, tmp_path / 'tinygrad')
  monkeypatch.setattr(prepare, 'CACHE', tmp_path / 'kept')
  if hasattr(prepare.os, 'sched_setscheduler'):
    monkeypatch.setattr(prepare.os, 'sched_setscheduler', lambda *a: None)
    monkeypatch.setattr(prepare.os, 'sched_setaffinity', lambda *a: None)
  key = prepare.cache_key(1344, 760)
  prepare.write_prepared(key, b'adapter')
  monkeypatch.setattr(prepare.subprocess, 'Popen', lambda *a, **k: pytest.fail('compiled a kept adapter'))
  worker = prepare.WarpPreparation(1344, 760)
  assert worker.future.result(2)[0] == b'adapter' and worker.kept == key
  worker.thread.join(2)
  while not worker.set_aside():
    worker.trial.join(2)
  assert prepare.read_prepared(key) is None and (tmp_path / 'kept' / prepare.TRYING).exists() and worker.set_aside()


def test_working_kept_adapter_is_confirmed_once(monkeypatch):
  m = joining_model(monkeypatch)
  m.warp = None
  future = Future()
  future.set_result((b'kept', .3))
  aside = [False, True]
  m.preparation = NS(future=future, kept='key', set_aside=lambda: aside.pop(0))
  monkeypatch.setattr(model, 'Warp', lambda *a, **k: lambda *a: None)
  confirmed, done = [], threading.Event()
  monkeypatch.setattr(model, 'confirm_prepared', lambda key: (confirmed.append(key), done.set()))
  client = Future()
  monkeypatch.setattr(model, 'ClientConnection', lambda: NS(future=client))
  assert m.run({}, {}, {}, False) == 'local' and m.warp is None  # its file is not set aside yet
  assert m.run({}, {}, {}, False) == 'local' and not confirmed and m.warp_kept == 'key'
  client.set_result(NS(spec=model.SPEC, close=lambda: None, infer=lambda *a, **k: model.np.ones(model.SPEC.output_nelem, model.np.float32)))
  inputs = {'desire_pulse': model.np.zeros(8), 'traffic_convention': [1, 0], 'action_t': [.2, .3]}
  assert m.run({}, {}, inputs, False) == 'external'
  assert done.wait(2) and confirmed == ['key'] and m.warp_kept is None
  assert m.run({}, {}, inputs, False) == 'external' and confirmed == ['key']


def test_adapter_is_built_when_its_key_cannot_be_read(monkeypatch, tmp_path):
  monkeypatch.setattr(prepare, 'CACHE', tmp_path / 'kept')
  if hasattr(prepare.os, 'sched_setscheduler'):
    monkeypatch.setattr(prepare.os, 'sched_setscheduler', lambda *a: None)
    monkeypatch.setattr(prepare.os, 'sched_setaffinity', lambda *a: None)

  def unreadable(*a):
    raise OSError('no version')
  monkeypatch.setattr(prepare, 'cache_key', unreadable)

  class Process:
    returncode = 0
    def __init__(self, args, **kwargs):
      Path(args[-1]).write_bytes(b'executable')
    def poll(self):
      return 0
  monkeypatch.setattr(prepare.subprocess, 'Popen', Process)
  worker = prepare.WarpPreparation(1344, 760)
  assert worker.future.result(2)[0] == b'executable' and worker.kept is None and worker.set_aside() and worker.trial is None
  worker.thread.join(2)
  assert not (tmp_path / 'kept').exists()


def test_modeld_does_not_use_the_adapter_before_it_is_set_aside(monkeypatch):
  moved = threading.Event()
  monkeypatch.setattr(prepare, 'leave_realtime', lambda: None)
  monkeypatch.setattr(prepare, 'try_prepared', lambda key: moved.wait(2))
  worker = object.__new__(prepare.WarpPreparation)
  worker.kept, worker.trial = 'key', None
  assert not worker.set_aside() and not worker.set_aside()
  moved.set()
  worker.trial.join(2)
  assert worker.set_aside()


def test_the_disk_is_not_touched_with_modelds_priority(monkeypatch):
  order = []
  monkeypatch.setattr(prepare, 'leave_realtime', lambda: order.append('left'))
  prepare.background(order.append, 'file').join(2)
  assert order == ['left', 'file']


def test_adapter_that_cannot_be_kept_is_used_all_the_same(monkeypatch, tmp_path):
  monkeypatch.setattr(prepare, 'CACHE', tmp_path / 'missing' / 'kept')
  assert not prepare.write_prepared('a', b'adapter')
