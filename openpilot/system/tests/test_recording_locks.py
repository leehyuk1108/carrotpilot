import ast
import os
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.system.loggerd import boot_cleanup
from openpilot.system.loggerd.boot_cleanup import clear_recording_locks


@pytest.fixture
def recording(tmp_path):
  root = tmp_path / 'realdata'
  segment = root / '0000132d--28a64d65ef--3'
  segment.mkdir(parents=True)
  shm = tmp_path / 'shm'
  shm.mkdir()
  return root, segment, shm


def test_only_logger_markers_are_cleared(recording):
  root, segment, shm = recording
  locks = ['rlog.lock', 'fcamera.hevc.lock', 'ecamera.hevc.lock', 'dcamera.hevc.lock', 'qcamera.ts.lock']
  for name in locks:
    (segment / name).touch()
  keep = ['rlog.zst', 'qlog.zst', 'fcamera.hevc', 'ecamera.hevc', 'dcamera.hevc', 'qcamera.ts', 'other.lock']
  for name in keep:
    (segment / name).write_bytes(b'keep')
  for name in ['boot', 'crash', '0000132d--28a64d65ef--3.backup', 'other']:
    (root / name).mkdir()
    (root / name / 'rlog.lock').touch()
  legacy = root / '2024-01-02--03-04-05--12'
  legacy.mkdir()
  (legacy / 'rlog.lock').touch()
  assert clear_recording_locks(root, shm) == 6
  assert not (legacy / 'rlog.lock').exists()
  assert {p.name: p.read_bytes() for p in segment.iterdir()} == dict.fromkeys(keep, b'keep')
  assert len(list(root.glob('*/rlog.lock'))) == 4


def test_restart_does_not_touch_new_recordings(recording):
  root, segment, shm = recording
  assert clear_recording_locks(root, shm) == 0
  live = segment / 'rlog.lock'
  live.touch()
  os.utime(live, (1, 1))
  assert clear_recording_locks(root, shm) == 0
  assert live.exists()
  next_boot = shm.parent / 'new-shm'
  next_boot.mkdir()
  assert clear_recording_locks(root, next_boot) == 1


def test_an_old_drive_does_not_become_the_latest_one(recording, monkeypatch):
  # The cloud takes the segment folders with the newest times for the last drive, and removing a file renews that time.
  from openpilot.system import wayon_cloud_uploader as cloud
  root, segment, shm = recording
  latest = root / '0000132e--28a64d65ef--0'
  latest.mkdir()
  now = time.time()  # noqa: TID251 -- file times are wall-clock time
  for folder, age in ((segment, 40 * 86400), (latest, 600)):
    for name in ('qlog.zst', 'rlog.lock', 'qcamera.ts.lock'):
      (folder / name).write_bytes(b'x')
      os.utime(folder / name, (now - age, now - age))
    os.utime(folder, (now - age, now - age))
  monkeypatch.setattr(cloud.Paths, 'log_root', lambda: str(root))
  before = {folder: folder.stat().st_mtime_ns for folder in (segment, latest)}
  assert clear_recording_locks(root, shm) == 4
  assert {folder: folder.stat().st_mtime_ns for folder in before} == before
  assert [group['route_name'] for group in cloud.recent_route_groups(86400)] == ['0000132e--28a64d65ef']


def test_one_folder_that_fails_does_not_stop_the_rest(recording, monkeypatch, capsys):
  root, segment, shm = recording
  other = root / '0000132d--28a64d65ef--4'
  other.mkdir()
  for folder in (segment, other):
    (folder / 'rlog.lock').touch()
  unlink = os.unlink

  def refuse(path):
    if str(segment) + os.sep in str(path):
      raise OSError('read-only')
    unlink(path)

  monkeypatch.setattr(boot_cleanup.os, 'unlink', refuse)
  assert clear_recording_locks(root, shm) == 1
  assert (segment / 'rlog.lock').exists() and not (other / 'rlog.lock').exists()
  assert segment.name in capsys.readouterr().out


@pytest.mark.skipif(os.name != 'posix', reason='device filesystem')
def test_no_symlinks_or_special_files(recording, tmp_path):
  root, segment, shm = recording
  outside = tmp_path / 'outside'
  outside.mkdir()
  lock = outside / 'rlog.lock'
  lock.touch()
  (root / '0000132d--28a64d65ef--4').symlink_to(outside, target_is_directory=True)
  (segment / 'rlog.lock').symlink_to(lock)
  (segment / 'ecamera.hevc.lock').mkdir()
  os.mkfifo(segment / 'fcamera.hevc.lock')
  if hasattr(os, 'setxattr'):     # not on a Mac
    os.setxattr(segment, 'user.preserve', b'1')
  (segment / 'qcamera.ts.lock').touch()
  assert clear_recording_locks(root, shm) == 1
  assert lock.exists() and (segment / 'rlog.lock').is_symlink()
  if hasattr(os, 'getxattr'):
    assert os.getxattr(segment, 'user.preserve') == b'1'
  assert (segment / 'ecamera.hevc.lock').is_dir() and (segment / 'fcamera.hevc.lock').is_fifo()


@pytest.mark.parametrize('device,prepare,fail', [(True, False, False), (False, False, False), (True, True, False), (True, False, True)])
def test_manager_cleans_before_workers_without_blocking_startup(recording, monkeypatch, device, prepare, fail):
  # Exercise main up to the worker launch without importing device hardware.
  root, segment, shm = recording
  (segment / 'rlog.lock').touch()
  if fail:
    shm.rmdir()
  if prepare:
    monkeypatch.setenv('PREPAREONLY', '1')
  else:
    monkeypatch.delenv('PREPAREONLY', raising=False)
  source = Path(__file__).parents[1] / 'manager/manager.py'
  main = next(n for n in ast.parse(source.read_text(encoding='utf8')).body if isinstance(n, ast.FunctionDef) and n.name == 'main')
  init = main.body[0]
  assert isinstance(init, ast.Try) and 'release_boot_lock()' in ast.unparse(init.finalbody)
  at_release, errors = [], []
  env = {
    'os': os, 'AGNOS': device, 'manager_init': lambda: None, 'write_supported_cars_files': lambda: None,
    'release_boot_lock': lambda: at_release.append((segment / 'rlog.lock').exists()),
    'clear_recording_locks': clear_recording_locks,
    'Paths': SimpleNamespace(log_root=lambda: root, shm_path=lambda: shm),
    'cloudlog': SimpleNamespace(info=lambda msg: None, exception=errors.append),
  }
  exec(compile(ast.Module([init], type_ignores=[]), str(source), 'exec'), env)
  assert at_release == [not device or prepare or fail]
  assert bool(errors) == fail
