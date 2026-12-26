"""Long jobs on the comma without the memory limit that AGNOS gives every service."""
import pytest

from openpilot.common import jetson_nap
from tools.jetlink import comma_job, jetson_disk, jetson_release  # noqa: TID251 - top-level JetLink tools


@pytest.fixture
def calls(monkeypatch, tmp_path):
  found = []
  monkeypatch.setattr(comma_job, 'UNITS', tmp_path / 'system')
  monkeypatch.setattr(comma_job.subprocess, 'run', lambda command, **options: found.append((command, options)))
  return found


def test_the_file_that_takes_the_limit_away_is_there_before_the_service(calls, monkeypatch, tmp_path):
  file = tmp_path / 'system/hl-job.service.d/background.conf'  # The name of the one of AGNOS: another one would come before it and lose.
  record = comma_job.subprocess.run
  monkeypatch.setattr(comma_job.subprocess, 'run', lambda command, **options: (record(command, **options), calls.append(file.read_text())))
  for _ in range(2):
    calls.clear()
    comma_job.start('hl-job', 'python3', 'x.py', 'run', properties=('KillMode=mixed',))
    (reset, _), first, (command, options), second = calls
    assert reset == ['systemctl', 'reset-failed', 'hl-job'] and first == second == '[Service]\nMemoryMax=infinity\n'
    assert command[:4] == ['systemd-run', '--unit=hl-job', '--collect', '--slice=app.slice']
    assert command[-4:] == ['--working-directory=/', 'python3', 'x.py', 'run']
    assert command[command.index('KillMode=mixed') - 1] == '-p' and options['check']


def test_both_long_jobs_start_like_that(monkeypatch, tmp_path):
  started = []
  monkeypatch.setattr(comma_job, 'start', lambda unit, *command, **_: started.append((unit, command[2].rsplit('/', 1)[1], command[3])))
  for module in (jetson_disk, jetson_release):
    monkeypatch.setattr(module, 'running', lambda: False)
    monkeypatch.setattr(module, 'STATUS', tmp_path / 'status.json')
  monkeypatch.setattr(jetson_release, 'refusal', lambda: None)
  monkeypatch.setattr(jetson_nap, 'setting', lambda: 0)
  jetson_release.start()
  for name, value in {'load_release': {'version': '1', 'manifest': 'a' * 64}, 'leaving': False, 'car_off': True, 'network': 'wifi',
                      'choose': {'vendor': 'x', 'model': 'y', 'size': 1 << 40}, 'look': [{'name': 'sdz', 'token': 'b' * 32}]}.items():
    monkeypatch.setattr(jetson_disk, name, lambda *_, value=value: value)
  jetson_disk.start({'disk': 'sdz', 'token': 'b' * 32, 'version': '1'})
  assert started == [(jetson_release.UNIT, 'jetson_release.py', 'run'), (jetson_disk.UNIT, 'jetson_disk.py', 'run')]


@pytest.mark.parametrize('limits, expected', [
  ({'system.slice/a.service': '134217728\n', 'system.slice': '536870912\n'}, 134217728),
  ({'system.slice/a.service': 'max\n', 'system.slice': '536870912\n'}, 536870912),
  ({'system.slice/a.service': 'max\n', 'system.slice': 'max\n'}, None), ({}, None)])
def test_the_smallest_limit_on_the_way_up_counts(tmp_path, limits, expected):
  process = tmp_path / 'cgroup'
  process.write_text('1:cpuset,cpu:/\n0::/system.slice/a.service\n')
  for name, value in limits.items():
    (tmp_path / 'fs' / name).mkdir(parents=True, exist_ok=True)
    (tmp_path / 'fs' / name / 'memory.max').write_text(value)
  assert comma_job.limit(process, tmp_path / 'fs') == expected
  process.write_text('0::/\n')
  assert comma_job.limit(process, tmp_path / 'fs') is None and comma_job.limit(tmp_path / 'none', tmp_path / 'fs') is None


@pytest.mark.parametrize('limit, left, expected', [
  (None, 500 << 20, None), (400 << 20, 400 << 20, None), (128 << 20, 2 << 30, 'limit 128 MB'), (None, 399 << 20, 'left 399 MB'), (None, None, 'left unknown')])
def test_what_stands_in_the_way(monkeypatch, limit, left, expected):
  monkeypatch.setattr(comma_job, 'limit', lambda: limit)
  monkeypatch.setattr(comma_job, 'available', lambda: left)
  assert comma_job.lacking(400 << 20) == expected


def test_what_is_left_on_the_comma(tmp_path):
  file = tmp_path / 'meminfo'
  file.write_text('MemTotal:        3703292 kB\nMemFree:          767936 kB\nMemAvailable:    2275164 kB\n')
  assert comma_job.available(file) == 2275164 * 1024 and comma_job.available(tmp_path / 'none') is None
  file.write_text('MemTotal:        3703292 kB\n')
  assert comma_job.available(file) is None
