"""Starts a long job as a service of the comma, with the memory that it needs.

AGNOS gives every service at most 128 MB (/usr/lib/systemd/system/service.d/background.conf) and all of them together 512 MB
(system.slice.d). What a service reads and writes counts too. The kernel ends one that needs more at once, and it cannot say why:
making a Jetson SSD always ended like that, right after the SSD was erased.

A file of AGNOS wins against "systemd-run -p MemoryMax=...". Only one with the same name for this one service takes its place, the
way openpilot's own service does it. In app.slice, where openpilot runs, nothing is limited.
"""
from pathlib import Path
import subprocess

UNITS = Path('/run/systemd/system')
CGROUPS = Path('/sys/fs/cgroup')


def start(unit, *command, properties=()):
  folder = UNITS / f'{unit}.service.d'
  folder.mkdir(parents=True, exist_ok=True)
  (folder / 'background.conf').write_text('[Service]\nMemoryMax=infinity\n')
  subprocess.run(['systemctl', 'reset-failed', unit], capture_output=True, timeout=20)
  subprocess.run(['systemd-run', '--unit=' + unit, '--collect', '--slice=app.slice', '-p', 'Nice=10', '-p', 'CPUAffinity=0-3',
                  *(part for value in properties for part in ('-p', value)), '--working-directory=/', *command],
                 check=True, capture_output=True, timeout=60)


def limit(process=Path('/proc/self/cgroup'), root=CGROUPS):
  """The memory in bytes that this process and those that share a group with it may use together. None without a limit."""
  try:
    path = next(line[3:] for line in process.read_text().splitlines() if line.startswith('0::')).strip('/')
  except (OSError, StopIteration):
    return None
  found, group = [], root / path
  while group != root:
    try:
      found.append(int((group / 'memory.max').read_text()))
    except (OSError, ValueError):  # "max", or not counted here
      pass
    group = group.parent
  return min(found, default=None)


def available(meminfo=Path('/proc/meminfo')):
  """What is left on the whole comma, in bytes. None when that is not known."""
  try:
    return next(int(line.split()[1]) << 10 for line in meminfo.read_text().splitlines() if line.startswith('MemAvailable:'))
  except (OSError, StopIteration, ValueError, IndexError):
    return None


def lacking(need):
  """What stands in the way of using this many bytes, for the log. None when they are there. Not knowing it counts as too little."""
  most, left = limit(), available()
  if most is not None and most < need:
    return f'limit {most >> 20} MB'
  if left is None:
    return 'left unknown'
  return f'left {left >> 20} MB' if left < need else None
