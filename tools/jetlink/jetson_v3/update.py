#!/usr/bin/python3 -IB
"""Jetson only. Replace our own programs as one step, and put the old ones back unless the comma confirms.

The comma sends one bundle (tools/jetlink/jetson_release.py) and this file with it. Everything is checked before anything
changes. Then the old files are kept, a timer and a boot unit are armed, and the new files take their places. Only a new
login through the restarted SSH service, with every restarted service still running, makes the change permanent.

Never touched: SSH keys and settings, the maintenance login, models, engines, kernel, firmware and the boot files.
"""
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import time
import uuid

FORMAT = 1
HOME = '/opt/hl-jetson'
AGENT, STATE = HOME + '/update.py', HOME + '/state.json'
INCOMING, PREVIOUS, TRASH = HOME + '/incoming', HOME + '/previous', HOME + '/trash'
UNCONFIRMED = HOME + '/unconfirmed'  # Survives a power cut. The next boot then restores before our services start.
SYSTEMD = '/etc/systemd/system/'
SSH, ROLE, SERVER, CLUSTER = 'hl-jetson-usb.service', 'hl-usbc-role.service', 'jetlink-server.service', 'hl-cluster.service'
BOOT_UNDO = 'hl-jetson-update-recover.service'
CLUSTER_TREE, SERVER_ROOT, CURRENT = '/opt/hl-cluster', '/opt/jetlink/', '/opt/jetlink/current'
WIRING = '/opt/hl-jetson-usb'
POLICY_SHA = '20e228319e787d85ffd6e86695bcaf76e270b96fd166024b685fc8b90721997f'
PENDING, CONFIRMED = Path('/run/hl-jetson-update-pending'), Path('/run/hl-jetson-update-confirmed')
LOCK = Path('/run/hl-jetson-update.lock')
UNDO, UNDO_AFTER, SETTLED = 'hl-jetson-update-undo', 240, 8
VERSION = r'[0-9][0-9A-Za-z.-]{2,60}'
# What a bundle may write. The keys, the SSH settings and the comma-host choice live beside these files on purpose.
FILES = re.compile(r'/opt/hl-jetson-usb/(host\.py|network|link_mode\.py)|/opt/hl-jetson/(update\.py|grow)|/etc/jetlink/server\.env'
                   r'|/etc/systemd/system/(hl-(jetson-usb|usbc-role|cluster|cluster-xorg|grow)|jetlink-server)\.service(\.d/[a-z-]+\.conf)?'
                   r'|/etc/tmpfiles\.d/hl-cluster\.conf|/etc/udev/rules\.d/73-hl-cluster\.rules')
LINKS = re.compile(r'/etc/systemd/system/multi-user\.target\.wants/(hl-(jetson-usb|usbc-role|cluster|grow)|jetlink-server)\.service|/opt/jetlink/current')
# Restarted when one of these changes. The USB-C role only acts at a boot: a change now would cut the cable.
RESTART = {SSH: (WIRING + '/host.py', WIRING + '/network', SYSTEMD + SSH),
           SERVER: (SYSTEMD + SERVER, '/etc/jetlink/server.env', CURRENT),
           CLUSTER: (SYSTEMD + CLUSTER, SYSTEMD + 'hl-cluster-xorg.service', '/etc/tmpfiles.d/hl-cluster.conf', CLUSTER_TREE)}


def run(*args, timeout=60):
  result = subprocess.run(args, text=True, capture_output=True, timeout=timeout)
  if result.returncode:
    raise RuntimeError(f'{args[0]} failed: {(result.stderr or result.stdout).strip()[-400:]}')
  return result.stdout.strip()


def ok(*args):
  try:
    return subprocess.run(args, capture_output=True, timeout=60).returncode == 0
  except (OSError, subprocess.SubprocessError):
    return False


def shown(unit, *names):
  return dict(line.split('=', 1) for line in run('systemctl', 'show', unit, *(x for name in names for x in ('-p', name))).splitlines())


def sync(folder):
  descriptor = os.open(folder, os.O_RDONLY)
  try:
    os.fsync(descriptor)
  finally:
    os.close(descriptor)


class Files:
  """Every path below one root: the live system, or an image that is being built."""

  def __init__(self, root='/'):
    self.root = Path(root)

  def at(self, path):
    if not path.startswith('/') or '..' in path.split('/'):
      raise ValueError('Expected an absolute path')
    return self.root / path[1:]

  def folder(self, path):
    """Create parents. A link on the way could lead outside of the image, or anywhere at all."""
    current = self.root
    for part in path.split('/')[1:]:
      current = current / part
      if current.is_symlink():
        raise ValueError('Unexpected link: ' + str(current))
      if not current.exists():
        current.mkdir(mode=0o755)
        current.chmod(0o755)
        sync(current.parent)
    return current

  def put(self, path, data, mode=0o644):
    folder = self.folder(path.rpartition('/')[0])
    target = self.at(path)
    if target.is_symlink() or target.is_dir():
      raise ValueError('Unexpected link or folder: ' + path)
    with tempfile.NamedTemporaryFile(dir=folder, delete=False) as stream:
      stream.write(data if isinstance(data, bytes) else data.encode())
      os.fchmod(stream.fileno(), mode)
      stream.flush()
      os.fsync(stream.fileno())
    os.replace(stream.name, target)
    sync(folder)

  def link(self, path, target):
    folder = self.folder(path.rpartition('/')[0])
    temporary = folder / ('.' + uuid.uuid4().hex)
    temporary.symlink_to(target)
    if self.at(path).is_dir() and not self.at(path).is_symlink():
      temporary.unlink()
      raise ValueError('Unexpected folder: ' + path)
    os.replace(temporary, self.at(path))
    sync(folder)

  def remove(self, path):
    target = self.at(path)
    if target.is_symlink() or target.exists():
      target.unlink()
      sync(target.parent)

  def move(self, source, target):
    self.folder(target.rpartition('/')[0])
    os.rename(self.at(source), self.at(target))
    sync(self.at(source).parent)
    sync(self.at(target).parent)

  def drop(self, path):
    """Out of the way at once, deleted afterwards: an interrupted deletion leaves nothing half there."""
    if self.at(path).exists():
      self.move(path, f'{TRASH}/{uuid.uuid4().hex}')
    self.empty_trash()

  def empty_trash(self):
    shutil.rmtree(self.at(TRASH), ignore_errors=True)

  def json(self, path):
    try:
      return json.loads(self.at(path).read_text())
    except FileNotFoundError:
      return None


def digest(path):
  value = hashlib.sha256()
  with open(path, 'rb') as stream:
    while block := stream.read(1 << 20):
      value.update(block)
  return value.hexdigest()


# ---- The bundle

def tree_kind(path):
  if path == CLUSTER_TREE:
    return 'cluster'
  if re.fullmatch(re.escape(SERVER_ROOT) + VERSION, path) and path != CURRENT:
    return 'server'
  raise ValueError('Unexpected folder in the bundle: ' + path)


def check_release(value):
  """A bundle can only name what this program is allowed to write."""
  if not isinstance(value, dict) or value.get('format') != FORMAT:
    raise ValueError('This bundle needs a newer updater')
  if set(value['components']) != {'base', 'cluster', 'server'} or not re.fullmatch(VERSION, value['server_version']):
    raise ValueError('Invalid bundle')
  for path, (mode, sha) in value['files'].items():
    if not FILES.fullmatch(path) or mode not in (0o644, 0o755) or not re.fullmatch('[0-9a-f]{64}', sha):
      raise ValueError('Unexpected file in the bundle: ' + path)
  for path, target in value['links'].items():
    expected = value['server_version'] if path == CURRENT else '../' + path.rpartition('/')[2]
    if not LINKS.fullmatch(path) or target != expected:
      raise ValueError('Unexpected link in the bundle: ' + path)
  for path, files in value['trees'].items():
    if tree_kind(path) == 'server' and path != SERVER_ROOT + value['server_version']:
      raise ValueError('Unexpected server folder')
    for name, (mode, sha) in files.items():
      if (mode not in (0o644, 0o755) or not re.fullmatch('[0-9a-f]{64}', sha) or name.startswith('/') or '\0' in name
          or {'', '.', '..'} & set(name.split('/'))):
        raise ValueError('Unexpected file in the bundle: ' + name)
  return value


def stage(stream, files):
  """Unpack beside the live files and verify every byte. Nothing in use changes."""
  files.drop(INCOMING)
  incoming = files.folder(INCOMING)
  with tarfile.open(fileobj=stream, mode='r|') as bundle:
    first = bundle.next()
    if first is None or first.name != 'release.json' or not first.isfile() or first.size > 4 << 20:
      raise ValueError('Not a Jetson bundle')
    release = check_release(json.loads(bundle.extractfile(first).read()))
    expected = {'f' + path: row for path, row in release['files'].items()}
    for index, path in enumerate(sorted(release['trees'])):
      expected.update({f't{index}/{name}': row for name, row in release['trees'][path].items()})
    need = int(release.get('size', 0))
    free = shutil.disk_usage(incoming).free
    if free < need * 2 + (200 << 20):
      raise ValueError('Not enough free space on the Jetson disk')
    while (member := bundle.next()) is not None:  # Iterating would begin with the first entry again.
      row = expected.pop(member.name, None)
      if row is None or not member.isfile():
        raise ValueError('Unexpected entry in the bundle: ' + member.name)
      target = incoming / member.name
      target.parent.mkdir(mode=0o755, parents=True, exist_ok=True)
      value = hashlib.sha256()
      with open(target, 'xb') as output:
        source = bundle.extractfile(member)
        while block := source.read(1 << 20):
          value.update(block)
          output.write(block)
        os.fchmod(output.fileno(), row[0])
      if value.hexdigest() != row[1]:
        raise ValueError('Damaged file in the bundle: ' + member.name)
    if expected:
      raise ValueError('Incomplete bundle')
  files.put(INCOMING + '/release.json', json.dumps(release))
  os.sync()  # Before the rename that makes them live.
  return release


def place(files, release):
  """Put the staged files into their places. The caller has kept the old ones."""
  for index, path in enumerate(sorted(release['trees'])):
    if files.at(path).exists():
      files.move(path, f'{PREVIOUS}/t{index}')
    files.move(f'{INCOMING}/t{index}', path)
  for path, (mode, _) in release['files'].items():
    files.put(path, files.at(INCOMING + '/f' + path).read_bytes(), mode)
  old = files.json(STATE) or {}
  for path in set(old.get('files', {})) - set(release['files']):
    if FILES.fullmatch(path):
      files.remove(path)
  for path in set(old.get('links', {})) - set(release['links']):
    if LINKS.fullmatch(path):
      files.remove(path)
  for path, target in release['links'].items():
    files.link(path, target)
  # The trees are named by their component hashes. Listing two thousand files again would tell nothing more.
  files.put(STATE, json.dumps({key: release[key] for key in ('format', 'components', 'server_version', 'commit', 'files', 'links')}))


def install_offline(root, stream):
  """The image builder uses the same bundle and the same code as an update."""
  files = Files(root)
  if files.root.resolve() == Path('/') or files.json(STATE) is not None:
    raise ValueError('Expected an unpacked image without our programs')
  release = stage(stream, files)
  place(files, release)
  files.drop(INCOMING)
  return release


# ---- Keeping and restoring the old files

def snapshot(files, release, identity):
  files.drop(PREVIOUS)
  files.folder(PREVIOUS)
  old = files.json(STATE) or {}
  journal = {'id': identity, 'files': {}, 'links': {}, 'trees': {}}
  for path in {STATE, *release['files'], *(p for p in old.get('files', {}) if FILES.fullmatch(p))}:
    if path == AGENT:
      continue  # This program stays, whichever way this ends.
    source = files.at(path)
    if source.is_symlink():
      raise ValueError('Unexpected link: ' + path)
    if source.exists():
      files.put(PREVIOUS + '/f' + path, source.read_bytes(), source.stat().st_mode & 0o777)
      journal['files'][path] = source.stat().st_mode & 0o777
    else:
      journal['files'][path] = None
  for path in {*release['links'], *(p for p in old.get('links', {}) if LINKS.fullmatch(p))}:
    source = files.at(path)
    journal['links'][path] = os.readlink(source) if source.is_symlink() else None
    if source.exists() and not source.is_symlink():
      raise ValueError('Expected a link: ' + path)
  for index, path in enumerate(sorted(release['trees'])):
    if files.at(path).is_symlink():
      raise ValueError('Unexpected link: ' + path)
    journal['trees'][path] = [index, files.at(path).exists()]
  files.put(PREVIOUS + '/journal.json', json.dumps(journal))
  return journal


def restore(files):
  """Everything as the journal has it. Safe to interrupt and to repeat."""
  journal = files.json(PREVIOUS + '/journal.json')
  if journal is None:
    raise ValueError('No kept files')
  for path, (index, existed) in journal['trees'].items():
    kept = f'{PREVIOUS}/t{index}'
    if files.at(kept).exists():
      files.drop(path)
      files.move(kept, path)
    elif not existed:
      files.drop(path)
  for path, mode in journal['files'].items():
    if mode is None:
      files.remove(path)
    else:
      files.put(path, files.at(PREVIOUS + '/f' + path).read_bytes(), mode)
  for path, target in journal['links'].items():
    if target is None:
      files.remove(path)
    else:
      files.link(path, target)
  return journal


def changed(files, release):
  """The services that must restart: compared with the live files, so that an identical update restarts nothing."""
  found = set()
  different = {path for path, (mode, sha) in release['files'].items()
               if not files.at(path).is_file() or digest(files.at(path)) != sha or files.at(path).stat().st_mode & 0o777 != mode}
  different |= {path for path, target in release['links'].items() if not files.at(path).is_symlink() or os.readlink(files.at(path)) != target}
  old = files.json(STATE)
  for path in release['trees']:
    kind = tree_kind(path)
    if old is None or old['components'].get(kind) != release['components'][kind]:
      different.add(path)
  for unit, paths in RESTART.items():
    if any(path in different or path.startswith(SYSTEMD) and any(d.startswith(path + '.d/') for d in different) for path in paths):
      found.add(unit)
  if SERVER_ROOT + release['server_version'] in different:
    found.add(SERVER)
  return found


# ---- On the running Jetson

def boot_undo():
  return f"""[Unit]
Description=Restore our programs after an interrupted update
ConditionPathExists={UNCONFIRMED}
DefaultDependencies=no
After=local-fs.target
Before={SSH} {ROLE} {SERVER} {CLUSTER}
[Service]
Type=oneshot
ExecStart=/usr/bin/python3 -IB {AGENT} recover
[Install]
WantedBy=multi-user.target
"""


def blockers(files):
  """Reasons for not starting an update at all."""
  found = []
  release = files.at('/etc/nv_tegra_release')
  try:
    if not re.match(r'^# R36 \(release\), REVISION: 4\.', release.read_text()):
      found.append('platform')
  except OSError:
    found.append('platform')
  if files.at('/etc/carrot-jetlink-protected.json').exists() or files.at('/run/carrot-storage.json').exists():
    found.append('protected')
  policy = files.at(WIRING + '/usbc_policy.py')
  if not policy.is_file() or digest(policy) != POLICY_SHA:
    found.append('policy')
  own = files.at(WIRING + '/sshd_config')
  if not own.is_file() or '@192.168.55.100' not in own.read_text():
    found.append('wiring')  # link_mode.py first teaches SSH both cable directions.
  if files.at(WIRING + '/comma-host-unconfirmed').exists():
    found.append('wiring-unconfirmed')
  if files.at(UNCONFIRMED).exists():
    found.append('unconfirmed')
  return found


def later(seconds, *command, unit=None):
  run('systemd-run', '--collect', *(['--unit', unit] if unit else []), f'--on-active={seconds}', '--timer-property=AccuracySec=100ms', *command)


def apply(files, stream):
  found = blockers(files)
  if found:
    raise ValueError('Not possible on this Jetson now: ' + ', '.join(found))
  release = stage(stream, files)
  if not files.at(SERVER_ROOT + release['server_version']).exists() and SERVER_ROOT + release['server_version'] not in release['trees']:
    raise ValueError('The bundle needs a model server that is not here')
  restarts = changed(files, release)
  running = [unit for unit in restarts if unit == SSH or ok('systemctl', 'is-active', '--quiet', unit)]
  identity = uuid.uuid4().hex
  # Both ways back come first: this program, a unit for the next boot, and then a timer for this one.
  files.put(AGENT, Path(__file__).read_bytes(), 0o755)
  files.put(SYSTEMD + BOOT_UNDO, boot_undo())
  run('systemctl', 'daemon-reload')
  run('systemctl', 'enable', BOOT_UNDO)
  snapshot(files, release, identity)
  CONFIRMED.unlink(missing_ok=True)
  try:
    files.put(UNCONFIRMED, identity + '\n')
    later(UNDO_AFTER, '/usr/bin/python3', '-IB', AGENT, 'undo', unit=UNDO)
    place(files, release)
    run('systemctl', 'daemon-reload')
    ok('systemd-tmpfiles', '--create', '/etc/tmpfiles.d/hl-cluster.conf')
    ok('udevadm', 'control', '--reload-rules')
    PENDING.write_text(json.dumps({'since': time.monotonic(), 'units': sorted({SSH, *running})}))
    # This ends the present login, so it runs on its own afterwards. SSH restarts in any case: the next login proves it.
    later(2, 'systemctl', 'restart', *sorted({SSH, *running}))
  except BaseException:
    recover(files)
    ok('systemctl', 'stop', UNDO + '.timer')
    raise
  files.drop(INCOMING)
  return {'applied': True, 'id': identity, 'undo_after_s': UNDO_AFTER, 'restarted': sorted({SSH, *running})}


def confirm(files, identity):
  """Called over SSH, so the login itself is part of the proof."""
  marker = files.at(UNCONFIRMED)
  if not marker.exists() and CONFIRMED.exists() and CONFIRMED.read_text() == identity:
    return {'confirmed': True, 'waiting': []}  # The first answer was lost.
  if not marker.exists() or not PENDING.exists() or marker.read_text().strip() != identity:
    raise ValueError('This update is not waiting for a confirmation')
  pending, now, waiting = json.loads(PENDING.read_text()), time.monotonic(), []
  for unit in pending['units']:
    row = shown(unit, 'ActiveState', 'ActiveEnterTimestampMonotonic')
    # A service that keeps failing is "active" for a moment after each restart.
    if row['ActiveState'] != 'active' or not pending['since'] < int(row['ActiveEnterTimestampMonotonic']) / 1e6 <= now - SETTLED:
      waiting.append(unit)
  if not waiting:
    CONFIRMED.write_text(identity)
    files.remove(UNCONFIRMED)  # This is the confirmation. Both ways back do nothing without the file.
    PENDING.unlink()
    ok('systemctl', 'stop', UNDO + '.timer')
    clean(files)
  return {'confirmed': not waiting, 'waiting': waiting}


def clean(files):
  """Old model servers: only the running one and the one before it stay."""
  journal = files.json(PREVIOUS + '/journal.json') or {'links': {}}
  keep = {os.readlink(files.at(CURRENT)), journal['links'].get(CURRENT)}
  for folder in files.at(SERVER_ROOT).iterdir():
    if folder.is_dir() and not folder.is_symlink() and re.fullmatch(VERSION, folder.name) and folder.name not in keep:
      files.drop(SERVER_ROOT + folder.name)


def recover(files):
  """Also runs early in the boot, before the services that it restores."""
  journal = restore(files)
  ok('systemctl', 'daemon-reload')
  files.remove(UNCONFIRMED)
  PENDING.unlink(missing_ok=True)
  return {'restored': True, 'id': journal['id']}


def undo(files):
  """The timer of an unconfirmed update."""
  if not files.at(UNCONFIRMED).exists():
    return {'restored': False}
  units = json.loads(PENDING.read_text())['units'] if PENDING.exists() else [SSH, SERVER, CLUSTER]
  result = recover(files)
  run('systemctl', 'restart', *units, timeout=200)
  return result


def status(files):
  state = files.json(STATE)
  drift = []
  if state:
    for path, (_, sha) in state['files'].items():
      if path != AGENT and (not files.at(path).is_file() or digest(files.at(path)) != sha):
        drift.append(path)
  try:
    server = os.readlink(files.at(CURRENT))
  except OSError:
    server = None
  try:
    model = files.at('/proc/device-tree/model').read_text().strip('\0')
  except OSError:
    model = ''
  image = files.json('/etc/hl-jetson-image.json') or {}
  usage = shutil.disk_usage(files.root)
  return {'format': FORMAT, 'model': model, 'image': image.get('version'), 'server': server, 'components': state and state['components'],
          'commit': state and state.get('commit'), 'drift': drift, 'blockers': blockers(files), 'free': usage.free, 'size': usage.total}


@contextlib.contextmanager
def exclusive():
  """A late confirmation and the undo timer must not both succeed."""
  with LOCK.open('a') as stream:
    fcntl.flock(stream, fcntl.LOCK_EX)
    yield


def main():
  action, files = sys.argv[1] if len(sys.argv) > 1 else 'status', Files()
  if os.geteuid() != 0:
    raise SystemExit('Run as root')
  if action == 'status' and len(sys.argv) == 2:
    result = status(files)
  elif action == 'apply' and len(sys.argv) == 2:
    with exclusive():
      result = apply(files, sys.stdin.buffer)
  elif action == 'confirm' and len(sys.argv) == 3:
    with exclusive():
      result = confirm(files, sys.argv[2])
  elif action in ('undo', 'recover') and len(sys.argv) == 2:
    with exclusive():
      result = {'undo': undo, 'recover': recover}[action](files)
  else:
    raise SystemExit('Expected status, apply, confirm ID, undo or recover')
  print(json.dumps(result))


if __name__ == '__main__':
  main()
