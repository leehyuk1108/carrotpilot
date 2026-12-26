#!/usr/bin/python3 -IB
"""Jetson only. Replace our own programs as one step, and put the old ones back unless the comma confirms.

The comma sends one bundle (tools/jetlink/jetson_release.py) and this file with it. Everything is checked before anything
changes. Then the old files are kept, a timer and a boot unit are armed, and the new files take their places. Only a new
login of the comma, with the changed services still running, makes the change permanent. When the change also decides how
a start goes (the USB direction, SSH, the server's unit), that login has to follow a real restart of the Jetson.

The way back never depends on a file that the update replaces: it runs from its own copy, rescue.py. Before anything
changes, that copy has to restore a small model of this Jetson's kept files.

Never touched: SSH keys and settings, the maintenance login, models, engines, kernel, firmware and the boot files.
"""
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import select
import shutil
import socket
import subprocess
import sys
import tarfile
import tempfile
import time
import uuid

FORMAT = 1
HOME = '/opt/hl-jetson'
AGENT, STATE = HOME + '/update.py', HOME + '/state.json'
RESCUE = HOME + '/rescue.py'  # The program that applies an update, kept to undo it. Never part of a bundle.
INCOMING, PREVIOUS, TRASH, DRILL = HOME + '/incoming', HOME + '/previous', HOME + '/trash', HOME + '/drill'
UNCONFIRMED = HOME + '/unconfirmed'  # Survives a power cut. The next boot then restores before our services start.
SYSTEMD = '/etc/systemd/system/'
SSH, ROLE, SERVER, CLUSTER = 'hl-jetson-usb.service', 'hl-usbc-role.service', 'jetlink-server.service', 'hl-cluster.service'
BOOT_UNDO, TRIAL = 'hl-jetson-update-recover.service', 'hl-jetson-update-trial'
CLUSTER_TREE, SERVER_ROOT, CURRENT = '/opt/hl-cluster', '/opt/jetlink/', '/opt/jetlink/current'
WIRING = '/opt/hl-jetson-usb'
POLICY_SHA = '20e228319e787d85ffd6e86695bcaf76e270b96fd166024b685fc8b90721997f'
CONFIRMED = HOME + '/confirmed'  # The last confirmed update, for a comma that did not hear the answer.
PENDING = Path('/run/hl-jetson-update-pending')
LOCK = Path('/run/hl-jetson-update.lock')
UNDO, UNDO_AFTER = 'hl-jetson-update-undo', 240
TRIAL_AFTER = 300  # Seconds after the trial start.
SETTLED = {SERVER: 20}  # The model server fails late: it first loads TensorRT.
COMMA_HOST, LISTEN = WIRING + '/comma-host', ('192.168.55.1', 5599)  # Where a comma as the USB host looks for the server.
ROOM = 64 << 20  # Free space for the small files while everything is swapped.
SHARED = (CLUSTER_TREE + '/tools/jetlink/usbc_host.py', CLUSTER_TREE + '/tools/jetlink/jetson_v3/acc_role.py')
VERSION = r'[0-9][0-9A-Za-z.-]{2,60}'
# What a bundle may write. The keys, the SSH settings and the comma-host choice live beside these files on purpose.
FILES = re.compile(r'/opt/hl-jetson-usb/(host\.py|network|link_mode\.py)|/opt/hl-jetson/(update\.py|grow)|/etc/jetlink/server\.env'
                   r'|/etc/systemd/system/(hl-(jetson-usb|usbc-role|cluster|cluster-xorg|grow)|jetlink-server)\.service(\.d/[a-z-]+\.conf)?'
                   r'|/etc/tmpfiles\.d/hl-cluster\.conf|/etc/udev/rules\.d/73-hl-cluster\.rules')
LINKS = re.compile(r'/etc/systemd/system/multi-user\.target\.wants/(hl-(jetson-usb|usbc-role|cluster|grow)|jetlink-server)\.service|/opt/jetlink/current')
REQUIRED = {AGENT, WIRING + '/host.py', WIRING + '/network', WIRING + '/link_mode.py', '/etc/jetlink/server.env',
            *(SYSTEMD + unit for unit in (SSH, ROLE, SERVER)), *(SYSTEMD + 'multi-user.target.wants/' + unit for unit in (SSH, ROLE, SERVER)), CURRENT}
# These act at a start of the Jetson, so only a start can prove them. The USB-C role is not even tried before: it would cut the cable.
STARTS = re.compile(r'/opt/hl-jetson-usb/.*|/opt/hl-jetson/grow|'
                    r'/etc/systemd/system/(multi-user\.target\.wants/.*|(hl-jetson-usb|hl-usbc-role|hl-grow|jetlink-server)\.service(\.d/.*)?)|'
                    + '|'.join(map(re.escape, SHARED)))
# Restarted when one of these changes.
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
  if missing := REQUIRED - set(value['files']) - set(value['links']):
    raise ValueError('Missing in the bundle: ' + min(missing))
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


def staged(files, identity):
  """What "stage" unpacked, if it is still exactly that. The comma names the bundle that it sent."""
  path = files.at(INCOMING + '/release.json')
  if not path.is_file() or digest(path) != identity:
    raise ValueError('Another bundle is waiting here')
  release = check_release(json.loads(path.read_bytes()))
  rows = {'f' + name: row for name, row in release['files'].items()}
  for index, tree in enumerate(sorted(release['trees'])):
    rows.update({f't{index}/{name}': row for name, row in release['trees'][tree].items()})
  for name, (mode, sha) in rows.items():
    target = files.at(INCOMING) / name
    if digest(target) != sha or target.stat().st_mode & 0o777 != mode:
      raise ValueError('Damaged after it arrived: ' + name)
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
  state = {key: release[key] for key in ('format', 'components', 'server_version', 'commit', 'files', 'links')}
  tree = release['trees'].get(CLUSTER_TREE, {})
  state['shared'] = {path: tree[name] for path in SHARED if (name := path.removeprefix(CLUSTER_TREE + '/')) in tree}
  files.put(STATE, json.dumps(state))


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


def drill(files):
  """Asked of the rescue program itself, before anything changes: restore the kept files in a small model of this Jetson."""
  files.drop(DRILL)
  model = Files(files.folder(DRILL))
  shutil.copytree(files.at(PREVIOUS), model.at(PREVIOUS), symlinks=True)
  journal = model.json(PREVIOUS + '/journal.json')
  for path, (index, existed) in journal['trees'].items():
    model.put(path + '/new', 'new')
    if existed:
      model.put(f'{PREVIOUS}/t{index}/old', path)
  for path in journal['files']:
    model.put(path, 'new')
  for path in journal['links']:
    model.link(path, 'new')
  model.put(UNCONFIRMED, json.dumps({'id': journal['id'], 'start': True, 'tried': 'drill', 'units': []}))
  boot(model)
  wrong = [path for path, (_, existed) in journal['trees'].items()
           if model.at(path + '/new').exists() or existed != model.at(path).exists() or existed and model.at(path + '/old').read_text() != path]
  for path, mode in journal['files'].items():
    target, source = model.at(path), files.at(path)  # Still the old ones: nothing has changed yet.
    if mode is None and target.exists() or mode is not None and (digest(target), target.stat().st_mode & 0o777) != (digest(source), mode):
      wrong.append(path)
  wrong += [path for path, target in journal['links'].items() if (os.readlink(model.at(path)) if model.at(path).is_symlink() else None) != target]
  if wrong or model.at(UNCONFIRMED).exists():
    raise ValueError('The way back does not work: ' + ', '.join(wrong[:3]))
  files.drop(DRILL)
  return {'restored': journal['id']}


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


def differences(files, release):
  """Paths that this update changes: compared with the live files, so that an identical update restarts nothing."""
  different = {path for path, (mode, sha) in release['files'].items()
               if not files.at(path).is_file() or digest(files.at(path)) != sha or files.at(path).stat().st_mode & 0o777 != mode}
  different |= {path for path, target in release['links'].items() if not files.at(path).is_symlink() or os.readlink(files.at(path)) != target}
  old = files.json(STATE) or {}
  different |= {path for kind, known in (('files', FILES), ('links', LINKS)) for path in set(old.get(kind, {})) - set(release[kind]) if known.fullmatch(path)}
  for path, content in release['trees'].items():
    kind = tree_kind(path)
    # A server is only sent when it is needed. The display program always comes along.
    if kind == 'server' or not old or old['components'].get(kind) != release['components'][kind]:
      different.add(path)
    for shared in SHARED:
      row = content.get(shared.removeprefix(path + '/'))
      if row and (not files.at(shared).is_file() or digest(files.at(shared)) != row[1] or files.at(shared).stat().st_mode & 0o777 != row[0]):
        different.add(shared)
  return different


def changed(different, release):
  """The services that run something else afterwards."""
  found = {unit for unit, paths in RESTART.items()
           if any(path in different or path.startswith(SYSTEMD) and any(d.startswith(path + '.d/') for d in different) for path in paths)}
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
ExecStart=/usr/bin/python3 -IB {RESCUE} boot
[Install]
WantedBy=multi-user.target
"""  # If it fails, the Jetson still starts: it may be reachable, and the timer below starts it again.


def trial_units():
  """The time limit of a trial start. A unit of its own, because a timer that was set before the restart is gone."""
  return {SYSTEMD + TRIAL + '.timer': f"""[Unit]
Description=Give up a new version that the comma does not confirm
ConditionPathExists={UNCONFIRMED}
After={BOOT_UNDO}
[Timer]
OnBootSec={TRIAL_AFTER}
AccuracySec=1s
[Install]
WantedBy=timers.target
""", SYSTEMD + TRIAL + '.service': f"""[Unit]
Description=Restore our programs after an unconfirmed update
[Service]
Type=oneshot
ExecStart=/usr/bin/python3 -IB {RESCUE} again
Restart=on-failure
RestartSec=10
"""}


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
  if marker(files):
    found.append('unconfirmed')
  return found


def later(seconds, *command, unit=None):
  run('systemd-run', '--collect', *(['--unit', unit, '-p', 'Restart=on-failure', '-p', 'RestartSec=10'] if unit else []), f'--on-active={seconds}',
      '--timer-property=AccuracySec=100ms', *command)


def reboot(*how):
  try:
    run('systemctl', 'reboot', *how)
  except (OSError, RuntimeError, subprocess.SubprocessError):
    run('systemctl', 'reboot', '--force')


def this_start(files):
  return files.at('/proc/sys/kernel/random/boot_id').read_text().strip()


def marker(files):
  """The unconfirmed update, or None. A marker that cannot be read still means that the old files must return."""
  if not files.at(UNCONFIRMED).exists():
    return None
  try:
    value = json.loads(files.at(UNCONFIRMED).read_bytes())
    return {'id': str(value['id']), 'start': value['start'] is True, 'tried': str(value['tried'] or ''), 'units': [str(unit) for unit in value['units']]}
  except (OSError, ValueError, KeyError, TypeError):
    return {'id': '', 'start': False, 'tried': '', 'units': []}


def pending():
  try:
    value = json.loads(PENDING.read_bytes())
    return float(value['since']), float(value['until'])
  except (OSError, ValueError, KeyError, TypeError):
    return None


def receive(files, stream):
  """The slow part, while everything keeps running."""
  if found := blockers(files):
    raise ValueError('Not possible on this Jetson now: ' + ', '.join(found))
  stage(stream, files)
  return {'staged': digest(files.at(INCOMING + '/release.json'))}


def discard(files):
  files.drop(INCOMING)
  return {'staged': None}


def room(files):
  if shutil.disk_usage(files.root).free < ROOM:
    raise ValueError('Not enough space')


def apply(files, identity, wanted=lambda: True):
  if found := blockers(files):
    raise ValueError('Not possible on this Jetson now: ' + ', '.join(found))
  release = staged(files, identity)
  room(files)
  if not files.at(SERVER_ROOT + release['server_version']).exists() and SERVER_ROOT + release['server_version'] not in release['trees']:
    raise ValueError('The bundle needs a model server that is not here')
  different = differences(files, release)
  start = any(STARTS.fullmatch(path) for path in different)
  restarts = {SSH, *changed(different, release)}
  # The display program only runs with a display, and a board may never have had a working USB-C role: these two only must not
  # get worse. SSH and the server have to run whatever they did before.
  optional = {unit for unit in (ROLE, CLUSTER) if shown(unit, 'ActiveState')['ActiveState'] != 'active'}
  units = sorted(({SSH, ROLE, SERVER, CLUSTER} if start else restarts) - optional)
  identity = uuid.uuid4().hex
  # Every way back comes first: the program itself, units for the next start, the old files, and a timer for this start.
  ok('systemctl', 'stop', UNDO + '.timer', TRIAL + '.timer')  # Of an earlier update. Nothing waits for them any more.
  files.put(RESCUE, Path(__file__).read_bytes(), 0o755)
  files.put(SYSTEMD + BOOT_UNDO, boot_undo())
  for path, text in trial_units().items():
    files.put(path, text)
  run('systemctl', 'daemon-reload')
  run('systemctl', 'enable', BOOT_UNDO, TRIAL + '.timer')
  snapshot(files, release, identity)
  if json.loads(run('/usr/bin/python3', '-IB', str(files.at(RESCUE)), 'drill')) != {'restored': identity}:
    raise ValueError('The way back does not work')
  if not wanted():
    raise ValueError('Not wanted any more')
  room(files)  # Again, with the old files kept twice until a moment ago.
  note = {'id': identity, 'start': False, 'tried': '', 'units': units}
  try:
    until = time.monotonic() + UNDO_AFTER
    later(UNDO_AFTER, '/usr/bin/python3', '-IB', RESCUE, 'undo', unit=UNDO)
    files.put(UNCONFIRMED, json.dumps(note))
    place(files, release)
    run('systemctl', 'daemon-reload')
    ok('systemd-tmpfiles', '--create', '/etc/tmpfiles.d/hl-cluster.conf')
    ok('udevadm', 'control', '--reload-rules')
    ok('udevadm', 'trigger', '--action=change', '--subsystem-match=usb', '--attr-match=bDeviceClass=09')  # 73-hl-cluster.rules: the hub is there already
    if start:
      files.put(UNCONFIRMED, json.dumps({**note, 'start': True}))  # Complete now, so the next start may try it once.
      later(2, 'systemctl', 'reboot')
    else:
      temporary = PENDING.with_suffix('.new')
      temporary.write_text(json.dumps({'since': time.monotonic(), 'until': until}))
      temporary.replace(PENDING)
      # This ends the present login, so it runs on its own afterwards. SSH restarts in any case: the next login proves it.
      later(2, 'systemctl', 'restart', *units)
  except BaseException:
    recover(files)
    ok('systemctl', 'stop', UNDO + '.timer')
    raise
  files.drop(INCOMING)
  # The time of a trial start counts from that start, so the comma gets another minute for the way there.
  return {'applied': True, 'id': identity, 'undo_after_s': TRIAL_AFTER + 60 if start else UNDO_AFTER, 'restarted': units, 'reboot': start}


def again(files):
  """Five minutes after a start with an unconfirmed update: nobody confirmed the trial, or the repair failed. The programs that
  act at a start may be running, so only another start brings the old ones back. It restores early, before they run."""
  if marker(files) is None:
    return {'restored': False}
  reboot()
  return {'restored': False, 'reboot': True}


def boot(files):
  """Early in every start with an unconfirmed update. A complete one gets this one start, anything else goes back."""
  note = marker(files)
  if note is None:
    return {'restored': False}
  if note['start'] and not note['tried']:
    with contextlib.suppress(OSError):  # Without the note there would be a second try, and a third.
      files.put(UNCONFIRMED, json.dumps({**note, 'tried': this_start(files)}))
      return {'restored': False, 'trying': note['id']}
  for left in (2, 1, 0):
    try:
      return recover(files)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError):
      if not left:
        raise
      time.sleep(2)


def listening(files):
  """In the comma-host wiring the server has to wait where the comma looks for it. The comma sent this program."""
  try:
    rows = [line.split() for line in files.at('/proc/net/tcp').read_text().splitlines()[1:]]
  except OSError:
    return False
  # The kernel prints the address as one little-endian number.
  places = {f'{int.from_bytes(socket.inet_aton(address), "little"):08X}:{LISTEN[1]:04X}' for address in (LISTEN[0], '0.0.0.0')}
  return any(row[1] in places and row[3] == '0A' for row in rows)


def confirm(files, identity):
  """Called over SSH, so the login itself is part of the proof."""
  note = marker(files)
  if note is None and identity and files.at(CONFIRMED).is_file() and files.at(CONFIRMED).read_text() == identity:
    return {'confirmed': True, 'waiting': []}  # The first answer was lost.
  if note is None or not identity or note['id'] != identity:
    raise ValueError('This update is not waiting for a confirmation')
  if note['start'] and not note['tried']:
    return {'confirmed': False, 'waiting': ['reboot']}
  if note['start'] and note['tried'] != this_start(files):  # A later start should have gone back and could not.
    raise ValueError('The trial is over: the old version returns')
  row = (0., TRIAL_AFTER) if note['start'] else pending()
  if row is None:
    raise ValueError('This update is not waiting for a confirmation')
  since, until = row
  waiting = []
  for unit in sorted({SSH, *note['units']}):
    shows = shown(unit, 'ActiveState', 'ActiveEnterTimestampMonotonic')
    # A service that keeps failing is "active" for a moment after each restart.
    if shows['ActiveState'] != 'active' or not since < int(shows['ActiveEnterTimestampMonotonic']) / 1e6 <= time.monotonic() - SETTLED.get(unit, 8):
      waiting.append(unit)
  if SERVER in note['units'] and files.at(COMMA_HOST).exists() and not listening(files):
    waiting.append('listener')  # The server runs, but the comma could not reach it over this cable.
  if time.monotonic() >= until:  # The timer may already wait for the lock.
    raise ValueError('Too late: the old version returns')
  if not waiting:
    files.put(CONFIRMED, identity)  # Worth nothing while the note is there: going back deletes it.
    files.remove(UNCONFIRMED)  # This is the confirmation. Every way back does nothing without the note.
    PENDING.unlink(missing_ok=True)
    ok('systemctl', 'stop', UNDO + '.timer', TRIAL + '.timer')
    clean(files)
  return {'confirmed': not waiting, 'waiting': waiting}


def clean(files):
  """Old model servers: only the running one and the one before it stay."""
  journal = files.json(PREVIOUS + '/journal.json') or {'links': {}}
  keep = {os.readlink(files.at(CURRENT)), journal['links'].get(CURRENT)}
  for folder in files.at(SERVER_ROOT).iterdir():
    if folder.is_dir() and not folder.is_symlink() and re.fullmatch(VERSION, folder.name) and folder.name not in keep:
      files.drop(SERVER_ROOT + folder.name)


def recover(files, restart=lambda: None):
  """The note stays until the old programs are really back. A failure leaves it for the next start."""
  note = marker(files)
  files.remove(CONFIRMED)
  if note and note['start']:  # From here on the files are mixed: the next start must not try them.
    files.put(UNCONFIRMED, json.dumps({**note, 'start': False}))
  journal = restore(files)
  run('systemctl', 'daemon-reload')
  restart()
  files.remove(UNCONFIRMED)
  PENDING.unlink(missing_ok=True)
  return {'restored': True, 'id': journal['id']}


def undo(files):
  """The time is over and nobody confirmed. If this fails, its unit runs it again."""
  note = marker(files)
  if note is None:
    return {'restored': False}
  if note['start']:  # The restart was asked for and never came. It does not get another chance to hang.
    reboot('--force')
    return {'restored': False, 'reboot': True}
  try:
    return recover(files, lambda: run('systemctl', 'restart', *(note['units'] or [SSH, SERVER, CLUSTER]), timeout=200))
  except (OSError, ValueError, RuntimeError, subprocess.SubprocessError):
    reboot()  # Nobody can reach this Jetson now. The next start restores first.
    raise


def status(files):
  state = files.json(STATE)
  drift = []
  if state:
    for path, (mode, sha) in {**state['files'], **state.get('shared', {})}.items():
      if not files.at(path).is_file() or digest(files.at(path)) != sha or files.at(path).stat().st_mode & 0o777 != mode:
        drift.append(path)
    drift += [path for path, target in state['links'].items() if not files.at(path).is_symlink() or os.readlink(files.at(path)) != target]
  binary = files.at(CURRENT + '/bin/jetlink-server')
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
  return {'format': FORMAT, 'model': model, 'image': image.get('version'), 'server': server, 'server_sha': digest(binary) if binary.is_file() else None,
          'components': state and state['components'], 'commit': state and state.get('commit'), 'drift': drift, 'blockers': blockers(files),
          'free': usage.free, 'size': usage.total}


@contextlib.contextmanager
def exclusive():
  """A late confirmation and the undo timer must not both succeed."""
  with LOCK.open('a') as stream:
    fcntl.flock(stream, fcntl.LOCK_EX)
    yield


def permission():
  """The comma looks at the car once more, after everything that takes time."""
  print(json.dumps({'ready': True}), flush=True)
  return bool(select.select([sys.stdin], [], [], 30)[0]) and sys.stdin.readline().strip() == 'go'


def main():
  action, files = sys.argv[1] if len(sys.argv) > 1 else 'status', Files()
  if os.geteuid() != 0:
    raise SystemExit('Run as root')
  if action == 'status' and len(sys.argv) == 2:
    result = status(files)
  elif action == 'stage' and len(sys.argv) == 2:
    with exclusive():
      result = receive(files, sys.stdin.buffer)
  elif action == 'drill' and len(sys.argv) == 2:  # Asked by "apply", which holds the lock.
    result = drill(files)
  elif action == 'apply' and len(sys.argv) == 3:
    with exclusive():
      result = apply(files, sys.argv[2], permission)
  elif action == 'confirm' and len(sys.argv) == 3:
    with exclusive():
      result = confirm(files, sys.argv[2])
  elif action in ('discard', 'undo', 'again', 'boot') and len(sys.argv) == 2:
    with exclusive():
      result = {'discard': discard, 'undo': undo, 'again': again, 'boot': boot}[action](files)
  else:
    raise SystemExit('Expected status, stage, apply ID, discard, confirm ID, undo, again or boot')
  print(json.dumps(result))


if __name__ == '__main__':
  main()
