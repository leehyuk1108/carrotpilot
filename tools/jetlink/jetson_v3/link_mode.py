#!/usr/bin/python3 -IB
"""Jetson only. Let a V3 server also serve a comma that is the USB host.

  jetson-host (default)  every service runs its original command, and the server opens the comma's gadget
  comma-host             from the next start: dual-role USB-C at boot, and the server also listens on Jetson Linux's
                         stock USB network, for the comma alone

"install" adds the choice, not the change. It undoes itself unless the comma logs in again through the restarted SSH
service and confirms. SSH answers on both cable directions either way. No kernel, firmware, gadget or model file changes.
"""
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import socket
import subprocess
import sys
import tempfile
import time
import uuid

ROOT = Path('/opt/hl-jetson-usb')
FLAG = ROOT / 'comma-host'
BACKUP = ROOT / 'before-comma-host'  # Before the first installation: "uninstall" returns there.
ATTEMPT = ROOT / 'before-last-install'  # Just before the latest one: a failed attempt returns there.
UNCONFIRMED = ROOT / 'comma-host-unconfirmed'  # Survives a power cut. The next boot then restores before SSH starts.
SYSTEMD = Path('/etc/systemd/system')
SERVER, ROLE, SSH = 'jetlink-server.service', 'hl-usbc-role.service', 'hl-jetson-usb.service'
SERVER_DROP = SYSTEMD / (SERVER + '.d') / 'zz-hl-comma-host.conf'
ROLE_DROP = SYSTEMD / (ROLE + '.d') / 'zz-hl-comma-host.conf'
POLICY_SHA = '20e228319e787d85ffd6e86695bcaf76e270b96fd166024b685fc8b90721997f'
BINARY = '/opt/jetlink/current/bin/jetlink-server'
ADDRESS, PORT, BRIDGE = '192.168.55.1', '5599', 'l4tbr0'
COMMA, COMMA_HOST = '192.168.60.1', '192.168.55.100'
COMMENT = 'hl-jetlink-usb-only'
NONLOCAL = Path('/proc/sys/net/ipv4/ip_nonlocal_bind')
LISTEN = ['--listen', '--host', ADDRESS, '--port', PORT]
# Gone after a reboot, exactly like the firewall rules and the sysctl that they describe.
SAVED_NONLOCAL = Path('/run/hl-comma-host-nonlocal')
PENDING = Path('/run/hl-comma-host-pending')
CONFIRMED = Path('/run/hl-comma-host-confirmed')
LOCK = Path('/run/hl-comma-host.lock')
EXTRA = Path('/run/hl-comma-host.env')
UNDO, UNDO_AFTER, SETTLED = 'hl-comma-host-undo', 240, 8
BOOT_UNDO = SYSTEMD / 'hl-comma-host-recover.service'
FILES = ('sshd_config', 'authorized_keys', 'recovery_keys', 'host.py', 'network', 'link_mode.py')


def run(*args, timeout=30):
  result = subprocess.run(args, text=True, capture_output=True, timeout=timeout)
  if result.returncode:
    raise RuntimeError(f'{args[0]} failed: {(result.stderr or result.stdout).strip()[-400:]}')
  return result.stdout.strip()


def ok(*args):
  try:
    return subprocess.run(args, capture_output=True, timeout=30).returncode == 0
  except (OSError, subprocess.SubprocessError):
    return False


def shown(unit, *names):
  return dict(line.split('=', 1) for line in run('systemctl', 'show', unit, *(x for name in names for x in ('-p', name))).splitlines())


def exec_start(texts):
  """The effective single ExecStart of a unit and its drop-ins, in systemd's order."""
  commands = []
  for text in texts:
    section = ''
    for line in re.sub(r'\\\n[ \t]*', ' ', text).splitlines():
      line = line.strip()
      if line.startswith('['):
        section = line
      elif section == '[Service]' and re.match(r'ExecStart\s*=', line):
        value = line.split('=', 1)[1].strip()
        commands = [*commands, value] if value else []
  if len(commands) != 1:
    raise ValueError('Expected exactly one service command. Nothing was changed.')
  return commands[0]


def original_command(unit, drop):
  """What the unit runs without our drop-in."""
  unit_files = shown(unit, 'FragmentPath', 'DropInPaths')
  if not unit_files['FragmentPath']:
    raise ValueError(f'{unit} is not installed. Nothing was changed.')
  paths = [Path(unit_files['FragmentPath']), *map(Path, unit_files['DropInPaths'].split())]
  return exec_start([path.read_text() for path in paths if path != drop])


def server_command():
  value = original_command(SERVER, SERVER_DROP)
  words = value.split()
  if words[0] != BINARY or '--usb' not in words or {'--listen', '--host', '--port', '--dial'} & set(words):
    raise ValueError('Unexpected server command. Nothing was changed.')
  return value


def role_command():
  value = original_command(ROLE, ROLE_DROP)
  if not value.startswith('/'):  # A systemd prefix such as "-" or "+" would not survive the wrapper.
    raise ValueError('Unexpected USB-C role command. Nothing was changed.')
  return value


def rules():
  """Only the comma's fixed address on the USB bridge. Linux answers for an address on every interface."""
  port = ['INPUT', '-d', ADDRESS + '/32', '-p', 'tcp', '--dport', PORT]
  end = ['-m', 'comment', '--comment', COMMENT, '-j', 'DROP']
  return [[*port, '!', '-i', BRIDGE, *end], ['INPUT', '!', '-s', COMMA_HOST + '/32', *port[1:], *end]]


def unfirewall(backend):
  for rule in rules():
    for _ in range(20):
      if not ok(backend, '-w', '3', '-C', *rule):
        break
      run(backend, '-w', '3', '-D', *rule)


def firewall():
  for backend in ('iptables', 'iptables-legacy'):
    if ok(backend, '-w', '3', '-S', 'INPUT'):
      unfirewall(backend)  # Again at the top, ahead of any rule that accepts the port. The server does not run yet.
      for chain, *rule in rules():
        run(backend, '-w', '3', '-I', chain, '1', *rule)
      if all(ok(backend, '-w', '3', '-C', *rule) for rule in rules()):
        return backend
  raise RuntimeError('No working IPv4 firewall')


def open_listener(attempts=20):
  """Make the server's own bind certain first: it exits, gadget and all, when that bind fails."""
  firewall()
  if not SAVED_NONLOCAL.exists():
    SAVED_NONLOCAL.write_text(NONLOCAL.read_text())
  NONLOCAL.write_text('1\n')  # The bridge gets its address after the server starts.
  for attempt in range(attempts):
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
      probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
      try:
        probe.bind((ADDRESS, int(PORT)))
        probe.listen(1)
        return
      except OSError:
        if attempt == attempts - 1:
          raise
    time.sleep(.5)


def close_listener():
  for backend in ('iptables', 'iptables-legacy'):
    unfirewall(backend)
  if SAVED_NONLOCAL.exists():
    NONLOCAL.write_text(SAVED_NONLOCAL.read_text())
    SAVED_NONLOCAL.unlink()


def never_sleeps(argv):
  # The sleep timer counts seconds without a gadget. Under a comma host there never is one.
  if '--sleep-after' in argv and float(argv[argv.index('--sleep-after') + 1]) != 0:
    raise ValueError('sleep-after needs the gadget')


def prepare(argv, listener=open_listener):
  """The server's ExecStartPre. Without the flag, and after any trouble, the server runs its original command."""
  EXTRA.unlink(missing_ok=True)
  if not FLAG.is_file():
    return
  try:
    never_sleeps(argv)
    listener()
  except Exception as error:
    print('Comma-host link unavailable, serving the gadget only:', error, file=sys.stderr, flush=True)
    with contextlib.suppress(Exception):
      close_listener()  # The server has not started yet.
    return
  EXTRA.write_text(f'HL_LISTEN="{" ".join(LISTEN)}"\n')


def server_drop(command):
  # "+" keeps root for the firewall whatever user and sandbox the server has, "-" keeps the server when this fails.
  # systemd reads the file after ExecStartPre. An unset $HL_LISTEN adds no argument.
  return '\n'.join(['[Service]', f'EnvironmentFile=-{EXTRA}', f'ExecStartPre=-+{wrapper()} prepare {command}',
                    'ExecStart=', f'ExecStart={command} $HL_LISTEN', ''])


def boot_undo():
  return f"""[Unit]
Description=Restore the USB wiring setup after an interrupted installation
ConditionPathExists={UNCONFIRMED}
DefaultDependencies=no
After=local-fs.target
Before={SSH} {ROLE} {SERVER}
[Service]
Type=oneshot
ExecStart={wrapper()} recover
[Install]
WantedBy=multi-user.target
"""


def wrapper():
  return '/usr/bin/python3 -IB ' + str(ROOT / 'link_mode.py')


def dual_role():
  sys.path.insert(0, str(ROOT))
  import usbc_policy as policy
  policy.validate_platform()
  with policy.policy_lock():
    io = policy.SysfsPolicy(policy.wait_ready())
    policy.assert_inference_stopped()
    # Dual role with the sink preference: any host, a hub's port included, makes this Jetson the device.
    policy.apply_policy(io, 'auto')


def role(argv, select=dual_role, execute=os.execv):
  """The USB-C role service's ExecStart. The original command unless the flag is set and works."""
  if not argv or not argv[0].startswith('/'):
    raise SystemExit('Expected the installed role command')
  if FLAG.is_file():
    try:
      select()
      print('USB-C: dual role for a comma host', flush=True)
      return
    except Exception as error:
      print('Dual role unavailable, using the original role:', error, file=sys.stderr, flush=True)
  execute(argv[0], argv)


def sync(folder):
  descriptor = os.open(folder, os.O_RDONLY)
  try:
    os.fsync(descriptor)
  finally:
    os.close(descriptor)


def put(path, data, mode=0o644):
  if path.is_symlink():
    raise ValueError('Unexpected symlink: ' + str(path))
  path.parent.mkdir(mode=0o755, exist_ok=True)
  with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
    temporary = Path(stream.name)
    stream.write(data if isinstance(data, bytes) else data.encode())
    os.fchmod(stream.fileno(), mode)
    stream.flush()
    os.fsync(stream.fileno())
  temporary.replace(path)
  sync(path.parent)


def remove(path):
  if path.exists():
    path.unlink()
    sync(path.parent)


def replaced(text, old, new):
  """Add the second comma address once. Refuse a file that is not the installer's."""
  if new in text:
    return text
  if text.count(old) != 1:
    raise ValueError('Unexpected SSH configuration. Nothing was changed.')
  return text.replace(old, new)


def shared_keys(own, spare):
  """A maintenance SSH service for the owner's computer may hold the same address and port on NVIDIA's USB network.
  Whichever of the two gets it, both the comma and that computer must be let in, each with its own key."""
  def lines(text, source):
    found = [line for line in text.splitlines() if line.strip()]
    if not found or not all(re.fullmatch(r'restrict,pty,from="[0-9./,]+" ssh-ed25519 [A-Za-z0-9+/=]+( .*)?', line) for line in found):
      raise ValueError(f'Unexpected {source}. Nothing was changed.')
    return {line.split()[2]: line for line in found}

  comma, computer = lines(own, 'authorized_keys'), lines(spare, 'recovery_keys')
  both = {key: re.sub('from="[^"]+"', f'from="{COMMA_HOST}"', line) for key, line in comma.items() if key not in computer}
  return ''.join(line + '\n' for line in {**computer, **comma}.values()), ''.join(line + '\n' for line in [*computer.values(), *both.values()])


def ssh_files():
  config = (ROOT / 'sshd_config').read_text()
  match = re.search(r'^AllowUsers ([a-z_][a-z0-9_-]{0,30})@' + re.escape(COMMA) + r'\b', config, re.M)
  if not match:
    raise ValueError('Unexpected SSH configuration. Nothing was changed.')
  user = match[1]
  keys = (ROOT / 'authorized_keys').read_text()
  files = {'sshd_config': replaced(config, f'AllowUsers {user}@{COMMA}\n', f'AllowUsers {user}@{COMMA} {user}@{COMMA_HOST}\n'),
           'authorized_keys': replaced(keys, f'from="{COMMA}"', f'from="{COMMA},{COMMA_HOST}"')}
  recovery = ROOT / 'recovery_config'
  if recovery.exists():
    if f'\nAllowUsers {user}@192.168.55.0/24\n' not in recovery.read_text():
      raise ValueError('Unexpected maintenance SSH configuration. Nothing was changed.')
    files['authorized_keys'], files['recovery_keys'] = shared_keys(files['authorized_keys'], (ROOT / 'recovery_keys').read_text())
  return files


def installed():
  return SERVER_DROP.is_file() and ROLE_DROP.is_file()


def policy_known():
  try:
    return hashlib.sha256((ROOT / 'usbc_policy.py').read_bytes()).hexdigest() == POLICY_SHA
  except OSError:
    return False


def tracked():
  """In the order of restoring. The drop-ins call link_mode.py, so it goes last, whenever the power may fail."""
  return {'server-drop': SERVER_DROP, 'role-drop': ROLE_DROP, 'flag': FLAG, **{name: ROOT / name for name in FILES}}


def untouched():
  return not SERVER_DROP.exists() and not ROLE_DROP.exists()


def complete(folder):
  return (folder / 'complete').exists()


def snapshot(folder):
  remove(folder / 'complete')
  for name, path in tracked().items():
    if path.exists():
      put(folder / name, path.read_bytes(), path.stat().st_mode & 0o777)
    else:
      remove(folder / name)
  put(folder / 'complete', '')


def restore(folder, keep=None):
  """Every file as the snapshot has it, including the ones it did not have. Safe to repeat and to interrupt."""
  if not complete(folder):
    raise ValueError(f'No complete snapshot in {folder}')
  for name, path in tracked().items():
    if (folder / name).exists():
      put(path, (folder / name).read_bytes(), (folder / name).stat().st_mode & 0o777)
    elif path != keep:
      remove(path)


def later(seconds, *command, unit=None):
  # A timer may be a whole minute late by default.
  run('systemd-run', '--collect', *(['--unit', unit] if unit else []), f'--on-active={seconds}', '--timer-property=AccuracySec=100ms', *command)


def restart():
  # Both restarts end this SSH session or the model link, so they run on their own after it.
  later(3, 'systemctl', 'restart', SSH, SERVER)


def install(folder):
  if not policy_known():
    raise ValueError('This Jetson has no validated USB-C role service')
  if UNCONFIRMED.exists():
    raise ValueError('The last installation is not confirmed yet. Wait until the Jetson has restored itself, or restart it.')
  server, usb_role = server_command(), role_command()
  files = ssh_files()
  files['host.py'] = files['network'] = (folder / 'host.py').read_text()
  files['link_mode.py'] = (folder / 'link_mode.py').read_text()
  # sshd must accept the new file before the live one is replaced: SSH is the only way in over USB.
  put(ROOT / 'sshd_config.check', files['sshd_config'])
  try:
    run('/usr/sbin/sshd', '-t', '-f', str(ROOT / 'sshd_config.check'))
  finally:
    remove(ROOT / 'sshd_config.check')
  if not complete(BACKUP):
    snapshot(BACKUP)
  snapshot(ATTEMPT)
  identity = uuid.uuid4().hex
  try:
    put(ROOT / 'link_mode.py', files['link_mode.py'], 0o755)
    # Both ways back are armed before anything that matters changes: a timer for this boot, a unit for the next one.
    # Only a new login through the restarted SSH service disarms them.
    put(BOOT_UNDO, boot_undo())
    run('systemctl', 'daemon-reload')
    run('systemctl', 'enable', BOOT_UNDO.name)
    put(UNCONFIRMED, identity + '\n')
    later(UNDO_AFTER, *wrapper().split(), 'undo', unit=UNDO)
    for name, text in files.items():
      put(ROOT / name, text, 0o755 if name in ('network', 'link_mode.py') else 0o644)
    put(SERVER_DROP, server_drop(server))
    put(ROLE_DROP, f'[Service]\nExecStart=\nExecStart={wrapper()} role {usb_role}\n')
    run('systemctl', 'daemon-reload')
    PENDING.write_text(str(time.monotonic()))
    restart()
  except BaseException:
    recover()
    ok('systemctl', 'stop', UNDO + '.timer')
    raise
  return {'installed': True, 'confirmed': False, 'id': identity, 'undo_after_s': UNDO_AFTER,
          'server': shlex.split(server)[1:], 'direction': direction()}


def confirm(identity):
  """Called over SSH, so the login itself is the proof. It must be the restarted service that let us in."""
  if not UNCONFIRMED.exists() and CONFIRMED.exists() and CONFIRMED.read_text() == identity:
    return {'confirmed': True, 'waiting': []}  # The first answer was lost.
  if not UNCONFIRMED.exists() or not PENDING.exists() or UNCONFIRMED.read_text().strip() != identity:
    raise ValueError('This installation is not waiting for a confirmation')
  since, now, waiting = float(PENDING.read_text()), time.monotonic(), []
  for unit in (SSH, SERVER):
    row = shown(unit, 'ActiveState', 'ActiveEnterTimestampMonotonic')
    # A server that keeps failing is "active" for a moment after each restart.
    if row['ActiveState'] != 'active' or not since < int(row['ActiveEnterTimestampMonotonic']) / 1e6 <= now - SETTLED:
      waiting.append(unit)
  if not waiting:
    CONFIRMED.write_text(identity)
    remove(UNCONFIRMED)  # This is the confirmation. Both ways back do nothing without the file.
    PENDING.unlink()
    ok('systemctl', 'stop', UNDO + '.timer')
  return {'confirmed': not waiting, 'waiting': waiting}


def recover():
  """Also runs early in the boot. The services may still start with the commands that systemd has already read, and
  those need this tool: it goes only after systemd has read the restored ones."""
  first = ROOT / 'link_mode.py' if not (ATTEMPT / 'link_mode.py').exists() else None
  restore(ATTEMPT, keep=first)
  reloaded = ok('systemctl', 'daemon-reload')
  if untouched():
    remove(BACKUP / 'complete')  # Nothing of ours is left, so a later installation starts from what it finds.
  remove(UNCONFIRMED)
  PENDING.unlink(missing_ok=True)
  if first and reloaded:
    remove(first)
  return {'restored': True, 'direction': direction()}


def undo():
  """The timer of an unconfirmed installation."""
  if not UNCONFIRMED.exists():
    return {'restored': False}
  result = recover()
  restart()
  return result


def uninstall():
  if FLAG.is_file():
    raise ValueError('Go back to the direct wiring with jetson-host first: this is the only way in over the present one')
  if not complete(BACKUP) and not untouched():
    raise ValueError('This disk was made with both cable directions. There is no earlier setup to return to.')
  if complete(BACKUP):
    restore(BACKUP)
    remove(BACKUP / 'complete')  # Until here an interrupted uninstall can be repeated.
  ok('systemctl', 'disable', BOOT_UNDO.name)
  for path in (UNCONFIRMED, BOOT_UNDO):
    remove(path)
  for path in (PENDING, CONFIRMED, EXTRA):
    path.unlink(missing_ok=True)
  run('systemctl', 'daemon-reload')
  # Rules for a port that is still open stay until the reboot that also ends them.
  if '--listen' not in server_argv():
    close_listener()
  restart()
  ok('systemctl', 'stop', UNDO + '.timer')
  return {'installed': False}


def direction():
  return 'comma-host' if FLAG.is_file() else 'jetson-host'


def server_argv():
  """The arguments of the running server, or none."""
  try:
    server = shown(SERVER, 'ActiveState', 'MainPID')
    if server['ActiveState'] == 'active' and int(server['MainPID']):
      return Path('/proc', server['MainPID'], 'cmdline').read_text().rstrip('\0').split('\0')
  except (OSError, ValueError, KeyError, RuntimeError):
    pass
  return []


def starts_at_boot(unit):
  row = shown(unit, 'UnitFileState', 'InactiveExitTimestampMonotonic')
  # Something else starts a static unit. That it ran early in this boot is the evidence.
  return row['UnitFileState'] == 'enabled' or (row['UnitFileState'] == 'static' and 0 < int(row['InactiveExitTimestampMonotonic']) < 180e6)


def problems(probe):
  """Everything the next comma-host start depends on. Before the choice, the listener itself is tried, not assumed."""
  found = []
  if not installed():
    found.append('wiring-install has not finished')
  if UNCONFIRMED.exists():
    found.append('the installation is not confirmed')
  if not policy_known():
    found.append('USB-C policy')
  try:
    found += [unit + ' does not start at boot' for unit in ('nv-l4t-usb-device-mode.service', ROLE, SSH, SERVER) if not starts_at_boot(unit)]
    argv = server_argv()
    if not argv or argv[0] != BINARY:
      raise ValueError('not running')
    never_sleeps(argv)
    if probe and '--listen' not in argv:
      try:
        open_listener(attempts=1)
      finally:
        close_listener()
  except Exception as error:
    found.append(f'model server: {error}')
  return found


@contextlib.contextmanager
def exclusive():
  """A late confirmation and the undo timer must not both succeed."""
  with LOCK.open('a') as stream:
    fcntl.flock(stream, fcntl.LOCK_EX)
    yield


def main():
  action = sys.argv[1] if len(sys.argv) > 1 else 'status'
  if action in ('prepare', 'role'):
    {'prepare': prepare, 'role': role}[action](sys.argv[2:])
    return
  if os.geteuid() != 0:
    raise SystemExit('Run as root')
  if action == 'install' and len(sys.argv) == 3:
    with exclusive():
      result = install(Path(sys.argv[2]))
  elif action == 'confirm' and len(sys.argv) == 3:
    with exclusive():
      result = confirm(sys.argv[2])
  elif action in ('undo', 'recover', 'uninstall'):
    with exclusive():
      result = {'undo': undo, 'recover': recover, 'uninstall': uninstall}[action]()
  elif action == 'direction':
    result = {'direction': direction()}
  elif action == 'jetson-host':
    remove(FLAG)  # First and unconditionally: the way back must not depend on any diagnosis.
    result = {'direction': direction()}
  elif action in ('comma-host', 'status'):
    found = problems(action == 'comma-host')
    if action == 'comma-host' and not found:
      put(FLAG, 'comma-host\n')
    result = {'direction': direction(), 'installed': installed(), 'ready': not found, 'problems': found}
  else:
    raise SystemExit('Expected install FOLDER, confirm ID, uninstall, comma-host, jetson-host, direction or status')
  print(json.dumps(result))


if __name__ == '__main__':
  main()
