#!/usr/bin/python3 -IB
"""Jetson only. Let a V3 server also serve a comma that is the USB host.

After "install" both cable directions work without another change:
  jetson-host (default)  the server opens the comma's gadget, exactly as before
  comma-host             the comma opens Jetson Linux's stock USB network and dials the server over TCP
The direction only decides which one an ACC boot tries first. No kernel, firmware, gadget or model file changes.
"""
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

ROOT = Path('/opt/hl-jetson-usb')
FLAG = ROOT / 'comma-host'
BACKUP = ROOT / 'before-comma-host'
SYSTEMD = Path('/etc/systemd/system')
SERVER = 'jetlink-server.service'
SERVER_DROP = SYSTEMD / (SERVER + '.d') / 'zz-hl-comma-host.conf'
ROLE_DROP = SYSTEMD / 'hl-usbc-role.service.d/zz-hl-comma-host.conf'
POLICY_SHA = '20e228319e787d85ffd6e86695bcaf76e270b96fd166024b685fc8b90721997f'
BINARY = '/opt/jetlink/current/bin/jetlink-server'
ADDRESS, PORT, BRIDGE = '192.168.55.1', '5599', 'l4tbr0'
COMMA, COMMA_HOST = '192.168.60.1', '192.168.55.100'
COMMENT = 'hl-jetlink-usb-only'
NONLOCAL = Path('/proc/sys/net/ipv4/ip_nonlocal_bind')
LISTEN = ['--listen', '--host', ADDRESS, '--port', PORT]


def run(*args, timeout=30):
  result = subprocess.run(args, text=True, capture_output=True, timeout=timeout)
  if result.returncode:
    raise RuntimeError(f'{args[0]} failed: {(result.stderr or result.stdout).strip()[-400:]}')
  return result.stdout.strip()


def ok(*args):
  try:
    return subprocess.run(args, capture_output=True, timeout=30).returncode == 0
  except OSError:
    return False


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
    raise ValueError('Expected exactly one server command')
  return commands[0]


def server_command():
  shown = dict(line.split('=', 1) for line in run('systemctl', 'show', SERVER, '-p', 'FragmentPath', '-p', 'DropInPaths').splitlines())
  paths = [Path(shown['FragmentPath']), *map(Path, shown['DropInPaths'].split())]
  value = exec_start([path.read_text() for path in paths if path != SERVER_DROP])
  words = value.split()
  if words[0] != BINARY or '--usb' not in words or {'--listen', '--host', '--port', '--dial'} & set(words):
    raise ValueError('Unexpected server command. Nothing was changed.')
  return value


def firewall():
  """Drop this port on every interface but the USB bridge: Linux answers for an address on all of them."""
  rule = ['INPUT', '-p', 'tcp', '--dport', PORT, '!', '-i', BRIDGE, '-m', 'comment', '--comment', COMMENT, '-j', 'DROP']
  for backend in ('iptables', 'iptables-legacy'):
    if ok(backend, '-w', '3', '-S', 'INPUT'):
      if not ok(backend, '-w', '3', '-C', *rule):
        run(backend, '-w', '3', '-I', *rule)
      if ok(backend, '-w', '3', '-C', *rule):
        return backend
  raise RuntimeError('No working IPv4 firewall')


def serve(argv, prepare=firewall, execute=os.execv, nonlocal_bind=NONLOCAL):
  """systemd's ExecStart. Any trouble here leaves the original USB host server, never a public listener."""
  if not argv or argv[0] != BINARY:
    raise SystemExit('Expected the installed server')
  extra = []
  try:
    # The sleep timer counts seconds without a gadget. Under a comma host there never is one.
    if '--sleep-after' in argv and float(argv[argv.index('--sleep-after') + 1]) != 0:
      raise ValueError('sleep-after needs the gadget')
    prepare()
    # The bridge gets its address later, and the server gives up when its first bind fails.
    nonlocal_bind.write_text('1\n')
    extra = LISTEN
  except Exception as error:
    print('Comma-host link unavailable, serving the gadget only:', error, file=sys.stderr, flush=True)
  execute(argv[0], [*argv, *extra])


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


def replaced(text, old, new):
  """Add the second comma address once. Refuse a file that is not the installer's."""
  if new in text:
    return text
  if text.count(old) != 1:
    raise ValueError('Unexpected SSH configuration. Nothing was changed.')
  return text.replace(old, new)


def ssh_files():
  config = (ROOT / 'sshd_config').read_text()
  match = re.search(r'^AllowUsers ([a-z_][a-z0-9_-]{0,30})@' + re.escape(COMMA) + r'\b', config, re.M)
  if not match:
    raise ValueError('Unexpected SSH configuration. Nothing was changed.')
  user = match[1]
  keys = (ROOT / 'authorized_keys').read_text()
  return {'sshd_config': replaced(config, f'AllowUsers {user}@{COMMA}\n', f'AllowUsers {user}@{COMMA} {user}@{COMMA_HOST}\n'),
          'authorized_keys': replaced(keys, f'from="{COMMA}"', f'from="{COMMA},{COMMA_HOST}"')}


def install(folder):
  import hashlib
  if hashlib.sha256((ROOT / 'usbc_policy.py').read_bytes()).hexdigest() != POLICY_SHA:
    raise ValueError('This Jetson has no validated USB-C role service')
  original = server_command()
  files = ssh_files()
  files['host.py'] = files['network'] = (folder / 'host.py').read_text()
  files['acc_role.py'] = (folder / 'acc_role.py').read_text()
  files['link_mode.py'] = (folder / 'link_mode.py').read_text()
  BACKUP.mkdir(mode=0o700, exist_ok=True)
  for name in files:
    if (ROOT / name).exists() and not (BACKUP / name).exists():
      put(BACKUP / name, (ROOT / name).read_bytes(), (ROOT / name).stat().st_mode & 0o777)
  # sshd must accept the new file before the live one is replaced: SSH is the only way in over USB.
  put(ROOT / 'sshd_config.check', files['sshd_config'])
  run('/usr/sbin/sshd', '-t', '-f', str(ROOT / 'sshd_config.check'))
  (ROOT / 'sshd_config.check').unlink()
  for name, text in files.items():
    put(ROOT / name, text, 0o755 if name in ('network', 'link_mode.py') else 0o644)
  put(SERVER_DROP, '[Service]\nExecStart=\nExecStart=/usr/bin/python3 -IB ' + str(ROOT / 'link_mode.py') + ' serve ' + original + '\n')
  put(ROLE_DROP, '[Service]\nExecStart=\nExecStart=/usr/bin/python3 -IB ' + str(ROOT / 'acc_role.py') + '\n')
  run('systemctl', 'daemon-reload')
  # Both restarts end this SSH session or the model link, so they run on their own after it.
  run('systemd-run', '--collect', '--on-active=3', 'systemctl', 'restart', 'hl-jetson-usb.service', SERVER)
  print(json.dumps({'installed': True, 'server': shlex.split(original)[1:], 'direction': direction()}))


def uninstall():
  for path in (SERVER_DROP, ROLE_DROP, FLAG):
    path.unlink(missing_ok=True)
  for name in ('sshd_config', 'authorized_keys', 'host.py', 'network'):
    if (BACKUP / name).exists():
      put(ROOT / name, (BACKUP / name).read_bytes(), (BACKUP / name).stat().st_mode & 0o777)
  run('systemctl', 'daemon-reload')
  run('systemd-run', '--collect', '--on-active=3', 'systemctl', 'restart', 'hl-jetson-usb.service', SERVER)
  print(json.dumps({'installed': False}))


def direction():
  return 'comma-host' if FLAG.is_file() else 'jetson-host'


def status():
  server = ''
  if ok('systemctl', 'is-active', '--quiet', SERVER):
    server = run('ss', '-Hltn', 'src', f'{ADDRESS}:{PORT}')
  device = ok('systemctl', 'is-enabled', '--quiet', 'nv-l4t-usb-device-mode.service')
  result = {'direction': direction(), 'listening': bool(server), 'usb_device_service': device,
            'installed': SERVER_DROP.is_file() and ROLE_DROP.is_file()}
  result['ready'] = result['listening'] and device and result['installed']
  return result


def main():
  action = sys.argv[1] if len(sys.argv) > 1 else 'status'
  if action == 'serve':
    serve(sys.argv[2:])
    return
  if os.geteuid() != 0:
    raise SystemExit('Run as root')
  if action == 'install' and len(sys.argv) == 3:
    install(Path(sys.argv[2]))
  elif action == 'uninstall':
    uninstall()
  elif action in ('comma-host', 'jetson-host', 'status'):
    result = status()
    if action == 'comma-host' and result['ready']:
      put(FLAG, 'comma-host\n')
    elif action == 'jetson-host':
      FLAG.unlink(missing_ok=True)
    print(json.dumps({**result, 'direction': direction()}))
  else:
    raise SystemExit('Expected install FOLDER, uninstall, comma-host, jetson-host or status')


if __name__ == '__main__':
  main()
