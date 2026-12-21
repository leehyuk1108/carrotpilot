"""Comma-side, USB-only SSH to a JetLink V3 host. Keep protected V2 enrollment separate."""
import argparse
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
import time

try:
  from . import manage_jetson as management, usb_internet as net
except ImportError:
  import manage_jetson as management
  import usb_internet as net

BOARDS = ('nx', 'nano')
PORT = '2222'
HOLD = Path('/dev/shm/hl-jetson-v3-install.json')
PARKED = Path('/dev/shm/carrot_parked.json')


def offroad():
  try:
    data = management.read_json(PARKED)
    return (isinstance(data, dict) and data['allowed'] is True and data['started'] is False
            and data['ignition'] is False and 0 <= time.monotonic() - data['t'] < 2)
  except (OSError, KeyError, TypeError, ValueError):
    return False


def installing():
  try:
    value = management.read_json(HOLD)
    return isinstance(value, dict) and 0 <= time.monotonic() - value['since'] < 3600 and offroad()
  except (OSError, KeyError, ValueError, TypeError):
    return False


def directory(state, board):
  if board not in BOARDS:
    raise ValueError('Expected nx or nano')
  if (state / 'v3').is_symlink() or (state / 'v3' / board).is_symlink():
    raise ValueError('Unexpected V3 state symlink')
  return state / 'v3' / board


def enrolled(state):
  return any((directory(state, b) / 'config.json').is_file() for b in BOARDS)


def check_mode():
  path = Path('/data/jetlink-transport')
  if os.getenv('JETLINK_TRANSPORT', path.read_text().strip() if path.exists() else 'auto') != 'auto':
    raise ValueError('V3 USB management requires auto transport. Preserve any custom mode and switch offroad before pairing.')


def request(state, board):
  check_mode()
  key = management.init_key(directory(state, board))
  return {'format': 1, 'board': board, 'comma': key}


def identity(value, board):
  if (not isinstance(value, dict) or value.get('format') != 1 or value.get('board') != board
      or not re.fullmatch('[a-z_][a-z0-9_-]{0,30}', str(value.get('user', ''))) or value.get('user') == 'root'):
    raise ValueError('Invalid Jetson identity')
  key = management.public_key(value['host'])
  if management.fingerprint(key) != value.get('fingerprint'):
    raise ValueError('Jetson host fingerprint mismatch')
  return value['user'], key


def direct(usb, host):
  net.interface(usb)
  net.peer_address(host)
  routes = json.loads(net.run(['ip', '-j', '-4', 'route', 'get', host]))
  if (len(routes) != 1 or routes[0].get('dev') != usb or routes[0].get('prefsrc') != net.GATEWAY or 'gateway' in routes[0]):
    raise ValueError('SSH requires the direct comma USB route')


def command(folder, user, host, *, pin=None):
  opts = management.ssh_options(folder)
  if pin is not None:
    opts[opts.index('UserKnownHostsFile=' + str(folder / 'known_hosts'))] = 'UserKnownHostsFile=' + str(pin)
  return ['ssh', *opts, '-b', net.GATEWAY, '-p', PORT, '-o', 'PasswordAuthentication=no',
          '-o', 'KbdInteractiveAuthentication=no', '-o', 'PreferredAuthentications=publickey', user + '@' + net.peer_address(host)]


def locate(folder, user, usb, peers, pin=None):
  # During ACC boot, a canceled DHCP request can leave a stale peer alongside the
  # Jetson's point-to-point profile. Keep the same direct route and pinned-key checks.
  for host in sorted(peers, key=lambda ip: ip != '192.168.60.2'):
    try:
      direct(usb, host)
      cmd = command(folder, user, host, pin=pin)
      # Only the probe detaches stdin. The following command may need the
      # original pipe for a file upload or a remote script.
      if management.run([cmd[0], '-n', *cmd[1:], 'id -un'], timeout=6).strip() == user:
        return host, cmd
    except (RuntimeError, ValueError, OSError, subprocess.SubprocessError):
      continue
  raise ConnectionError('No pinned Jetson V3 on the USB cable. Check auto mode, DHCP, power and host fingerprint.')


def connect(state, board=None, cable=None):
  usb, peers = cable or net.cable()
  for name in (board,) if board else BOARDS:
    folder = directory(state, name)
    config = management.read_json(folder / 'config.json')
    if config is None:
      continue
    user, key = identity(config, name)
    if (folder / 'known_hosts').read_text().strip() != management.ALIAS + ' ' + key:
      raise ValueError('V3 host key changed')
    try:
      return locate(folder, user, usb, peers)
    except ConnectionError:
      continue
  raise ConnectionError('No enrolled Jetson V3 on USB')


def pair(state, board, receipt):
  check_mode()
  folder = directory(state, board)
  user, key = identity(receipt, board)
  if receipt.get('comma') != management.fingerprint(management.init_key(folder)):
    raise ValueError('USB receipt belongs to a different comma')
  if (folder / 'config.json').exists() and management.read_json(folder / 'config.json') != receipt:
    raise ValueError('This board already has a different identity. The original pairing was preserved.')
  known = folder / 'known_hosts'
  line = management.ALIAS + ' ' + key + '\n'
  if known.is_symlink() or (known.exists() and known.read_text() != line):
    raise ValueError('Refusing to replace a saved host key')
  with tempfile.NamedTemporaryFile(mode='w', dir=folder, delete=False) as f:
    temporary = Path(f.name)
    f.write(line)
  try:
    host, _ = locate(folder, user, *net.cable(), pin=temporary)
    os.replace(temporary, known)
    management.private_json(folder / 'config.json', receipt)
  finally:
    temporary.unlink(missing_ok=True)
  return host


def peer_network(cmd, dns):
  # Only a fixed, root-owned route helper has permission to run without a password.
  result = subprocess.run([*cmd, 'sudo -n /opt/hl-jetson-usb/network'], text=True, capture_output=True, timeout=55,
                          input=json.dumps({'gateway': net.GATEWAY, 'dns': dns, 'epoch': int(time.time())}))  # noqa: TID251 - Unix clock
  if result.returncode:
    raise RuntimeError('Jetson USB network setup failed')
  return json.loads(result.stdout)


def status(state):
  host, cmd = connect(state)
  name = management.run([*cmd, 'hostname']).strip()
  return {'connected': True, 'hostname': name, 'user': cmd[-1].split('@')[0], 'host': host, 'transport': 'USB V3'}


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('board', choices=BOARDS)
  parser.add_argument('action', choices=['key', 'pair', 'shell', 'run', 'internet-on', 'internet-off', 'status', 'runtime', 'hold', 'resume', 'mirror'])
  parser.add_argument('args', nargs=argparse.REMAINDER)
  args = parser.parse_args()
  state = management.STATE
  if args.action == 'mirror':
    origin = sys.stdin.read(256).strip()
    if not re.fullmatch(r'https://[a-z0-9-]+\.[a-z0-9-]+\.ts\.net:18771', origin):
      raise ValueError('Expected a private Tailscale HTTPS origin')
    directory(state, args.board)
    path = state / 'v3' / 'mirror'
    if path.is_symlink() or (path.exists() and path.read_text().strip() != origin):
      raise ValueError('Existing model mirror differs')
    path.write_text(origin + '\n')
    return
  if args.action == 'key':
    print(json.dumps(request(state, args.board)))
    return
  if args.action == 'resume':
    HOLD.unlink(missing_ok=True)
    return
  if args.action == 'hold':
    check_mode()
    if not offroad():
      raise ValueError('Turn ignition off before USB-only installation')
    management.private_json(HOLD, {'since': time.monotonic()})
    print('Ready for installation. Connect USB with ignition off. Bulk discovery resumes after resume or 60 min.')
    return
  if args.action == 'pair':
    print('USB SSH verified:', pair(state, args.board, json.loads(sys.stdin.read(4096))))
    return
  folder = directory(state, args.board)
  if args.action == 'internet-off':
    (folder / 'internet.enabled').unlink(missing_ok=True)
    return
  host, cmd = connect(state, args.board)
  if args.action == 'internet-on':
    (folder / 'internet.enabled').touch(mode=0o600)
    print('USB Internet sharing requested. The comma manager starts the routing service.')
    return
  if args.action == 'status':
    print('USB SSH', host, '·', args.board)
    cmd.append('hostname; systemctl is-active hl-jetson-usb jetlink-server; df -h /mnt/data/jetlink')
  elif args.action == 'shell':
    cmd.insert(1, '-t')
  elif args.action == 'runtime':
    if not offroad():
      raise ValueError('Turn ignition off for installation')
    cmd.insert(1, '-t')
    cmd.append('sudo /usr/bin/python3 -I /opt/hl-jetson-usb/install.py runtime')
  else:
    if not args.args:
      parser.error('run requires a command')
    cmd.append(shlex.join(args.args))
  os.execvp('ssh', cmd)


if __name__ == '__main__':
  main()
