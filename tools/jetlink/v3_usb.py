"""Comma-side, USB-only SSH to a JetLink V3 host. Keep protected V2 enrollment separate."""
import argparse
import contextlib
import io
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tarfile
import tempfile
import time

try:
  from . import manage_jetson as management, usb_internet as net
except ImportError:
  import manage_jetson as management
  import usb_internet as net

BOARDS = ('nx', 'nano')  # Paired by hand. A disk made on this comma has a name of its own.
PORT = '2222'
WIRING_FILES = ('link_mode.py', 'host.py')
LINK_MODE = '/opt/hl-jetson-usb/link_mode.py'
HOLD = Path('/dev/shm/hl-jetson-v3-install.json')
PARKED = Path('/dev/shm/carrot_parked.json')


def car():
  """What the manager wrote a moment ago (openpilot/system/manager/parked.py), and nothing while the car may be driving. One look for
  one question: from P to D between two of them, each would be right about another moment."""
  try:
    data = management.read_json(PARKED)
    return data if isinstance(data, dict) and data['allowed'] is True and 0 <= time.monotonic() - data['t'] < 2 else {}
  except (OSError, KeyError, TypeError, ValueError):
    return {}


def ignition_off(data):
  return data.get('started') is False and data.get('ignition') is False


def offroad():
  return ignition_off(car())


def stopped():
  """Ignition off, or held in P and disengaged: a Jetson on ACC power is reachable only with the ignition on."""
  data = car()
  return ignition_off(data) or data.get('parked') is True


def standing(by=None):
  """The same for work that nobody asked for: 'off', 'parked' or None. Without an answer from a panda the ignition reads as off, which
  is right for a comma on a desk with its owner in front of it, and not enough here. by: on the clock of time.monotonic(), and only
  the stop that had begun by then counts. Who drove off and stopped again meanwhile is about to leave, or gets a wait of its own."""
  data = car()
  if by is not None and not (isinstance(data.get('since'), (int, float)) and data['since'] <= by):
    return None
  if ignition_off(data):
    return 'off' if data.get('ignition_heard') is True else None
  return 'parked' if data.get('parked') is True else None


def installing():
  try:
    value = management.read_json(HOLD)
    return isinstance(value, dict) and 0 <= time.monotonic() - value['since'] < 3600 and offroad()
  except (OSError, KeyError, ValueError, TypeError):
    return False


ERASED = 'erased'  # jetson_disk.py wrote over this disk.


def names(state):
  """Every Jetson that this comma may know: the two paired by hand, then the disks made here, the newest first and erased ones last."""
  def order(path):
    erased = (path / ERASED).exists()
    return erased, -(path / ERASED if erased else path).stat().st_mtime, path.name

  disks = [path for path in (state / 'v3').glob('disk-*') if net.DISK.fullmatch(path.name) and path.is_dir() and not path.is_symlink()]
  return (*BOARDS, *(path.name for path in sorted(disks, key=order)))


def directory(state, board):
  if board not in BOARDS and not net.DISK.fullmatch(board):
    raise ValueError('Expected nx, nano or a disk made on this comma')
  if (state / 'v3').is_symlink() or (state / 'v3' / board).is_symlink():
    raise ValueError('Unexpected V3 state symlink')
  return state / 'v3' / board


def enrolled(state):
  return any((directory(state, b) / 'config.json').is_file() for b in names(state))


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
  if (len(routes) != 1 or routes[0].get('dev') != usb or routes[0].get('prefsrc') != net.gateway_for(host) or 'gateway' in routes[0]):
    raise ValueError('SSH requires the direct comma USB route')


def command(folder, user, host, *, pin=None):
  opts = management.ssh_options(folder)
  if pin is not None:
    opts[opts.index('UserKnownHostsFile=' + str(folder / 'known_hosts'))] = 'UserKnownHostsFile=' + str(pin)
  return ['ssh', *opts, '-b', net.gateway_for(host), '-p', PORT, '-o', 'PasswordAuthentication=no',
          '-o', 'KbdInteractiveAuthentication=no', '-o', 'PreferredAuthentications=publickey', user + '@' + net.peer_address(host)]


def nearest(peers):
  return sorted(peers, key=lambda ip: ip != '192.168.60.2')


def locate(folder, user, usb, peers, pin=None):
  # During ACC boot, a canceled DHCP request can leave a stale peer alongside the
  # Jetson's point-to-point profile. Keep the same direct route and pinned-key checks.
  for host in nearest(peers):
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


def connect(state, board=None, cable=None, recover=False):
  if not any((directory(state, name) / 'config.json').is_file() for name in ((board,) if board else names(state))):
    raise ConnectionError('No enrolled Jetson V3')  # Looking for one may configure an interface.
  for link in [cable] if cable else net.links(recover):
    try:
      return login(state, board, *link)
    except ConnectionError as error:
      failure = error
  raise failure


def login(state, board, usb, peers):
  broken, boards = None, []
  for name in (board,) if board else names(state):
    folder = directory(state, name)
    try:
      config = management.read_json(folder / 'config.json')
      if config is None:
        continue
      user, key = identity(config, name)
      if (folder / 'known_hosts').read_text().strip() != management.ALIAS + ' ' + key:
        raise ValueError('V3 host key changed')
    except (OSError, KeyError, ValueError, AttributeError, TypeError) as error:
      broken = broken or error  # One damaged registration must not hide the other Jetsons.
      continue
    boards.append((folder, user))
  if broken and not boards:
    raise broken
  for host in nearest(peers):  # Each of them at one address first: an address that is no longer used takes 4 s.
    for folder, user in boards:
      try:
        found = locate(folder, user, usb, [host])
      except ConnectionError:
        continue
      with contextlib.suppress(OSError):
        (folder / ERASED).unlink(missing_ok=True)  # It was a copy that was erased. This one is alive.
      return found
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
  gateway = net.gateway_for(cmd[-1].rpartition('@')[2])
  result = subprocess.run([*cmd, 'sudo -n /opt/hl-jetson-usb/network'], text=True, capture_output=True, timeout=55,
                          input=json.dumps({'gateway': gateway, 'dns': dns, 'epoch': int(time.time())}))  # noqa: TID251 - Unix clock
  if result.returncode:
    raise RuntimeError('Jetson USB network setup failed')
  return json.loads(result.stdout)


def status(state):
  host, cmd = connect(state)
  name = management.run([*cmd, 'hostname']).strip()
  return {'connected': True, 'hostname': name, 'user': cmd[-1].split('@')[0], 'host': host,
          'transport': 'USB V3 · comma host' if host == net.host_link.JETSON else 'USB V3'}


def as_root(cmd, *args, timeout=60):
  """One fixed tool with fixed arguments. A Jetson that asks for a password needs a terminal and its owner."""
  result = subprocess.run([*cmd, 'sudo -n /usr/bin/python3 -IB ' + shlex.join(args)], text=True, capture_output=True, timeout=timeout)
  if result.returncode:
    raise RuntimeError('Jetson: ' + (result.stderr or result.stdout).strip()[-400:])
  return json.loads(result.stdout)


def install_wiring(state, board, connect=connect, clock=time.monotonic, sleep=time.sleep):
  """Teach a paired Jetson both cable directions. Its direction does not change. Without the confirmation from a
  second login through the restarted SSH service, the Jetson puts everything back by itself."""
  _, cmd = connect(state, board, recover=True)
  folder = Path(__file__).with_name('jetson_v3')
  packed = io.BytesIO()
  with tarfile.open(fileobj=packed, mode='w') as bundle:
    for name in WIRING_FILES:
      bundle.add(folder / name, arcname=name)
  result = subprocess.run([*cmd, 'd=$(mktemp -d) && tar -x -C "$d" && echo "$d"'], input=packed.getvalue(), capture_output=True, timeout=60)
  remote = result.stdout.decode().strip()
  if result.returncode or not re.fullmatch(r'/tmp/tmp\.[A-Za-z0-9]+', remote):
    raise RuntimeError('Copying to the Jetson failed. Nothing was changed.')
  try:
    if not stopped():  # Copying takes a while. The next step restarts the model server.
      raise ValueError('The car left P or openpilot engaged. Nothing was changed.')
    installed = as_root(cmd, remote + '/link_mode.py', 'install', remote)
  finally:
    subprocess.run([*cmd, 'rm -rf -- ' + remote], capture_output=True, timeout=30)
  print('Installed. The Jetson restarts its SSH and model services now. Checking the new login...', flush=True)
  deadline = clock() + installed['undo_after_s'] - 30
  answer = None
  sleep(12)
  while clock() < deadline:
    try:
      _, cmd = connect(state, board, recover=True)
      answer = as_root(cmd, LINK_MODE, 'confirm', installed['id'])  # Repeating it after a lost reply is harmless.
      if answer['confirmed'] is True:
        return
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
      answer = error
    sleep(4)
  print('An unconfirmed Jetson restores its previous setup by itself, at the latest when it starts again.', file=sys.stderr)
  raise RuntimeError(f'No confirmation ({answer}). Check it with "status" in a minute, before anything else.')


def set_wiring(state, board, direction):
  """Choose the direction of the next start on both devices. A live link does not change.

  A refused or failed change leaves both as they were. Returns False when only the comma could be changed back."""
  if not stopped():
    raise ValueError('Turn ignition off, or hold in P with openpilot disengaged, before changing the USB wiring')
  host = net.host_link
  before = host.stored() == host.MODE  # A custom mode is refused before the Jetson hears anything.
  if direction == 'jetson-host':
    save_wiring(False)
    try:
      _, cmd = connect(state, board, recover=True)
      return as_root(cmd, LINK_MODE, 'jetson-host').get('direction') == 'jetson-host'
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
      print('Jetson not changed:', error, file=sys.stderr)
      return False  # The comma can always go back alone.
  _, cmd = connect(state, board, recover=True)
  jetson_before = as_root(cmd, LINK_MODE, 'direction')['direction']
  try:
    result = as_root(cmd, LINK_MODE, 'comma-host')
    if result.get('ready') is not True or result.get('direction') != 'comma-host':
      raise ValueError('The Jetson is not ready for the comma-host wiring: ' + '; '.join(result.get('problems', [])))
    save_wiring(True)
  except BaseException:
    try:
      if jetson_before == 'jetson-host':  # A lost reply may still have changed it.
        as_root(cmd, LINK_MODE, 'jetson-host')
      save_wiring(before)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
      print(f'The two devices may disagree now ({error}). Run jetson-host again before the next start.', file=sys.stderr)
    raise
  return True


def save_wiring(comma_host):
  """What the file says afterwards decides: a late error may come after the change itself."""
  try:
    net.host_link.select(comma_host)
  except OSError:
    if (net.host_link.stored() == net.host_link.MODE) != comma_host:
      raise


def display_on_jetson(params=Path('/data/params/d')):
  try:
    return (params / 'ClusterHud').read_text().strip() == '1' and (params / 'ClusterHudOutput').read_text().strip() == '1'
  except OSError:
    return False


def board_name(value):
  if value not in BOARDS and not net.DISK.fullmatch(value):
    raise argparse.ArgumentTypeError('expected nx, nano or disk-xxxxxxxx')
  return value


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('board', type=board_name)
  parser.add_argument('action', choices=['key', 'pair', 'shell', 'run', 'internet-on', 'internet-off', 'status', 'runtime', 'hold', 'resume', 'mirror',
                                         'wiring-install', 'comma-host', 'jetson-host'])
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
  if args.action in ('comma-host', 'jetson-host'):
    if not set_wiring(state, args.board, args.action):
      print('Only the comma is back on the direct wiring. Connect the Jetson and run this again before you rely on it.', file=sys.stderr)
      raise SystemExit(3)
    if args.action == 'comma-host' and display_on_jetson():
      print('The external display is set to the Jetson. If it moves to the hub, set "Display host" (ClusterHudOutput) to comma.')
    print('USB wiring saved on both:', args.action, '· power the Jetson off, change the cables, then restart both devices.')
    return
  if args.action == 'wiring-install':
    if not stopped():  # A Jetson on ACC power is only there with the ignition on.
      raise ValueError('Hold in P with openpilot disengaged, or turn ignition off, for installation. Keep the Jetson powered.')
    install_wiring(state, args.board)
    print('Both cable directions are installed and confirmed. The direction did not change.')
    return
  host, cmd = connect(state, args.board, recover=args.action in ('shell', 'run'))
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
