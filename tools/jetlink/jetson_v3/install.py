#!/usr/bin/env python3
"""One-time setup on a fresh JetPack 7.2.1 NVMe. Never formats storage or flashes firmware."""
import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import platform
import pwd
import re
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = Path('/opt/hl-jetson-usb')
UNIT = Path('/etc/systemd/system/hl-jetson-usb.service')
SUDO = Path('/etc/sudoers.d/hl-jetson-usb')
VERSION = '0.10.4-ssikssik-0.9'
ARCHIVE = 'jetlink-server-' + VERSION + '-linux-aarch64.tar.gz'
SHA = '6a8f56b22bdef3682cf75e66575dc4968816d9bbc8ceedf3723dc43db595ad28'
INSTALLER_SHA = 'da76223bb27c53745c4a50617b3ac52db6ecdd9c84c7f6d71f0f8f83de7d3e1b'
SSH_PKGS = ['openssh-server', 'network-manager', 'iproute2']
TRT_PKGS = ['libnvinfer10', 'libnvinfer-plugin10', 'libnvonnxparsers10']


def run(*args):
  return subprocess.check_output(args, text=True).strip()


def call(*args):
  subprocess.run(args, check=True)


def verify(folder):
  for name, target in [(ARCHIVE, SHA), ('install-n16.sh', INSTALLER_SHA)]:
    if hashlib.sha256((folder / name).read_bytes()).hexdigest() != target:
      raise ValueError('Checksum failed: ' + name)
  if (folder / (ARCHIVE + '.sha256')).read_text().split() != [SHA, ARCHIVE]:
    raise ValueError('Incorrect release checksum file')


def key(text):
  parts = text.strip().split()
  if len(parts) < 2 or parts[0] != 'ssh-ed25519' or '\n' in text.strip():
    raise ValueError('Expected one Ed25519 public key')
  raw = base64.b64decode(parts[1], validate=True)
  if len(raw) != 51 or not raw.startswith(b'\0\0\0\x0bssh-ed25519\0\0\0\x20'):
    raise ValueError('Invalid Ed25519 public key')
  return ' '.join(parts[:2]), 'SHA256:' + base64.b64encode(hashlib.sha256(raw).digest()).decode().rstrip('=')


def board_type(model, compatible, memory_kib):
  desc = (model + ' ' + compatible).lower().replace('\0', ' ')
  ids = set(re.findall(r'p3767-(000[0-5])(?!\d)', desc))
  if '0004' in ids or memory_kib <= 4194304 or len(ids) > 1 or 'orin nano 4gb' in desc:
    raise ValueError('Unsupported or ambiguous module. Nano 4GB is not supported.')
  if ids & {'0000', '0001'} or (not ids and 'orin nx' in desc):
    return 'nx'
  if ids & {'0003', '0005'} or (not ids and 'orin nano' in desc):
    return 'nano'
  raise ValueError('Expected a Jetson Orin NX or Nano 8GB')


def target():
  if os.geteuid() or platform.machine() != 'aarch64':
    raise ValueError('Run on the Jetson with sudo')
  if not re.match(r'^# R39 \(release\), REVISION: 2\.1,', Path('/etc/nv_tegra_release').read_text()):
    raise ValueError('Required JetPack 7.2.1 / R39.2.1. No changes made.')
  source = run('findmnt', '-n', '-o', 'SOURCE', '/')
  if not re.fullmatch('/dev/nvme[0-9]+n[0-9]+p[0-9]+', str(Path(source).resolve())):
    raise ValueError('Boot the new NVMe first. Unexpected root device: ' + source)
  if Path('/etc/carrot-jetlink-protected.json').exists() or Path('/run/carrot-storage.json').exists():
    raise ValueError('Refusing to modify a protected Carrot installation')
  model = Path('/proc/device-tree/model').read_text().strip('\0')
  board = board_type(model, Path('/proc/device-tree/compatible').read_text(), int(Path('/proc/meminfo').read_text().split()[1]))
  print('Jetson:', model, '·', source, '·', board, flush=True)
  return board


def install_packages(packages):
  missing = [name for name in packages if subprocess.run(['dpkg-query', '-W', '-f=' + r'$' + '{Status}', name],
             text=True, capture_output=True).stdout.strip() != 'install ok installed']
  if not missing:
    return
  call('apt-get', 'update')
  args = ['--no-remove', '--no-upgrade', '--no-install-recommends', 'install', *missing]
  plan = run('apt-get', '-s', *args)
  if re.search('^(Remv |Inst nvidia-l4t-)', plan, re.M):
    raise ValueError('Package plan would change the board support package. Check the R39.2.1 repositories.')
  # A fresh openssh-server package must not silently start a public system listener.
  if 'openssh-server' in missing:
    for unit in ('ssh.socket', 'ssh.service'):
      if subprocess.run(['systemctl', 'is-active', '--quiet', unit]).returncode == 0:
        raise ValueError('An existing SSH service needs review')
    call('systemctl', 'mask', 'ssh.socket', 'ssh.service')
  call('apt-get', *args)


def ssh_config(user):
  if not re.fullmatch('[a-z_][a-z0-9_-]{0,30}', user) or user == 'root':
    raise ValueError('Run sudo from the local non-root administrator account')
  return f"""HostKey {ROOT}/host_key
AuthorizedKeysFile {ROOT}/authorized_keys
AllowUsers {user}@192.168.60.1
PermitRootLogin no
UsePAM yes
AuthenticationMethods publickey
PubkeyAuthentication yes
PasswordAuthentication no
KbdInteractiveAuthentication no
PermitEmptyPasswords no
DisableForwarding yes
PermitTunnel no
PermitUserEnvironment no
X11Forwarding no
StrictModes yes
PermitTTY yes
MaxAuthTries 3
LoginGraceTime 20
ClientAliveInterval 30
ClientAliveCountMax 2
Subsystem sftp internal-sftp
"""


SERVICE = """[Unit]
Description=HL JetLink USB-only SSH
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=simple
RuntimeDirectory=sshd
RuntimeDirectoryMode=0755
RuntimeDirectoryPreserve=yes
ExecStartPre=/usr/sbin/sshd -t -f /opt/hl-jetson-usb/sshd_config
ExecStart=/usr/bin/python3 -I /opt/hl-jetson-usb/host.py
Restart=on-failure
RestartSec=5
Nice=8

[Install]
WantedBy=multi-user.target
"""


def put(path, data, mode=0o644):
  if path.is_symlink():
    raise ValueError('Unexpected symlink: ' + str(path))
  with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as stream:
    temp = Path(stream.name)
    stream.write(data if isinstance(data, bytes) else data.encode())
    os.fchmod(stream.fileno(), mode)
    stream.flush()
    os.fsync(stream.fileno())
  temp.replace(path)


def bootstrap(board, folder):
  user = os.environ.get('SUDO_USER', '')
  config = ssh_config(user)
  account = pwd.getpwnam(user)
  if account.pw_uid < 1000:
    raise ValueError('Use your JetPack first-login account')
  req = json.loads((folder / ('request-' + board + '.json')).read_text())
  if req['board'] != board or req['format'] != 1:
    raise ValueError('Wrong comma request for this module')
  pub, fingerprint = key(req['comma'])
  mapping = json.dumps({'board': board, 'user': user, 'comma': fingerprint}, sort_keys=True)
  policy = f'{user} ALL=(root) NOPASSWD: {ROOT}/network ""\n'
  for path, data in ((UNIT, SERVICE), (SUDO, policy), (ROOT / 'identity', mapping)):
    if path.is_symlink() or (path.exists() and path.read_text() != data):
      raise ValueError('Preserving existing configuration: ' + str(path))
  if ROOT.is_symlink() or (ROOT.exists() and (ROOT.stat().st_uid != 0 or ROOT.stat().st_mode & 0o022 or not (ROOT / 'identity').is_file())):
    raise ValueError('Existing installation directory is not trusted')
  print('Comma public key:', fingerprint, flush=True)
  install_packages(SSH_PKGS)
  ROOT.mkdir(mode=0o755, exist_ok=True)
  put(ROOT / 'identity', mapping)
  host_key = ROOT / 'host_key'
  if not host_key.exists():
    call('ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', str(host_key))
  host, pin = key(run('ssh-keygen', '-y', '-P', '', '-f', str(host_key)))
  put(ROOT / 'authorized_keys', 'restrict,pty,from="192.168.60.1" ' + pub + '\n')
  put(ROOT / 'sshd_config', config)
  put(ROOT / 'host.py', (folder / 'host.py').read_bytes())
  put(ROOT / 'network', (folder / 'host.py').read_bytes(), 0o755)
  for name in ('install.py', 'install-n16.sh', ARCHIVE, ARCHIVE + '.sha256'):
    dest = ROOT / name
    if (folder / name).resolve() != dest:
      put(dest, (folder / name).read_bytes())
  verify(ROOT)
  Path('/run/sshd').mkdir(mode=0o755, exist_ok=True)
  call('/usr/sbin/sshd', '-t', '-f', str(ROOT / 'sshd_config'))
  put(ROOT / 'sudoers.check', policy, 0o440)
  call('visudo', '-cf', str(ROOT / 'sudoers.check'))
  put(SUDO, policy, 0o440)
  put(UNIT, SERVICE)
  call('systemctl', 'daemon-reload')
  call('systemctl', 'enable', UNIT.name)
  call('systemctl', 'restart', UNIT.name)
  call('systemctl', 'is-active', '--quiet', UNIT.name)
  receipt = {'format': 1, 'board': board, 'user': user, 'comma': fingerprint, 'host': host, 'fingerprint': pin}
  path = folder / ('receipt-' + board + '.json')
  put(path, json.dumps(receipt) + '\n')
  print('USB SSH host fingerprint:', pin, '\nReceipt:', path, flush=True)


def runtime(board):
  if json.loads((ROOT / 'identity').read_text())['board'] != board:
    raise ValueError('Wrong kit for this board')
  verify(ROOT)
  install_packages(TRT_PKGS)
  call('bash', str(ROOT / 'install-n16.sh'), '--parked', '--offline', str(ROOT))
  if Path('/opt/jetlink/current/VERSION').read_text().strip() != VERSION:
    raise ValueError('Server version mismatch')
  call('systemctl', 'is-active', 'hl-jetson-usb.service', 'jetlink-server.service')
  print('JetLink V3 and USB SSH services are running. Check actual inference in web settings.')


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('action', choices=['check', 'usb', 'runtime', 'install'])
  args = parser.parse_args()
  board = target()
  verify(HERE)
  print('JetLink server verified:', VERSION)
  if args.action == 'check':
    return
  if args.action in ('usb', 'install'):
    bootstrap(board, HERE)
  if args.action in ('runtime', 'install'):
    runtime(board)


if __name__ == '__main__':
  main()
