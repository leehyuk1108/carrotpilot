"""Comma as the USB host of a Jetson, for one hub that also carries the external display.

Selected explicitly by "host" in /data/jetlink-transport. Every other mode keeps the comma's gadget.
The Jetson is NVIDIA's own USB network device (0955:7020), at 192.168.55.1 on a private link.
Only that verified interface is configured: no default route, DHCP, DNS, listener or firewall change.
"""
import argparse
from collections import namedtuple
import ipaddress
import json
import os
from pathlib import Path
import re
import subprocess
import sys

MODE = 'host'
MODE_FILE = Path('/data/jetlink-transport')
JETSON = '192.168.55.1'
COMMA = '192.168.55.100'
NETWORK = ipaddress.ip_network('192.168.55.0/24')
USB_ID = ('0955', '7020')
# The stock device offers RNDIS and NCM into one bridge. Use one of them, NCM first: it batches packets.
DRIVERS = ('cdc_ncm', 'cdc_ether', 'rndis_host')
SPEEDS = {'5000': 'super-speed', '10000': 'super-speed-plus', '480': 'high-speed', '12': 'full-speed', '1.5': 'low-speed'}
SYS = Path('/sys')

Link = namedtuple('Link', 'interface index siblings device speed')


def selected(environ=None, path=None):
  environ = os.environ if environ is None else environ
  if 'JETLINK_TRANSPORT' in environ:
    return environ['JETLINK_TRANSPORT'] == MODE
  try:
    return (MODE_FILE if path is None else Path(path)).read_text().strip() == MODE
  except OSError:
    return False


def _text(path):
  return path.read_text().strip()


def _jetson(net):
  """(driver, USB device) of a network interface, only when its own USB device is the Jetson."""
  device = (net / 'device').resolve(strict=True)
  driver = (device / 'driver').resolve(strict=True).name
  if driver not in DRIVERS:
    return None
  for parent in (device, *device.parents):
    # The nearest USB device decides. A hub or controller above it never does.
    if (parent / 'idVendor').is_file():
      ids = _text(parent / 'idVendor').lower(), _text(parent / 'idProduct').lower()
      return (driver, parent) if ids == USB_ID else None
  return None


def find(sys_root=SYS):
  """The one attached Jetson, or None. Two of them are ambiguous, so neither is used."""
  found = {}
  try:
    interfaces = sorted((Path(sys_root) / 'class/net').iterdir())
  except OSError:
    return None
  for net in interfaces:
    if re.fullmatch('[a-zA-Z0-9_.-]{1,15}', net.name) is None:
      continue
    try:
      match = _jetson(net)
      if match:
        found.setdefault(match[1], []).append((DRIVERS.index(match[0]), net.name, int(_text(net / 'ifindex'))))
    except (OSError, ValueError):
      continue  # Interfaces come and go while the Jetson boots.
  if len(found) != 1:
    return None
  (device, rows), = found.items()
  rows.sort()
  try:
    speed = _text(device / 'speed')
  except OSError:
    return None
  return Link(rows[0][1], rows[0][2], tuple(row[1] for row in rows[1:]), str(device), SPEEDS.get(speed, speed))


def present(link, sys_root=SYS):
  """Cheap enough for every frame: the same interface still exists and has a carrier."""
  net = Path(sys_root) / 'class/net' / link.interface
  try:
    return int(_text(net / 'ifindex')) == link.index and _text(net / 'carrier') == '1'
  except (OSError, ValueError):
    return False


def run(args, timeout=10):
  result = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
  if result.returncode:
    raise RuntimeError(f'{args[0]} failed: {result.stderr.strip()[-300:]}')
  return result.stdout.strip()


def direct(link, command=run):
  """True only when the Jetson is reached straight over this interface, from the comma's own address."""
  try:
    rows = json.loads(command(['ip', '-j', '-4', 'route', 'get', JETSON]))
  except (RuntimeError, ValueError, OSError, subprocess.SubprocessError):
    return False
  return (len(rows) == 1 and rows[0].get('dev') == link.interface and rows[0].get('prefsrc') == COMMA
          and 'gateway' not in rows[0])


def configure(command=run, sys_root=SYS):
  """Root only. Give the verified interface its fixed address, and nothing else on the comma."""
  link = find(sys_root)
  if link is None:
    raise ValueError('No single Jetson USB network device (0955:7020)')
  own = {link.interface, *link.siblings}
  for row in json.loads(command(['ip', '-j', '-4', 'addr', 'show'])):
    for item in row.get('addr_info', []):
      if row.get('ifname') not in own and ipaddress.ip_address(item['local']) in NETWORK:
        raise ValueError(f"{row.get('ifname')} already uses {NETWORK}")
  for name in own:
    # AGNOS leaves "usb*" to us but would run DHCP on an "enx..." name, with its own address and routes.
    try:
      command(['nmcli', 'device', 'set', name, 'managed', 'no'])
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
      print('NetworkManager:', error, file=sys.stderr)
    command(['ip', '-4', 'addr', 'flush', 'dev', name])
  for name in link.siblings:
    command(['ip', 'link', 'set', 'dev', name, 'down'])
  command(['ip', 'addr', 'replace', COMMA + '/24', 'dev', link.interface])
  command(['ip', 'link', 'set', 'dev', link.interface, 'up'])
  if not direct(link, command):
    raise ValueError('The Jetson is not on a direct route')
  return link


def prepare(command=run, sys_root=SYS):
  """Configure once per attachment. Safe to repeat: an already direct link is left alone."""
  link = find(sys_root)
  if link is None:
    raise ValueError('No single Jetson USB network device (0955:7020)')
  if not direct(link, command):
    if os.geteuid() == 0:
      configure(command, sys_root)
    else:
      command(['sudo', '-n', '/usr/bin/python3', '-IB', str(Path(__file__).resolve()), 'configure'], timeout=20)
    if not direct(link, command) or find(sys_root) != link:
      raise ValueError('The Jetson USB network is not ready')
  return link


def cable(command=run, sys_root=SYS):
  """Same shape as usb_internet.cable(): the interface and its only possible peer."""
  link = prepare(command, sys_root)
  if not present(link, sys_root):
    raise ValueError('The Jetson USB network has no carrier')
  return link.interface, [JETSON]


def select(host, path=None):
  """Persist the wiring. jetlinkd reads it at its next start."""
  path = MODE_FILE if path is None else Path(path)
  current = path.read_text().strip() if path.exists() else 'auto'
  if current not in ('auto', MODE):
    raise ValueError(f'{path} holds the custom mode {current!r}. It was left as it is.')
  if not host:
    path.unlink(missing_ok=True)
    return
  temporary = path.with_name(path.name + '.tmp')
  with temporary.open('w') as stream:
    stream.write(MODE + '\n')
    stream.flush()
    os.fsync(stream.fileno())
  temporary.replace(path)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('action', choices=['status', 'configure'])
  if parser.parse_args().action == 'configure':
    if os.geteuid() != 0:
      parser.error('Run as root')
    configure()
    return
  link = find()
  print(json.dumps({'selected': selected(), 'jetson': link and link._asdict(),
                    'carrier': bool(link and present(link)), 'direct': bool(link and direct(link))}, indent=2))


if __name__ == '__main__':
  main()
