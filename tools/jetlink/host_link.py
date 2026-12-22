"""Comma as the USB host of a Jetson, for one hub that also carries the external display.

Selected explicitly by "host" in /data/jetlink-transport. Every other mode keeps the comma's gadget.
The Jetson is NVIDIA's own USB network device (0955:7020), at 192.168.55.1 on a private link.
Only that verified interface is configured: no default route, DHCP, DNS, listener or firewall change.
"""
import argparse
from collections import namedtuple
import fcntl
import ipaddress
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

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
LOCK = Path('/run/hl-host-link.lock')
LATCH = Path('/dev/shm/hl-jetlink-wiring')  # Gone after a reboot.

Link = namedtuple('Link', 'interface index siblings device speed')


def selected(path=None, latch=None):
  """The direction of this boot. A saved change waits for the next one: until then the old cable still works, and the
  model link, SSH and Internet sharing must all keep using it. No environment variable takes part."""
  if latch is None and path is None:
    latch = LATCH  # A file named by the caller is only read.
  try:
    if latch is not None:
      return Path(latch).read_text().strip() == MODE
  except OSError:
    pass
  try:
    value = Path(MODE_FILE if path is None else path).read_text().strip()
  except OSError:
    value = ''
  if latch is None:
    return value == MODE
  latch = Path(latch)
  try:
    with tempfile.NamedTemporaryFile('w', dir=latch.parent, delete=False) as stream:
      stream.write((MODE if value == MODE else 'direct') + '\n')
      os.fchmod(stream.fileno(), 0o644)
    try:
      os.link(stream.name, latch)  # Complete, and only once, whichever process comes first.
    finally:
      os.unlink(stream.name)
    return latch.read_text().strip() == MODE
  except OSError:
    return value == MODE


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


def usable(link, command=run):
  """Already configured by us and reached directly. Raises when anything else on the comma uses this network."""
  own, address = {link.interface, *link.siblings}, []
  for row in json.loads(command(['ip', '-j', '-4', 'addr', 'show'])):
    for item in row.get('addr_info', []):
      # A wider network that contains ours counts too.
      if not ipaddress.ip_interface(f"{item['local']}/{item.get('prefixlen', 32)}").network.overlaps(NETWORK):
        continue
      if row.get('ifname') not in own:
        raise ValueError(f"{row.get('ifname')} already uses {NETWORK}")
      address.append((row['ifname'], item['local'], item.get('prefixlen')))
  return address == [(link.interface, COMMA, NETWORK.prefixlen)] and direct(link, command)


def configure(command=run, sys_root=SYS, lock=LOCK):
  """Root only. Give the verified interface its fixed address, and nothing else on the comma."""
  with Path(lock).open('a') as stream:
    fcntl.flock(stream, fcntl.LOCK_EX)  # The model link and Internet sharing may both be first.
    link = find(sys_root)
    if link is None:
      raise ValueError('No single Jetson USB network device (0955:7020)')
    if usable(link, command):
      return link

    def change(args, optional=False):
      # ACC can switch the Jetson off between any two steps, and its interface name may then go to something else.
      if find(sys_root) != link:
        raise ValueError('The Jetson USB network changed')
      try:
        command(args)
      except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        if not optional:
          raise
        print(args[0], 'failed:', error, file=sys.stderr)

    for name in (link.interface, *link.siblings):
      # AGNOS leaves "usb*" to us but would run DHCP on an "enx..." name, with its own address and routes.
      change(['nmcli', 'device', 'set', name, 'managed', 'no'], optional=True)
      change(['ip', '-4', 'addr', 'flush', 'dev', name])
    for name in link.siblings:
      change(['ip', 'link', 'set', 'dev', name, 'down'])
    change(['ip', 'addr', 'replace', f'{COMMA}/{NETWORK.prefixlen}', 'dev', link.interface])
    change(['ip', 'link', 'set', 'dev', link.interface, 'up'])
    if not usable(link, command):
      raise ValueError('The Jetson is not on a direct route')
    return link


def prepare(command=run, sys_root=SYS, lock=LOCK):
  """The current attachment, configured when it is not yet. Safe to repeat."""
  link = find(sys_root)
  if link is None:
    raise ValueError('No single Jetson USB network device (0955:7020)')
  if not usable(link, command):
    if os.geteuid() == 0:
      configure(command, sys_root, lock)
    else:
      command(['sudo', '-n', '/usr/bin/python3', '-IB', str(Path(__file__).resolve()), 'configure'], timeout=20)
    if find(sys_root) != link or not usable(link, command):
      raise ValueError('The Jetson USB network is not ready')
  return link


def cable(command=run, sys_root=SYS):
  """Same shape as usb_internet.cable(): the interface and its only possible peer."""
  link = prepare(command, sys_root)
  if not present(link, sys_root):
    raise ValueError('The Jetson USB network has no carrier')
  return link.interface, [JETSON]


def stored(path=None):
  path = MODE_FILE if path is None else Path(path)
  value = path.read_text().strip() if path.exists() else 'auto'
  if value not in ('auto', MODE):
    raise ValueError(f'{path} holds the custom mode {value!r}. It was left as it is.')
  return value


def select(host, path=None):
  """Save the wiring for the next boot."""
  if path is None:
    selected()  # Pin this boot's direction first, in case nothing has asked for it yet.
  path = MODE_FILE if path is None else Path(path)
  stored(path)
  if host:
    temporary = path.with_name(path.name + '.tmp')
    with temporary.open('w') as stream:
      stream.write(MODE + '\n')
      stream.flush()
      os.fsync(stream.fileno())
    temporary.replace(path)
  else:
    path.unlink(missing_ok=True)
  descriptor = os.open(path.parent, os.O_RDONLY)
  try:
    os.fsync(descriptor)
  finally:
    os.close(descriptor)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('action', choices=['status', 'configure'])
  if parser.parse_args().action == 'configure':
    if os.geteuid() != 0:
      parser.error('Run as root')
    configure()
    return
  link = find()
  saved = _text(MODE_FILE) if MODE_FILE.exists() else 'auto'
  print(json.dumps({'selected': selected(), 'next_boot': saved == MODE, 'jetson': link and link._asdict(),
                    'carrier': bool(link and present(link)), 'direct': bool(link and direct(link))}, indent=2))


if __name__ == '__main__':
  main()
