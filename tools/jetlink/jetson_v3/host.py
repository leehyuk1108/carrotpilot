#!/usr/bin/python3 -I
"""Jetson only. Serve key-only SSH on the comma's composite USB link."""
import ipaddress
import json
import os
from pathlib import Path
import re
import socket
import subprocess
import sys
import time

ROOT = Path('/opt/hl-jetson-usb')
NET = Path('/sys/class/net')
GATEWAY = '192.168.60.1'
NETWORK = ipaddress.ip_network('192.168.60.0/24')
PORT = 2222
PROFILE = 'HL-JetLink-V3'


def run(*args):
  return subprocess.run(args, check=True, timeout=18, text=True, capture_output=True).stdout.strip()


def interfaces(net=NET):
  for path in net.iterdir():
    dev = path / 'device'
    if (dev / 'driver').resolve().name != 'cdc_ncm' or not re.fullmatch('[a-zA-Z0-9_.-]{1,15}', path.name):
      continue
    for parent in dev.resolve().parents:
      if (parent / 'idVendor').is_file():
        ids = [(parent / name).read_text().strip().lower() for name in ('idVendor', 'idProduct', 'bcdDevice')]
        if ids == ['1209', '0001', '0101']:
          yield path.name
        break


def link(command=run, net=NET):
  devices = list(interfaces(net))
  if len(devices) != 1:
    return None
  name = devices[0]
  rows = json.loads(command('ip', '-j', '-4', 'address', 'show', 'dev', name))
  for row in rows:
    for item in row.get('addr_info', []):
      ip = ipaddress.IPv4Address(item['local'])
      if ip in NETWORK and item['prefixlen'] == 24 and 2 <= ip.packed[-1] <= 254:
        return name, str(ip)
  return name, None


def network(value, command=run, net=NET):
  # This is the only passwordless privileged action. No shell or caller-controlled command names.
  if not isinstance(value, dict) or set(value) != {'epoch', 'gateway', 'dns'} or value['gateway'] != GATEWAY:
    raise ValueError('Expected comma network information')
  epoch = value['epoch']
  if type(epoch) is not int or not 1735689600 <= epoch <= 4102444800:
    raise ValueError('Invalid time')
  if not isinstance(value['dns'], list) or not 1 <= len(value['dns']) <= 3:
    raise ValueError('Invalid DNS list')
  dns = [str(ipaddress.IPv4Address(x)) for x in value['dns']]
  current = link(command, net)
  if not current or not current[1]:
    raise ValueError('USB IPv4 address required')
  name, addr = current
  route = json.loads(command('ip', '-j', '-4', 'route', 'get', GATEWAY))
  if len(route) != 1 or route[0].get('dev') != name or route[0].get('prefsrc') != addr or 'gateway' in route[0]:
    raise ValueError('Expected directly attached comma')
  # Use live IP properties only. Preserve Wi-Fi, wired LAN and on-disk profiles.
  routes = json.loads(command('ip', '-j', '-4', 'route', 'show', 'default', 'dev', name))
  observed = command('nmcli', '-g', 'IP4.DNS', 'device', 'show', name).splitlines()
  changed = not any(r.get('gateway') == GATEWAY and r.get('metric') == 850 for r in routes) or observed != dns
  if changed:
    command('nmcli', 'device', 'modify', name, 'ipv4.never-default', 'no', 'ipv4.ignore-auto-dns', 'yes',
            'ipv4.routes', '0.0.0.0/0 ' + GATEWAY + ' 850', 'ipv4.dns', ','.join(dns), 'ipv4.route-metric', '850')
  if abs(time.time() - epoch) > 300:  # noqa: TID251 - Unix clock
    command('date', '-u', '--set', '@' + str(epoch))
  return {'interface': name, 'changed': changed}


def listener(name, address):
  sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
  try:
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, name.encode() + b'\0')
    sock.bind((address, PORT))
    sock.listen(5)
    sock.settimeout(2)
    return sock
  except Exception:
    sock.close()
    raise


def activate(name, fast, command=run):
  # The comma gadget is a point-to-point NCM link. Only the verified interface may use this
  # transient profile. Never autoconnect on another Ethernet device or change a saved profile.
  command('nmcli', 'device', 'set', name, 'managed', 'yes')
  method = ['manual', 'ipv4.addresses', '192.168.60.2/24'] if fast else ['auto']
  # NetworkManager allocates the UUID and rejects changing it during connection add.
  result = command('nmcli', 'connection', 'add', 'save', 'no', 'type', 'ethernet', 'ifname', name, 'con-name', PROFILE,
                   'connection.autoconnect', 'no', 'ipv4.method', *method, 'ipv4.never-default', 'yes', 'ipv6.method', 'disabled')
  match = re.search(r'\b[0-9a-f]{8}-(?:[0-9a-f]{4}-){3}[0-9a-f]{12}\b', result, re.IGNORECASE)
  if not match:
    raise ValueError('No transient USB profile ID')
  profile = match[0]
  try:
    command('nmcli', '--wait', '5', 'connection', 'up', 'uuid', profile, 'ifname', name)
  except subprocess.SubprocessError:
    command('nmcli', 'connection', 'delete', 'uuid', profile)
    raise
  return profile


def serve():
  children = []
  next_dhcp, next_probe = 0., 0.
  temporary = None
  fast = (ROOT / 'acc-usb').is_file()
  while True:
    try:
      active = link()
      if temporary and (not active or temporary[0] != active[0]):
        _, previous = temporary
        temporary = None
        run('nmcli', 'connection', 'delete', 'uuid', previous)
      if not active:
        time.sleep(.2 if fast else 2)
        next_dhcp = next_probe = 0.
        continue
      name, addr = active
      if not addr:
        if time.monotonic() >= next_dhcp:
          next_dhcp = time.monotonic() + 10
          if not temporary and list(interfaces()) == [name]:
            temporary = name, activate(name, fast)
        time.sleep(.1 if fast else .5)
        continue
      with listener(name, addr) as server:
        while link() == active:
          children = [p for p in children if p.poll() is None]
          if time.monotonic() >= next_probe:
            # Refresh the comma's ARP peer entry even before pairing. No application data is sent.
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
              probe.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, name.encode() + b'\0')
              probe.bind((addr, 0))
              probe.sendto(b'', (GATEWAY, 9))
            next_probe = time.monotonic() + 10
          try:
            conn, source = server.accept()
          except TimeoutError:
            continue
          with conn:
            if source[0] != GATEWAY or len(children) >= 6:
              continue
            conn.settimeout(None)
            children.append(subprocess.Popen(['/usr/sbin/sshd', '-i', '-e', '-f', str(ROOT / 'sshd_config')],
                                             stdin=conn, stdout=conn, start_new_session=True))
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
      print('USB SSH waiting:', exc, file=sys.stderr, flush=True)
      time.sleep(.4 if fast else 4)


if __name__ == '__main__':
  if os.geteuid() != 0 or len(sys.argv) != 1:
    raise SystemExit('Expected root service with no arguments')
  if Path(sys.argv[0]).name == 'network':
    print(json.dumps(network(json.loads(sys.stdin.read(2048)))))
  else:
    serve()
