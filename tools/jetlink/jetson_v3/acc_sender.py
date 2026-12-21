"""Send display-only updates over the existing pinned NX USB SSH channel."""
import json
from pathlib import Path
import subprocess
import time

from .. import v3_usb
from openpilot.selfdrive.ui.offroad_presentation import DoorWake

PARAM = Path('/data/params/d')
ENABLED = Path('/data/hl-jetson/v3/nx/welcome.enabled')
GADGET = Path('/sys/kernel/config/usb_gadget/jetlink')
COMMAND = '/usr/bin/python3 -IB /opt/hl-welcome/welcome.py receive'


def value(path):
  try:
    return path.read_text().strip()
  except (OSError, UnicodeError):
    return ''


def enabled():
  return value(PARAM / 'ClusterHud') == '1' and value(PARAM / 'ClusterHudDisplayMode') == '3'


def snapshot(kind):
  try:
    state = json.loads(value(Path('/dev/shm/carrot_parked.json')))
    ignition = state['ignition'] if 0 <= time.monotonic() - state['t'] < 2 else None
  except (KeyError, ValueError, TypeError):
    ignition = None
  return {'kind': kind, 'epoch': int(time.time()),  # noqa: TID251 - wall time on the panel
          'ignition': ignition if type(ignition) is bool else None,
          'brightness': max(0, min(100, int(value(PARAM / 'ClusterHudBrightness') or '0'))),
          'orientation': 2 if value(PARAM / 'ClusterHudOrientation') == '2' else 0}


def link():
  name = value(GADGET / 'functions/ncm.jetlink/ifname')
  if not name or not value(GADGET / 'UDC'):
    return None
  net = Path('/sys/class/net') / v3_usb.net.interface(name)
  if value(net / 'carrier') != '1':
    return None
  return name, value(net / 'ifindex'), value(net / 'carrier_changes')


def notify(kind, expected):
  # Connect only after an ARP peer is present, never probe the subnet.
  usb, peers = v3_usb.net.cable()
  if not peers:
    return False
  _, command = v3_usb.connect(v3_usb.management.STATE, 'nx', cable=(usb, peers))
  if link() != expected:
    return False
  result = subprocess.run([*command, COMMAND], input=json.dumps(snapshot(kind)), text=True,
                          capture_output=True, timeout=5)
  return result.returncode == 0 and result.stdout.strip() == 'OK'


def observe():
  door = DoorWake()
  last = None
  pending = None
  until = retry = 0.
  while ENABLED.is_file():
    time.sleep(.1)
    try:
      name = link()
      active = enabled()
      current = (name, active)
      opened = door.poll(offroad=value(PARAM / 'IsOffroad') == '1')
      t = time.monotonic()
      if last != current:
        pending = ('link' if active else 'off') if name else None
        until, retry = t + 45., 0.
        last = current
      if not name:
        continue
      if active and opened and not quiet():
        pending, until, retry = 'door', t + 10., 0.
      if pending and retry <= t < until:
        if notify(pending, name):
          pending = None
        else:
          retry = t + .3
    except (ValueError, OSError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError):
      retry = time.monotonic() + .7


def quiet():
  try:
    return float(value(Path('/dev/shm/cluster_screen_quiet'))) > time.time()  # noqa: TID251 - epoch from ScreenGate
  except ValueError:
    return False
