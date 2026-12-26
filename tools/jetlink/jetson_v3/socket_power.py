"""Switch the empty USB sockets of the Jetson's hub off and on again.

2026-12-26: the panel was plugged in and had power, but was not on the USB from 10:36 to 17:11: not after a restart of the Jetson, not after
four naps. 3 s after this it was back. There is no other way to see one that hangs like that, so every empty socket is switched.
A socket with something on it that Linux knows stays as it is, and so does a hub that can only switch all of its sockets at once.
"""
import ctypes
import fcntl
import os
from pathlib import Path
import struct
import time

DEVICES = Path('/sys/bus/usb/devices')
NODES = Path('/dev/bus/usb')
CONTROL = 0xC0185500  # USBDEVFS_CONTROL
CLEAR, SET, POWER = 1, 3, 8  # ClearPortFeature, SetPortFeature, PORT_POWER
OFF = 2.  # s
LEFT_OFF = Path('/run/hl-cluster/sockets-off')  # Lines of hub and socket: there from before the first one is off until all of them are on.


def control(node, kind, request, value, index, size=0):
  data = ctypes.create_string_buffer(max(size, 1))
  fcntl.ioctl(node, CONTROL, struct.pack('@BBHHHIP', kind, request, value, index, size, 1000, ctypes.addressof(data)))
  return data.raw[:size]


def read(path):
  try:
    return path.read_text().strip()
  except OSError:
    return ''


def sockets():
  """{(maker, number): [(hub, number)]}. A USB 3 socket belongs to two hubs, and has no power only when both have switched it off. The
  Orin's kernel does not say which two (no "peer"), but they are of one maker and count alike."""
  found = {}
  for hub in DEVICES.glob('*-*'):
    if ':' in hub.name or read(hub / 'bDeviceClass') != '09':
      continue
    for port in hub.glob(f'{hub.name}:1.0/{hub.name}-port*'):
      number = int(port.name.rpartition('port')[2])
      found.setdefault((read(hub / 'idVendor'), number), []).append((hub, number))
  return found.values()


def in_use(places):
  return any((hub / f'{hub.name}:1.0' / f'{hub.name}-port{number}' / 'device').exists() for hub, number in places)


def node(hub):
  # Opening it wakes the hub, too.
  return os.open(NODES / f"{int(read(hub / 'busnum')):03d}" / f"{int(read(hub / 'devnum')):03d}", os.O_RDWR)


def switches_each(hub, opened):
  kind = 0x2A if read(hub / 'bDeviceProtocol') == '03' else 0x29
  return struct.unpack('<H', control(opened, 0xA0, 6, kind << 8, 0, 5)[3:5])[0] & 3 == 1


def switch_on(nodes=None):
  """Those in LEFT_OFF. It is no harm if one is on already. Whether that is done; if not, LEFT_OFF stays as it is."""
  done = True
  for line in read(LEFT_OFF).splitlines():
    name, number = line.split()
    hub = DEVICES / name
    try:
      known = nodes.get(hub) if nodes else None
      opened = known or node(hub)
      try:
        control(opened, 0x23, SET, POWER, int(number))
      finally:
        if not known:
          os.close(opened)
    except (OSError, ValueError):  # ValueError: the hub is not there just now
      done = False
  if done:
    LEFT_OFF.unlink(missing_ok=True)
  return done


def cycle():
  """Returns the sockets that were switched."""
  found, nodes, done = list(sockets()), {}, []
  try:
    for hub in {hub for places in found for hub, _ in places}:
      nodes[hub] = node(hub)
      if not switches_each(hub, nodes[hub]):
        os.close(nodes.pop(hub))
    try:
      for places in found:
        for hub, number in places:
          if hub in nodes and not in_use(places):  # Looked up right before, because something may come on the USB just now.
            with LEFT_OFF.open('a') as note:
              note.write(f'{hub.name} {number}\n')
            control(nodes[hub], 0x23, CLEAR, POWER, number)
            done.append(f'{hub.name}.{number}')
      if done:
        time.sleep(OFF)
    finally:
      switch_on(nodes)
  finally:
    for opened in nodes.values():
      os.close(opened)
  return done
