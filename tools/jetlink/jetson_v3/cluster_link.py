"""WIP-FR display data over the enrolled USB SSH connection, independent of model inference."""
import json
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import sys
import time

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
import hud_navi
import hud_protocol as hud

REMOTE = '/usr/bin/python3 -IB /opt/hl-cluster/tools/jetlink/jetson_v3/cluster_link.py'
RUN = Path('/run/hl-cluster')
LINK = Path('/dev/shm/carrot-jetlink.json')  # jetlinkd
PACKET = RUN / 'snapshot'
SIZE = struct.Struct('!I')
# s without a word from the comma, which normally sends every 0.2 s or faster: its cable is gone. sshd ends such a session only after
# 60-90 s, and until then every new one was turned away with the panel dark: 92 s on 2026-12-25, when the gear left P during
# a model preparation and the comma set its USB up anew. Before the first frame it may still be loading its own side.
SILENT = 3.
STARTING = 15.
GAP = .5  # s between two packets: the display takes one this old for no data (hud_protocol.read_snapshot)
EXTRA = ('ClusterHudOutput', 'ClusterHudDisplayMode', 'ClusterHudEncoder', 'ClusterHudFps',
         'ClusterScreenPreview', 'ClusterNaviMapTheme', 'ClusterNaviMapType', 'ClusterNaviMapFps',
         'ClusterHudVehicleSlot1', 'ClusterHudVehicleSlot2', 'ClusterHudVehicleSlot3', 'ClusterHudVehicleSlot4',
         'NavdyAmbientDarkOff', 'IsOffroad', 'JetsonSleep')


class Vehicle(hud.SnapshotBuilder):
  keys = hud.PARAMS + EXTRA
  limit = hud.MAX_HUD_BYTES

  def __init__(self):
    sys.path.insert(0, str(TOOLS.parents[1] / 'openpilot/selfdrive/carrot/cluster'))
    super().__init__()
    from openpilot.selfdrive.carrot.cluster import cluster_screens as screens
    self.screens = screens
    self.snapshot = screens.load_snapshot().to_json()
    self.readings = screens.OffroadReadings(screens.read_fingerprint(self.params))
    self.can = None
    self.connected = False

  def camera_previews(self):
    # In normal Layout 3 no camera frames need to be resized or encoded on the comma.
    if self.connected and self.params.get_int('ClusterHudCameraViewMode') in (2, 3, 4):
      return super().camera_previews()
    if self.camera is not None:
      self.camera.close()
      self.camera = None
    return {}

  def offroad(self):
    if not self.readings.supported or self.params.get_bool('IsOnroad'):
      self.can = None
      return {}
    if self.can is None:
      from openpilot.cereal import messaging
      self.can = messaging.sub_sock('can', conflate=False, timeout=0)
    from openpilot.selfdrive.pandad import can_capnp_to_list
    raw = []
    for _ in range(64):
      data = self.can.receive(non_blocking=True)
      if data is None:
        break
      raw.append(data)
    return self.readings.update(can_capnp_to_list(raw) if raw else [], time.clock_gettime_ns(time.CLOCK_BOOTTIME))

  def extend(self, record):
    import base64
    onroad = self.params.get_bool('IsOnroad')
    preview = self.screens.read_preview(self.params, onroad=onroad)
    record['params']['ClusterScreenPreview'] = base64.b64encode(str(preview).encode()).decode()
    link = jetlinkd()
    record.update(door=self.screens.read_door(), saved=self.snapshot, readings=self.offroad(),
                  errand=link.get('errand') is True, driver=link.get('driver') is True)
    active = onroad or self.params.get_int('ClusterHudDebug') > 0 or preview
    self.interval = 1 / min(20, max(5, self.params.get_int('ClusterHudFps'))) if active else .2


def enabled(params):
  return (params.get_int('ClusterHud') == 1 and params.get_int('ClusterHudOutput') == 1
          and params.get_int('ClusterHudDisplayMode') != 0)


def send_frame(proc, data):
  proc.stdin.write(SIZE.pack(len(data)) + data)
  proc.stdin.flush()
  if not select.select([proc.stdout], [], [], 1.5)[0]:
    raise TimeoutError('HUD response')
  response = proc.stdout.read(1)
  if response not in (b'0', b'1', b'2'):
    raise ConnectionError('HUD disconnected')
  return response


class Stop:
  """SIGINT, which is how the manager turns the cluster off: a session has to tell the Jetson first (say_off)."""
  asked = busy = False

  def __call__(self, *_):
    self.asked = True
    if not self.busy:
      raise KeyboardInterrupt


stop = Stop()


def say_off(proc, vehicle):
  """The cluster was turned off. Without a word the Jetson takes it for a gap and keeps the panel on for cluster_host.HOLD."""
  vehicle.next_params = 0.
  end = time.monotonic() + 2.  # the manager kills this program after 5 s
  while time.monotonic() < end:
    data = vehicle.packet()
    if data is None:
      time.sleep(.02)
    elif send_frame(proc, data) == b'0':
      return


def session(command, params):
  vehicle = None
  media = None
  connected = False
  proc = subprocess.Popen([*command, REMOTE], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
  try:
    stop.busy = True
    while enabled(params) and not stop.asked:
      state = send_frame(proc, b'') if vehicle is None else None
      if state == b'0':
        time.sleep(.5)
        continue
      if vehicle is None:
        vehicle = Vehicle()
      data = vehicle.packet()
      if data is None:
        time.sleep(max(.001, min(.02, vehicle.next_send - time.monotonic())))
        continue
      # At most one outstanding snapshot. Never replay an old SSH backlog after a disconnect.
      state = send_frame(proc, data)
      if (state == b'2') != connected:
        vehicle.connected = connected = state == b'2'
        params.put_bool('ClusterHudConnected', connected)
      if state == b'0':
        return
      need_media = connected and (params.get_bool('IsOnroad') or params.get_int('ClusterHudDebug') > 0)
      if need_media and media is None:
        from openpilot.cereal import messaging
        media = messaging.sub_sock('carrotNaviMedia', conflate=False, timeout=0)
        epoch, seq = time.monotonic_ns(), 0
      elif not need_media:
        media = None
      if media is not None:
        for _ in range(8):
          raw = media.receive(non_blocking=True)
          if raw is None:
            break
          seq += 1
          for fragment in hud_navi.fragments(raw, epoch, seq):
            proc.stdin.write(SIZE.pack(0x80000000 | len(fragment)) + fragment)
        proc.stdin.flush()
    if vehicle is not None and not enabled(params):
      say_off(proc, vehicle)
  finally:
    stop.busy = False
    proc.terminate()
    try:
      proc.wait(timeout=1)
    except subprocess.TimeoutExpired:
      proc.kill()
      proc.wait()
    if vehicle:
      vehicle.close()
    if params.get_int('ClusterHudOutput') == 1:
      params.put_bool('ClusterHudConnected', False)


def jetlinkd():
  try:
    value = json.loads(LINK.read_text())
    return value if isinstance(value, dict) else {}
  except (OSError, ValueError):
    return {}


def napping():
  return (jetlinkd().get('preparation') or {}).get('stage') == 'nap'


def awake_again(command, limit=5.):
  """Whether the Jetson just woke from a nap and answers where it was before. Looking for it anew takes a login more, and the driver
  is at the door. Its host key is checked as always. It may have got another address: usually it takes 4 s, so then look for it."""
  if not napping():
    return False
  while napping():
    time.sleep(.05)
  if command is None:
    return False
  address, end = (command[-1].rpartition('@')[2], int(command[command.index('-p') + 1])), time.monotonic() + limit
  while time.monotonic() < end:
    try:
      socket.create_connection(address, .1, (command[command.index('-b') + 1], 0)).close()
      return True
    except OSError:
      time.sleep(.02)
  return False


def publish():
  import v3_usb
  from openpilot.common.params import Params
  os.nice(12)
  params = Params()
  signal.signal(signal.SIGINT, stop)
  params.put_bool('ClusterHudConnected', False)
  next_log = 0.
  command = None
  while True:
    if enabled(params):
      try:
        if not awake_again(command):
          _, command = v3_usb.connect(v3_usb.management.STATE)
        session(command, params)
      except Exception as exc:
        if time.monotonic() >= next_log:
          print('Jetson cluster waiting:', type(exc).__name__, flush=True)
          next_log = time.monotonic() + 20
    if stop.asked:
      return
    time.sleep(.4)


def receive(source, output):
  import fcntl
  with (RUN / 'receiver.lock').open('w') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    media = hud_navi.HostForwarder()
    first = True
    last = 0.
    try:
      signal.setitimer(signal.ITIMER_REAL, STARTING)  # its signal ends this program
      while raw := source.read(SIZE.size):
        length, = SIZE.unpack(raw)
        size = length & 0x7fffffff
        if size > hud.MAX_HUD_BYTES:
          raise ValueError('HUD size')
        data = source.read(size)
        if len(data) != size:
          raise ValueError('short HUD frame')
        signal.setitimer(signal.ITIMER_REAL, STARTING if first and not data else SILENT)
        if length != size:
          media.send(data)
          continue
        if data:
          tmp = PACKET.with_suffix('.tmp')
          now = time.monotonic()
          if now - last >= GAP:
            (RUN / 'since').write_text(repr(now))  # The display draws in between, so it may not notice a short gap by itself.
          last = now
          tmp.write_bytes(hud.HEADER.pack(now) + data)
          tmp.replace(PACKET)
          if first:
            (RUN / 'received').write_text(str(time.clock_gettime(time.CLOCK_BOOTTIME)))
            first = False
        active = (RUN / 'active').exists()
        output.write((b'2' if (RUN / 'connected').exists() else b'1') if active else b'0')
        output.flush()
    finally:
      signal.setitimer(signal.ITIMER_REAL, 0)
      PACKET.unlink(missing_ok=True)
      media.close()


if __name__ == '__main__':
  receive(sys.stdin.buffer, sys.stdout.buffer)
