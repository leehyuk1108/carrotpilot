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
import hud_map
import hud_navi
import hud_protocol as hud
import hud_road

# 'video' says that this comma can send the camera's pictures. A Jetson of before that takes no notice of it, and never answers b'3'.
REMOTE = '/usr/bin/python3 -IB /opt/hl-cluster/tools/jetlink/jetson_v3/cluster_link.py video'
RUN = Path('/run/hl-cluster')
LINK = Path('/dev/shm/carrot-jetlink.json')  # jetlinkd
PACKET = RUN / 'snapshot'
SIZE = struct.Struct('!I')
MEDIA, ROAD = 0x80000000, 0x40000000  # added to the size of what is no snapshot: the navigation app's pictures, the road camera's
# s without a word from the comma, which normally sends every 0.2 s or faster: its cable is gone. sshd ends such a session only after
# 60-90 s, and until then every new one was turned away with the panel dark: 92 s on 2026-12-25, when the gear left P during
# a model preparation and the comma set its USB up anew. Before the first frame it may still be loading its own side.
SILENT = 3.
STARTING = 15.
LATE = .4  # s after the camera took it, with the way to the panel: a picture this late is not sent any more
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


def put(pipe, data, limit=1.):
  """All of it, or an error: a Jetson that takes nothing must not keep this program from ending when the manager says so."""
  end, data = time.monotonic() + limit, memoryview(data)
  os.set_blocking(pipe.fileno(), False)
  while data:
    if not select.select([], [pipe], [], max(0., end - time.monotonic()))[1]:
      raise TimeoutError('HUD data')
    try:
      data = data[os.write(pipe.fileno(), data):]
    except BlockingIOError:
      pass


def put_messages(pipe, kind, messages, patience):
  """(raw, epoch, sequence) of the extras. What does not go through in time, or before this program has to end, is left out: the
  car's data go first, and a receiver goes on with the next message that is whole."""
  end = time.monotonic() + patience
  for message in messages:
    for fragment in hud_navi.fragments(*message):
      left = end - time.monotonic()
      if stop.asked or left <= 0. or not select.select([], [pipe], [], left)[1]:
        return
      put(pipe, SIZE.pack(kind | len(fragment)) + fragment, max(left, .4))  # one that has begun has to be finished


def send_frame(proc, data, limit=1.5):
  end = time.monotonic() + limit
  put(proc.stdin, SIZE.pack(len(data)) + data, limit)
  if not select.select([proc.stdout], [], [], max(0., end - time.monotonic()))[0]:
    raise TimeoutError('HUD response')
  response = proc.stdout.read(1)
  if response not in (b'0', b'1', b'2', b'3'):  # no display wanted, not connected, connected, and it shows the road camera
    raise ConnectionError('HUD disconnected')
  return response


class Road:
  """The road camera's recording, sent on as encoderd makes it for the drive: no more work here than to pass it on. And the
  roads around the car (hud_map.py)."""
  def __init__(self):
    from openpilot.cereal import messaging
    self.poller = messaging.Poller()
    self.sock = messaging.sub_sock('roadEncodeData', self.poller, conflate=False)
    self.epoch, self.seq = time.monotonic_ns(), 0
    self.map = hud_map.MapSource()

  def ready(self, wait=0., way=0.):
    """What is there, or the first that comes within wait s. way: s that it takes to the panel at present."""
    seen = self.poller.poll(int(wait * 1000))
    ready = [raw for _ in range(8 if seen else 0) if (raw := self.sock.receive(non_blocking=True)) is not None and not self.old(raw, way)]
    if (raw := self.map.take()) is not None:
      ready.append(raw)
    return ready

  @staticmethod
  def old(raw, way):
    """The panel does not know the comma's clock, and can only tell when one takes longer than others (hud_road.Delay)."""
    from openpilot.cereal import log
    with log.Event.from_bytes(raw) as event:
      return time.monotonic_ns() - event.roadEncodeData.idx.timestampEof > (LATE - way) * 1e9

  def send(self, pipe, ready):
    first, self.seq = self.seq + 1, self.seq + len(ready)
    put_messages(pipe, ROAD, ((raw, self.epoch, first + n) for n, raw in enumerate(ready)), .1)

  def close(self):
    self.map.close()


class RoadLink:
  """Road while the Jetson shows it. It is an extra: when it fails, the rest of the cluster goes on without it."""
  def __init__(self):
    self.road, self.retry = None, 0.
    self.way = 0.  # s that the last snapshot and its answer took

  def want(self, wanted):
    if not wanted:
      self.close()
    elif self.road is None and time.monotonic() >= self.retry:
      self._try(self._open)

  def pump(self, proc, wait=0.):
    ready = self._try(lambda: self.road.ready(wait, self.way)) if self.road is not None else None
    if ready:
      self.road.send(proc.stdin, ready)  # An error here is one of the link itself.
    return ready is not None

  def _open(self):
    self.road = Road()

  def _try(self, action):
    try:
      return action()
    except Exception as exc:
      print(f'Road camera for the Jetson: {exc!r}', flush=True)
      self.close()
      self.retry = time.monotonic() + 10.

  def close(self):
    road, self.road = self.road, None
    if road is not None:
      road.close()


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
  end = time.monotonic() + 1.5  # The manager kills this program after 5 s, and the frame before takes up to 1.5 s, as does closing.
  while time.monotonic() < end:
    data = vehicle.packet()
    if data is None:
      time.sleep(.02)
    elif send_frame(proc, data, max(.1, end - time.monotonic())) == b'0':
      return


def session(command, params):
  vehicle = None
  media, road = None, RoadLink()
  connected = False
  proc = subprocess.Popen([*command, REMOTE], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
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
        wait = max(.001, min(.02, vehicle.next_send - time.monotonic()))
        if not road.pump(proc, wait):
          time.sleep(wait)
        continue
      # At most one outstanding snapshot. Never replay an old SSH backlog after a disconnect.
      began = time.monotonic()
      state = send_frame(proc, data)
      road.way = time.monotonic() - began
      if (state in (b'2', b'3')) != connected:
        vehicle.connected = connected = state in (b'2', b'3')
        params.put_bool('ClusterHudConnected', connected)
      if state == b'0':
        return
      if stop.asked:
        continue
      road.want(state == b'3' and params.get_int('ClusterHudDisplayMode') == 4)
      road.pump(proc)
      need_media = connected and (params.get_bool('IsOnroad') or params.get_int('ClusterHudDebug') > 0)
      if need_media and media is None:
        from openpilot.cereal import messaging
        media = messaging.sub_sock('carrotNaviMedia', conflate=False, timeout=0)
        epoch, seq = time.monotonic_ns(), 0
      elif not need_media:
        media = None
      if media is not None:
        messages = []
        while len(messages) < 8 and (raw := media.receive(non_blocking=True)) is not None:
          seq += 1
          messages.append((raw, epoch, seq))
        put_messages(proc.stdin, MEDIA, messages, .5)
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
    road.close()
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


def receive(source, output, video=False):
  """video: the comma can send the road camera's pictures, and does when it is answered b'3'."""
  import fcntl
  with (RUN / 'receiver.lock').open('w') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    media, road = hud_navi.HostForwarder(), hud_navi.HostForwarder(hud_road.ADDRESS, patience=.02)
    first = True
    last = 0.
    try:
      signal.setitimer(signal.ITIMER_REAL, STARTING)  # its signal ends this program
      while raw := source.read(SIZE.size):
        length, = SIZE.unpack(raw)
        size = length & ~(MEDIA | ROAD)
        if size > hud.MAX_HUD_BYTES:
          raise ValueError('HUD size')
        data = source.read(size)
        if len(data) != size:
          raise ValueError('short HUD frame')
        signal.setitimer(signal.ITIMER_REAL, STARTING if first and not data else SILENT)
        if length != size:
          (media if length & MEDIA else road).send(data)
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
        connected = (RUN / 'connected').exists()
        output.write(b'0' if not active else b'1' if not connected else b'3' if video and (RUN / 'road').exists() else b'2')
        output.flush()
    finally:
      signal.setitimer(signal.ITIMER_REAL, 0)
      PACKET.unlink(missing_ok=True)
      media.close()
      road.close()


if __name__ == '__main__':
  receive(sys.stdin.buffer, sys.stdout.buffer, 'video' in sys.argv[1:])
