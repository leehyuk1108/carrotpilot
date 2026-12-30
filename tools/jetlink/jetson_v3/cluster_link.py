"""WIP-FR display data over the enrolled USB SSH connection, independent of model inference."""
from collections import deque
import fcntl
import json
import os
from pathlib import Path
import queue
import select
import signal
import socket
import struct
import subprocess
import sys
import termios
import threading
import time

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
import hud_map
import hud_marks
import hud_navi
import hud_protocol as hud
import hud_road
import hud_sides
import hud_window

# 'video' says that this comma can send the camera's pictures. A Jetson of before that takes no notice of it, and never answers b'3'.
# That it takes back what was found on the road in them is in its snapshots (hud_marks.ASKED), not here: a Jetson with an older nap.py
# would take another command for somebody else's, and never sleep.
REMOTE = '/usr/bin/python3 -IB /opt/hl-cluster/tools/jetlink/jetson_v3/cluster_link.py video'
RUN = Path('/run/hl-cluster')
LINK = Path('/dev/shm/carrot-jetlink.json')  # jetlinkd
PACKET = RUN / 'snapshot'
SIZE = struct.Struct('!I')
# Added to the size of what is no snapshot: the navigation app's pictures, the road camera's, the driver camera's. A Jetson of before the
# last does not know it, and never asks for them (RoadMarks.driverCamera, WINDOW).
MEDIA, ROAD, DRIVER = 0x80000000, 0x40000000, 0x20000000
WINDOW = b'6'  # before an answer to a snapshot that asks for it (hud_window.ASKED): the panel's window view takes the driver camera's pictures
# s without a word from the comma, which normally sends every 0.2 s or faster: its cable is gone. sshd ends such a session only after
# 60-90 s, and until then every new one was turned away with the panel dark: 92 s on 2026-12-25, when the gear left P during
# a model preparation and the comma set its USB up anew. Before the first frame it may still be loading its own side.
SILENT = 3.
STARTING = 15.
LATE = .4  # s after the camera took it, with the way to the panel: a picture this late is not sent any more
ROADS_KEPT = 3.  # s that the roads around go on after the panel does not ask for them any more: it may be changing over
GAP = .5  # s between two packets: the display takes one this old for no data (hud_protocol.read_snapshot)
EXTRA = ('ClusterHudOutput', 'ClusterHudDisplayMode', 'ClusterHudEncoder', 'ClusterHudFps',
         'ClusterScreenPreview', 'ClusterNaviMapTheme', 'ClusterNaviMapType', 'ClusterNaviMapFps',
         'ClusterHudVehicleSlot1', 'ClusterHudVehicleSlot2', 'ClusterHudVehicleSlot3', 'ClusterHudVehicleSlot4',
         'NavdyAmbientDarkOff', 'IsOffroad', 'JetsonSleep', 'ClusterHudBlinkerWindow', 'ClusterHudWindowArea',
         'ClusterHudSportGas')


class FrontCamera:
  """Cars, trucks, motorcycles and people, as a GM's front camera tells them on the car's bus 1: the newest CAN frame of each, for
  the Jetson has none. It listens once and for as long as this program runs: only so many may listen to 'can' at all, a listener that
  goes is still counted, and with one too many everybody has to begin again."""
  READ, LOOK = 500, 40  # messages at once: the last ones of a drive that nobody asked for go by unread, and are not looked into

  def __init__(self):
    self.sock = self.picker = None
    self.seen = {}

  def read(self):
    """[[address, 8 bytes in hex, logMonoTime], ...]"""
    if self.sock is None:
      from cluster_gm_camera import GM_CAMERA_BUS, GM_CAMERA_OBJECT_ADDRS
      from cluster_raw_can import RawCanPicker
      from openpilot.cereal import messaging
      self.picker = RawCanPicker({GM_CAMERA_BUS: GM_CAMERA_OBJECT_ADDRS})
      self.sock = messaging.sub_sock('can', conflate=False, timeout=0)
    raws = deque(maxlen=self.LOOK)
    for _ in range(self.READ):
      raw = self.sock.receive(non_blocking=True)
      if raw is None:
        break
      raws.append(raw)
    frames = self.picker.pick_fast(list(raws))
    if frames is None:  # one is not as they always are: without it, for the slow way takes too long here
      frames = [frame for raw in raws for frame in self.picker.pick_fast([raw]) or ()]
    now = time.monotonic()
    self.seen = {k: v for k, v in self.seen.items() if -.1 < now - v[2] / 1e9 < GAP}
    for _, address, mono, data in frames:  # of those that came at once the last one is the newest
      if len(data) == 8 and -.1 < now - mono / 1e9 < GAP and (address not in self.seen or self.seen[address][2] <= mono):
        self.seen[address] = address, data.hex(), mono
    return list(self.seen.values())


front_camera = FrontCamera()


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
    self.map = None
    self.car = None, ''
    self.memory = None

  def junctions(self, wanted):
    """What the road map has ahead, for the road marks alone: the panel must not wait for it, nor fail with it."""
    try:
      if self.map is None and wanted:
        from openpilot.selfdrive.carrot.road_marks.junctions import Reader
        self.map = Reader()
      return self.map.read(wanted) if self.map is not None else None
    except Exception:
      return None

  def brand(self):
    """The car's. It is said once a minute only, and may have been said just before this was started."""
    if said := self.sm['carParams'].brand:
      return said
    saved = self.settings.get('CarParams')
    if saved != self.car[0]:
      self.car = saved, ''
      if saved:
        import base64
        from openpilot.cereal import car
        with car.CarParams.from_bytes(base64.b64decode(saved)) as told:
          self.car = saved, told.brand
    return self.car[1]

  def gm_camera(self, onroad):
    """What a GM's front camera says is ahead: see FrontCamera"""
    try:
      return front_camera.read() if onroad and self.connected and self.brand() == 'gm' else None
    except Exception:  # the panel goes on without it, as with the map
      return None

  def phone_light(self, onroad):
    """The traffic light that the phone tells of, as it is in the comma's shared memory: cluster_live reads the same there"""
    try:
      if self.memory is None:
        from openpilot.common.params import Params
        self.memory = Params('/dev/shm/params')
      raw = self.memory.get('TrafficLight') if onroad and self.connected else None
      raw = raw.encode() if isinstance(raw, str) else raw
      return raw if raw and len(raw) <= 1024 else None
    except Exception:  # the panel goes on without it, as with the map
      return None

  def window_view(self, onroad):
    """Whether the panel is to show the window on the side of the turn signal (cluster_window.py)"""
    from cluster_window import MODES, ON_PARAM
    try:
      return onroad and self.connected and self.params.get_bool(ON_PARAM) and self.params.get_int('ClusterHudDisplayMode') in MODES
    except Exception:  # not built since the setting is there
      return False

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
    if light := self.phone_light(onroad):
      record['params']['TrafficLight'] = base64.b64encode(light).decode()
    else:
      record['params'].pop('TrafficLight', None)     # they are the same params from one time to the next
    link = jetlinkd()
    marks = hud_marks.wanted(onroad, self.params.get_int('ClusterHudDisplayMode'), self.connected,
                             self.params.get_int('AutoTurnControl'))
    record.update(door=self.screens.read_door(), saved=self.snapshot, readings=self.offroad(),
                  errand=link.get('errand') is True, driver=link.get('driver') is True,
                  road_marks=marks, junctions=self.junctions(marks), gm_camera=self.gm_camera(onroad),
                  window_view=self.window_view(onroad))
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


def drained(pipe, end):
  """Whether ssh has taken all that was put there, by end"""
  while any(fcntl.ioctl(pipe, termios.FIONREAD, bytes(4))):
    if stop.asked or time.monotonic() >= end:
      return False
    time.sleep(.001)
  return True


def put_messages(pipe, kind, messages, patience):
  """(raw, epoch, sequence) of the extras. What does not go through in time, or before this program has to end, is left out: the
  car's data go first, and a receiver goes on with the next message that is whole. Each fragment goes into an empty pipe, which takes it
  as a whole: one that is stuck half way would end the session, and the car's data with it."""
  end = time.monotonic() + patience
  for message in messages:
    for fragment in hud_navi.fragments(*message):
      left = end - time.monotonic()
      if stop.asked or left <= 0. or not select.select([], [pipe], [], left)[1] or not drained(pipe, end):
        return
      put(pipe, SIZE.pack(kind | len(fragment)) + fragment, max(left, .4))  # one that has begun has to be finished


def take(pipe, size, end):
  data = b''
  while len(data) < size:
    if not select.select([pipe], [], [], max(0., end - time.monotonic()))[0]:
      raise TimeoutError('HUD response')
    if not (part := pipe.read(size - len(data))):
      raise ConnectionError('HUD disconnected')
    data += part
  return data


class Answer(bytes):
  """The Jetson's. window: its panel takes the driver camera's pictures for the window view"""
  window = False


def send_frame(proc, data, limit=1.5):
  """b'0': no display wanted, b'1': not connected, b'2': connected, b'3': and it shows the road camera, or in mode 5 the roads
  around. b'4' and b'5' are b'2' and b'1' with what is on the road, if there is something new: the road camera's pictures are looked at."""
  end = time.monotonic() + limit
  put(proc.stdin, SIZE.pack(len(data)) + data, limit)
  response = take(proc.stdout, 1, end)
  if window := response == WINDOW:
    response = take(proc.stdout, 1, end)
  if response not in (b'0', b'1', b'2', b'3', b'4', b'5'):
    raise ConnectionError('HUD disconnected')
  if response in (b'4', b'5'):
    size, = SIZE.unpack(take(proc.stdout, SIZE.size, end))
    if size > hud.MAX_HUD_BYTES:
      raise ValueError('HUD size')
    response += take(proc.stdout, size, end)
  answer = Answer(response)
  answer.window = window
  return answer


class Road:
  """The road camera's recording, sent on as encoderd makes it for the drive: no more work here than to pass it on. And the
  roads around the car (hud_map.py), which only the AR view and the FFSD cluster show."""
  def __init__(self):
    self.poller = self.sock = self.map = None
    self.epoch, self.seq = time.monotonic_ns(), 0

  def want(self, pictures, roads):
    """One of them goes on as it was while the other comes or goes: the map knows the way through a tunnel, and pictures that begin
    anew are none until the next whole one."""
    if pictures and self.sock is None:
      from openpilot.cereal import messaging
      self.poller = messaging.Poller()
      self.sock = messaging.sub_sock('roadEncodeData', self.poller, conflate=False)
    elif not pictures:
      self.poller = self.sock = None
    if roads and self.map is None:
      self.map = hud_map.MapSource()
    elif not roads:
      self.close()

  def ready(self, wait=0., way=0.):
    """What is there, or the first that comes within wait s. way: s that it takes to the panel at present."""
    seen = self.poller.poll(int(wait * 1000)) if self.poller is not None else ()
    ready = [raw for _ in range(8 if seen else 0) if (raw := self.sock.receive(non_blocking=True)) is not None and not self.old(raw, way)]
    if self.map is not None and (raw := self.map.take()) is not None:
      ready.append(raw)
    return ready

  @staticmethod
  def old(raw, way):
    """Or it will be when it gets there. What is held up only after this, the panel leaves out (hud_road)."""
    from openpilot.cereal import log
    with log.Event.from_bytes(raw) as event:
      return time.monotonic_ns() - getattr(event, event.which()).idx.timestampEof > (LATE - way) * 1e9

  def send(self, pipe, ready):
    first, self.seq = self.seq + 1, self.seq + len(ready)
    put_messages(pipe, ROAD, ((raw, self.epoch, first + n) for n, raw in enumerate(ready)), .1)

  def close(self):
    known, self.map = self.map, None
    if known is not None:
      known.close()


class RoadLink:
  """Road while the Jetson shows it or looks at it. It is an extra: when it fails, the rest of the cluster goes on without it."""
  def __init__(self):
    self.road, self.retry, self.pictures = None, 0., False
    self.roads_at = 0.
    self.way = 0.  # s that the last snapshot and its answer took

  def want(self, pictures, roads=True):
    self.pictures, now = pictures, time.monotonic()
    if roads:
      self.roads_at = now
    else:                                         # without the map's source the way through a tunnel would be lost
      roads = getattr(self.road, 'map', None) is not None and now - self.roads_at < ROADS_KEPT
    if not (pictures or roads):
      self.close()
    elif self.road is not None or time.monotonic() >= self.retry:
      self._try(lambda: self._show(pictures, roads))

  def pump(self, proc, wait=0.):
    """Whether it has waited for wait s, or until a picture came."""
    ready = self._try(lambda: self.road.ready(wait, self.way)) if self.road is not None else None
    if ready:
      self.road.send(proc.stdin, ready)  # An error here is one of the link itself.
    return ready is not None and self.pictures

  def _show(self, pictures, roads):
    self.road = self.road or Road()
    self.road.want(pictures, roads)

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


class DriverCamera:
  """The driver camera's recording, as encoderd makes it, while the Jetson looks through our windows in it (hud_sides.py) or its panel
  shows the window on the side of the turn signal (hud_window.py). An extra, and the last of all: what does not go through in time is left
  out, and with a slow link (no cable) there is none of it."""
  SLOW = .1  # s for a snapshot and its answer

  def __init__(self):
    self.sock, self.retry = None, 0.
    self.epoch, self.seq = time.monotonic_ns(), 0

  def want(self, wanted):
    if not wanted:
      self.sock = None
    elif self.sock is None and time.monotonic() >= self.retry:
      try:
        from openpilot.cereal import messaging
        self.sock = messaging.sub_sock(hud_sides.STREAM, conflate=False, timeout=0)
      except Exception as exc:
        print(f'Driver camera for the Jetson: {exc!r}', flush=True)
        self.retry = time.monotonic() + 10.

  def send(self, proc, way):
    """way: s that it takes to the panel at present. Returns the s this took: the car's next data wait so long"""
    messages = []
    while self.sock is not None and len(messages) < 8 and (raw := self.sock.receive(non_blocking=True)) is not None:
      if way < self.SLOW and not Road.old(raw, way):
        self.seq += 1
        messages.append((raw, self.epoch, self.seq))
    began = time.monotonic()
    if messages:
      put_messages(proc.stdin, DRIVER, messages, .1)
    return time.monotonic() - began


class Marks:
  """What the Jetson has found on the road, for the programs here (the web page): as if it had been found here."""
  def __init__(self):
    self.pub, self.said, self.asked = None, None, -1e9

  def __call__(self, raw):
    """Whether the Jetson looks for who is beside us, for which it needs the driver camera's pictures"""
    if raw:
      self._publish(raw)
    return time.monotonic() - self.asked < 1.

  def _publish(self, raw):
    try:
      from openpilot.cereal import log, messaging
      with log.Event.from_bytes(raw) as event:
        if event.which() != 'roadMarks':
          raise ValueError(event.which())
        if event.roadMarks.driverCamera:
          self.asked = time.monotonic()
      if self.pub is None:
        self.pub = messaging.PubMaster(['roadMarks'])
      self.pub.send('roadMarks', raw)
    except Exception as exc:
      if repr(exc) != self.said:
        self.said = repr(exc)
        print(f'Road marks: {self.said}', flush=True)


publish_marks = Marks()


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
    elif send_frame(proc, data, max(.1, end - time.monotonic()))[:1] == b'0':
      return


def session(command, params):
  vehicle = None
  media, road, inside = None, RoadLink(), DriverCamera()
  connected = False
  proc = subprocess.Popen([*command, REMOTE], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
  try:
    stop.busy = True
    while enabled(params) and not stop.asked:
      state = send_frame(proc, b'')[:1] if vehicle is None else None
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
      answer = send_frame(proc, data)
      state, looks = answer[:1], answer[:1] in (b'4', b'5')
      road.way = time.monotonic() - began
      if (state in (b'2', b'3', b'4')) != connected:
        vehicle.connected = connected = state in (b'2', b'3', b'4')
        params.put_bool('ClusterHudConnected', connected)
      if state == b'0':
        return
      if stop.asked:
        continue
      driver = publish_marks(answer[1:])
      shown = looks or state == b'3'
      mode = params.get_int('ClusterHudDisplayMode') if shown else 0
      road.want(looks or shown and mode == 4, shown and mode in (3, 4, 5))         # 3 is 5 (cluster_config)
      road.pump(proc)
      inside.want(looks and driver or getattr(answer, 'window', False))
      taken = inside.send(proc, road.way)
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
        put_messages(proc.stdin, MEDIA, messages, .5 - taken)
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


class RoadForwarder:
  """On to the reader of the panel's program, by a thread of its own. The socket holds only a few packets, and only every 20th picture is
  a whole one: with one packet lost there is none for up to a second (2026-12: the panel changed to the drawn road and back). A reader
  that is behind for a moment gets all of them, and does not hold the car's data up."""
  PACKETS = 128  # of 32 KB at most: 2 s and more
  PATIENCE = 1.5  # s. With no picture for this long the panel shows the drawn road anyway.

  def __init__(self, address=hud_road.ADDRESS):
    self.packets, self.closing = queue.Queue(self.PACKETS), False
    self.forward = hud_navi.HostForwarder(address, patience=self.PATIENCE)
    self.thread = threading.Thread(target=self._run, name='road-forward', daemon=True)
    try:
      self.thread.start()
    except RuntimeError:
      self.forward.close()
      raise

  def _run(self):
    while (packet := self.packets.get()) is not None and not self.closing:
      self.forward.send(packet)

  def send(self, packet):
    try:
      self.packets.put_nowait(packet)
    except queue.Full:
      pass  # The reader goes on with the next whole picture.

  def close(self):
    self.closing = True
    try:
      self.packets.put_nowait(None)
    except queue.Full:
      pass  # It sees closing at the next one.
    self.thread.join(timeout=.05)  # The next link needs the lock of this one.
    self.forward.close()


def road_forwarder(video, address=hud_road.ADDRESS):
  if video:
    try:
      return RoadForwarder(address)
    except RuntimeError as exc:  # The car's data are what counts.
      print(f'Road pictures: {exc!r}', file=sys.stderr, flush=True)
  return hud_navi.HostForwarder(address, patience=.02)


def marks_forwarder(address=hud_marks.ADDRESS):
  """None: it cannot be. The panel gets all else."""
  try:
    return road_forwarder(True, address)
  except OSError as exc:
    print(f'Road marks: {exc!r}', file=sys.stderr, flush=True)
    return None


def receive(source, output, video=False):
  """video: the comma can send the road camera's pictures, and does when it is answered b'3'. One whose snapshots ask for what is found in
  them (hud_marks.ASKED) gets that with b'4', or b'5' without a panel. For WINDOW before it see there."""
  import fcntl
  with (RUN / 'receiver.lock').open('w') as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    media, road = hud_navi.HostForwarder(), road_forwarder(video)
    keeper, seer, sides, view = hud_marks.Keeper(RUN), None, None, None
    first = True
    last = 0.
    try:
      signal.setitimer(signal.ITIMER_REAL, STARTING)  # its signal ends this program
      while raw := source.read(SIZE.size):
        length, = SIZE.unpack(raw)
        size = length & ~(MEDIA | ROAD | DRIVER)
        if size > hud.MAX_HUD_BYTES:
          raise ValueError('HUD size')
        data = source.read(size)
        if len(data) != size:
          raise ValueError('short HUD frame')
        signal.setitimer(signal.ITIMER_REAL, STARTING if first and not data else SILENT)
        if length & DRIVER:
          if sides is None and seer is not None and (RUN / 'sides-ready').exists():
            sides = marks_forwarder(hud_sides.ADDRESS)
          for one in (sides, view):
            if one is not None:
              one.send(data)
          continue
        if length != size:
          (media if length & MEDIA else road).send(data)
          if seer is not None and not length & MEDIA:
            seer.send(data)
          continue
        if data:
          keeper.want(video and hud_marks.ASKED in data)
          if (keeper.process is not None) != (seer is not None):
            if seer is None:
              seer = marks_forwarder()
              if seer is None:
                keeper.give_up()
            else:
              seer.close()
              seer = None
              if sides is not None:
                sides.close()
                sides = None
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
        looks = active and connected and hud_window.ASKED in data and (RUN / 'window').exists()
        if looks and view is None:
          view = marks_forwarder(hud_window.ADDRESS)
        elif not looks and view is not None and data:
          view.close()
          view = None
        if looks and view is not None:
          output.write(WINDOW)
        if active and keeper.ready:
          found = keeper.answer()
          output.write((b'4' if connected else b'5') + SIZE.pack(len(found)) + found)
        else:
          output.write(b'0' if not active else b'1' if not connected else b'3' if video and (RUN / 'road').exists() else b'2')
        output.flush()
    finally:
      signal.setitimer(signal.ITIMER_REAL, 0)
      PACKET.unlink(missing_ok=True)
      keeper.close()
      media.close()
      road.close()
      for one in (seer, sides, view):
        if one is not None:
          one.close()


if __name__ == '__main__':
  receive(sys.stdin.buffer, sys.stdout.buffer, 'video' in sys.argv[1:])
