"""The comma's road camera on the display host: its recording (HEVC) as cluster_link receives it, decoded for cluster_ar_draw,
and the roads around the car (hud_map.py), which come between the pictures.

Both are read in a program of their own (this file). In the panel's, a tile of a city took 50 ms from its drawing whenever one came,
and the drawing took them from the pictures (2026-12).
"""
from dataclasses import replace
import json
import math
import mmap
from multiprocessing.connection import Connection
import os
from pathlib import Path
import queue
import select
import socket
import subprocess
import sys
import tempfile
import threading
import time

import hud_map
from hud_navi import CHUNK, HEADER, Assembler
from hud_protocol import clock

ADDRESS = '\0carrot-jetlink-road'
KEYFRAME = 8  # V4L2_BUF_FLAG_KEYFRAME
WAITING = 40  # messages not read yet
LATE = .5  # s from the camera to here: held up on its way, or waited to be decoded. It is not shown, but the ones after it need it


SLOTS, SLOT = 6, 4 << 20  # pictures at a time in the shared memory, bytes for one: 1928x1208 takes 3.6 MB
TOLD = SLOTS * SLOT       # after them numbers: what this computer's clock shows more than the comma's, the place that the panel draws
SHARED = TOLD + mmap.PAGESIZE  # from, and which picture is in each place
START = 'import json, sys; *given, sys.path[:] = json.loads(sys.argv[1]); import hud_road; hud_road.serve(*given)'
FORGET = 10.  # s after which a tile is told again, should the panel's program not have it any more


class RoadVideo:
  """cluster_ar_draw's side of the reader's program. While it is open, wanted exists: cluster_link asks the comma for the pictures
  by it. Starting and ending the program is the thread's work, as the drawing must not wait for it."""
  newest = None  # its thread: a new one begins when the one before has ended

  def __init__(self, wanted, address=ADDRESS, pictures=True):
    """pictures: not only the roads around"""
    from cluster_map import RoadMap
    self.pictures = pictures
    self.wanted = Path(wanted)
    self.held = self.given = None, -1, 0  # the newest picture, its place and its number; and the one that latest() gave
    self.failed = False   # it has ended by itself and has to be made anew
    self.map = RoadMap()
    self.closing, self.process = False, None
    file = tempfile.TemporaryFile(dir='/dev/shm' if os.path.isdir('/dev/shm') else None)
    try:
      file.truncate(SHARED)
      self.memory = mmap.mmap(file.fileno(), SHARED)
      self.told = memoryview(self.memory)[TOLD:TOLD + 8 * (2 + SLOTS)].cast('d')
      self.told[0], self.told[1] = math.nan, -1.
      self.thread = threading.Thread(target=self._run, args=(RoadVideo.newest, address, file), name='road-listen', daemon=True)
      self.thread.start()
    except RuntimeError as exc:
      file.close()
      raise OSError(str(exc)) from exc
    except OSError:
      file.close()
      raise
    RoadVideo.newest = self.thread

  @property
  def shift(self):
    """What this computer's clock shows more than the comma's, or None."""
    return clock.shift

  def latest(self):
    """The newest cluster_ar.Picture or None. It stays as it is until the next call."""
    self.told[0] = math.nan if clock.shift is None else clock.shift
    held = self.held
    self.told[1] = held[1]
    if held[0] is not None and self.told[2 + held[1]] != held[2]:  # another one is there already, and will be told in a moment
      self.told[1] = self.given[1]
    else:
      self.given = held
    return self.given[0]

  def _run(self, before, address, file):
    try:
      with file:
        if before is not None:
          before.join(timeout=5)
        ours, theirs = os.pipe()
        with Connection(ours, writable=False) as pipe:
          try:
            if self.closing:
              return
            self.process = subprocess.Popen(
              [sys.executable, '-Bsuc', START, json.dumps([str(self.wanted), address, file.fileno(), theirs, self.pictures, sys.path])],
              stdin=subprocess.PIPE, pass_fds=(file.fileno(), theirs))
            if self.closing:  # and close() has not seen it yet
              return
          finally:
            os.close(theirs)
          self._listen(pipe)
    except EOFError:
      pass
    except Exception as exc:
      print(f'Road camera: {exc!r}', flush=True)
    finally:
      self._end()
      self.failed = not self.closing

  def _listen(self, pipe):
    import numpy as np
    while True:
      kind, *what = pipe.recv()
      if kind == 'picture':
        picture, place, number = what
        sizes = [stride * rows for stride, rows in zip(picture.strides, (picture.size[1], *[picture.size[1] // 2] * 2), strict=True)]
        planes = tuple(np.frombuffer(self.memory, np.uint8, size, place * SLOT + sum(sizes[:n])) for n, size in enumerate(sizes))
        self.held = replace(picture, planes=planes), place, number
      elif kind != 'put' or not self.map.has(*what[:2]):
        getattr(self.map, kind)(*what)

  def _end(self):
    if self.process is not None:
      self.process.kill()
      self.process.wait()
      self.process.stdin.close()
    self.wanted.unlink(missing_ok=True)

  def close(self):
    self.closing = True
    if self.process is not None:
      self.process.kill()  # it has nothing to save, and _end takes the rest away


class RoadReader:
  """Reads them, in the program of its own."""
  def __init__(self, wanted, address=ADDRESS, road_map=None, shift=lambda: clock.shift, plain=False, pictures=True,
               stream='roadEncodeData'):
    """plain: only the pictures (hud_marks.py), not what it takes to show them, nor the map. pictures: or only the map. stream: whose pictures"""
    self.wanted, self.stream = wanted, stream
    self.frame = None
    self.failed = False  # it has ended by itself
    self.plain = plain
    if not plain:
      from cluster_map import RoadMap
      self.map = road_map or RoadMap()
    self.shift = shift
    self.stopped, self.lock = threading.Event(), threading.Lock()
    self.pending = queue.Queue(WAITING)
    self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024 * 1024)
    try:
      self.sock.bind(address)
      self.sock.settimeout(.2)
    except OSError:
      self.sock.close()
      raise
    # The socket holds only a few packets, fewer than a whole picture takes, so nothing else may keep its reader.
    self.threads = [threading.Thread(target=self._run, args=(run,), name=name, daemon=True)
                    for run, name in ((self._receive, 'road-receive'), (self._decode if pictures else self._read, 'road-decode'))]
    for thread in self.threads:
      thread.start()

  def _run(self, work):
    try:
      work()
    except Exception as exc:
      print(f'Road camera: {exc!r}', flush=True)
    if not self.stopped.is_set():
      self.failed = True
      with self.lock:
        self.wanted.unlink(missing_ok=True)

  def show(self, picture):
    self.frame = picture

  def _receive(self):
    assembler = Assembler()
    while not self.stopped.is_set():
      try:
        packet = self.sock.recv(CHUNK + HEADER.size + 1)
      except TimeoutError:
        continue
      except OSError:
        return
      now = time.monotonic()
      complete = assembler.feed(packet, now)
      if complete is None:
        continue
      try:
        self.pending.put_nowait((*complete, now))
      except queue.Full:
        pass  # The gap makes the decoder wait for the next whole picture.

  def _ready(self):
    """From now on the comma may send. False: it is over already."""
    with self.lock:
      if self.stopped.is_set() or self.failed:
        return False
      self.wanted.touch()
    return True

  def _read(self):
    """The map alone. The pictures are there for somebody else (hud_marks.py)."""
    said = None
    if not self._ready():
      return
    while not self.stopped.is_set():
      try:
        _, _, raw, arrived = self.pending.get(timeout=.2)
        if hud_map.is_map(raw):
          hud_map.read(raw, self.map, arrived)
      except queue.Empty:
        continue
      except Exception as exc:
        if str(exc) != said:
          said = str(exc)
          print(f'Road map: {exc!r}', flush=True)

  def _decode(self):
    import av
    import numpy as np
    from cluster_ar import Flow, Picture, Steady
    from openpilot.cereal import log
    av.CodecContext.create('hevc', 'r')  # an error if this computer cannot read them
    if not self._ready():
      return
    codec = last = said = None
    steady, last_t, flow = Steady(), 0., Flow()
    while not self.stopped.is_set():
      try:
        epoch, _, raw, arrived = self.pending.get(timeout=.2)
      except queue.Empty:
        continue
      try:
        if hud_map.is_map(raw):
          if not self.plain:
            hud_map.read(raw, self.map, arrived)
          continue
        with log.Event.from_bytes(raw) as event:
          if event.which() != self.stream:
            continue
          road = getattr(event, self.stream)
          index, key = road.idx, bool(road.idx.flags & KEYFRAME)
          if last != (epoch, index.encodeId - 1):
            codec = None
          last = epoch, index.encodeId
          t = index.timestampEof / 1e9
          if (shift := self.shift()) is None:  # nobody can say how old it is
            codec = None
            continue
          taken = min(arrived, t + shift)
          if len(road.data) != index.len:
            raise ValueError('Length')
          if key and codec is None:
            codec = av.CodecContext.create('hevc', 'r')
            codec.thread_count = 1
          if codec is None:
            continue
          packet = av.Packet((bytes(road.header) if key else b'') + bytes(road.data))
          packet.pts = index.frameId
          for picture in codec.decode(packet):
            if picture.is_corrupt:
              raise ValueError('Damaged')
            now = time.monotonic()
            until, settled = (0., False) if self.plain else flow.came(t, taken, now)
            if now - taken > LATE:  # by now
              continue
            if picture.format.name != 'yuv420p':
              picture = picture.reformat(format='yuv420p')
            planes = tuple(np.frombuffer(plane, np.uint8) for plane in picture.planes)
            strides = tuple(plane.line_size for plane in picture.planes)
            width, height = picture.width, picture.height
            if self.plain:
              self.show(Picture(int(index.frameId), t, (width, height), planes, strides, taken=taken))
              continue
            luma = planes[0][:strides[0] * height].reshape(height, strides[0])[:, :width]
            lift = steady.update(luma, t - last_t)
            last_t = t
            light = float(luma[int(height * .26):int(height * .74):8, ::8].mean())
            self.show(Picture(int(index.frameId), t, (width, height), planes, strides, lift, light, taken, until, settled))
      except Exception as exc:  # a damaged packet: go on with the next whole picture
        if not hud_map.is_map(raw):
          codec = None
        if str(exc) != said:
          said = str(exc)
          print(f'Road picture: {exc!r}', flush=True)

  def close(self):
    self.stopped.set()
    for thread in self.threads:
      thread.join(timeout=2)
    with self.lock:  # a decoder that is only now ready must not ask for pictures any more
      self.wanted.unlink(missing_ok=True)
    self.sock.close()


class Sender(Connection):
  """The pictures and the map come from two threads."""
  def __init__(self, pipe):
    super().__init__(pipe, readable=False)
    self.lock = threading.Lock()

  def send(self, what):
    with self.lock:
      super().send(what)


class Teller:
  """A RoadMap for the other program: hands on what comes, but not every tile again."""
  def __init__(self, tell):
    self.tell, self.tiles = tell, {}

  def here(self, *what):
    self.tell(('here', *what))

  def way(self, *what):
    self.tell(('way', *what))

  def has(self, place, packed):
    known, since = self.tiles.get(place, (None, 0.))
    return known == packed and time.monotonic() - since < FORGET

  def tile(self, place, packed, roads):
    from cluster_map import tile_roads
    now = time.monotonic()
    self.tiles = {old: tile for old, tile in self.tiles.items() if now - tile[1] < FORGET}
    self.tiles[place] = packed, now
    self.tell(('put', place, packed, tile_roads(place, roads)))


def serve(wanted, address, memory, pipe, pictures=True):
  """The reader's program: ends with the one that has started it."""
  shared = mmap.mmap(memory, SHARED)
  told, out, place, number = memoryview(shared)[TOLD:TOLD + 8 * (2 + SLOTS)].cast('d'), Sender(pipe), 0, 0

  def show(picture):
    nonlocal place, number
    number += 1
    while True:  # latest() first takes a place and then looks at its number, so one of the two sees the other
      place = (place + 1) % SLOTS
      was, told[2 + place] = told[2 + place], 0
      if told[1] != place:
        break
      told[2 + place] = was
    at = place * SLOT
    if sum(map(len, picture.planes)) > SLOT:
      raise ValueError('Size')
    rows = picture.size[1], picture.size[1] // 2, picture.size[1] // 2
    for plane, stride, high in zip(picture.planes, picture.strides, rows, strict=True):
      shared[at:at + stride * high] = plane[:stride * high].data
      at += stride * high
    told[2 + place] = number
    out.send(('picture', replace(picture, planes=()), place, number))
  reader = RoadReader(Path(wanted), address, Teller(out.send), lambda: None if math.isnan(told[0]) else told[0], pictures=pictures)
  reader.show = show
  while not reader.failed and not select.select([sys.stdin], [], [], .2)[0]:
    pass
  reader.close()
