"""The comma's road camera on the display host: its recording (HEVC) as cluster_link receives it, decoded for cluster_ar_draw,
and the roads around the car (hud_map.py), which come between the pictures."""
import queue
import socket
import threading
import time

import hud_map
from hud_navi import CHUNK, HEADER, Assembler

ADDRESS = '\0carrot-jetlink-road'
KEYFRAME = 8  # V4L2_BUF_FLAG_KEYFRAME
WAITING = 40  # messages not read yet
LATE = .4  # s that a picture has been held up on its way or waited to be decoded: go on with the next whole one


class Delay:
  """When a picture would have arrived had nothing held it up. The two computers' clocks have nothing to do with each other, so this
  goes by the quickest picture so far; how late that one was at most, the comma knows (cluster_link.LATE)."""
  DRIFT = 1e-5  # s a picture, 200 millionths: more than two clocks drift apart
  ANEW = 5.     # s, longer than a session lives with a link that is held up: one of the two has slept or started anew

  def __init__(self):
    self.least = None

  def due(self, taken, arrived):
    took = arrived - taken
    if self.least is None or abs(took - self.least) > self.ANEW:
      self.least = took
    self.least = min(took, self.least + self.DRIFT)
    return taken + self.least


class RoadVideo:
  """While it is open, wanted exists: cluster_link asks the comma for the pictures by it."""
  def __init__(self, wanted, address=ADDRESS):
    from cluster_map import RoadMap
    self.wanted = wanted
    self.frame = None
    self.failed = False  # it has ended by itself and has to be made anew
    self.map = RoadMap()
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
                    for run, name in ((self._receive, 'road-receive'), (self._decode, 'road-decode'))]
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

  def latest(self):
    """The newest cluster_ar.Picture or None. It stays the same until the next one."""
    return self.frame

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

  def _decode(self):
    import av
    import numpy as np
    from cluster_ar import Picture, Steady
    from openpilot.cereal import log
    av.CodecContext.create('hevc', 'r')  # an error if this computer cannot read them
    with self.lock:
      if self.stopped.is_set() or self.failed:
        return
      self.wanted.touch()
    codec = last = said = None
    steady, last_t, delay = Steady(), 0., Delay()
    while not self.stopped.is_set():
      try:
        epoch, _, raw, arrived = self.pending.get(timeout=.2)
      except queue.Empty:
        continue
      try:
        if hud_map.is_map(raw):
          hud_map.read(raw, self.map, arrived)
          continue
        with log.Event.from_bytes(raw) as event:
          if event.which() != 'roadEncodeData':
            continue
          road = event.roadEncodeData
          index, key = road.idx, bool(road.idx.flags & KEYFRAME)
          if last != (epoch, index.encodeId - 1):
            codec = None
          last = epoch, index.encodeId
          t = index.timestampEof / 1e9
          arrived = delay.due(t, arrived)
          if time.monotonic() - arrived > LATE:
            codec = None
            continue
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
            if picture.format.name != 'yuv420p':
              picture = picture.reformat(format='yuv420p')
            planes = tuple(np.frombuffer(plane, np.uint8) for plane in picture.planes)
            strides = tuple(plane.line_size for plane in picture.planes)
            width, height = picture.width, picture.height
            luma = planes[0][:strides[0] * height].reshape(height, strides[0])[:, :width]
            lift = steady.update(luma, t - last_t)
            last_t = t
            light = float(luma[int(height * .26):int(height * .74):8, ::8].mean())
            self.frame = Picture(int(index.frameId), t, (width, height), planes, strides, lift, light, arrived)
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
