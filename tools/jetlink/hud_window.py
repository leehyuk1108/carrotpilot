"""The front window on the side of the turn signal, out of the driver camera's recording, for the panel (cluster/cluster_window.py).

The comma sends the recording as long as the window is switched on, so that the picture is there as the signal comes on: only every 20th or
30th is a whole one. Until then they are only kept as they came, since the last whole one, and nothing is decoded. What the panel gets is
the part around the window. Nothing of them is written anywhere.

A program of its own, as for the road camera (hud_road.py): the drawing must not wait for a picture.
"""
from dataclasses import dataclass
import json
from multiprocessing.connection import Connection
import os
from pathlib import Path
import queue
import select
import subprocess
import sys
import threading
import time

import hud_road

ADDRESS = '\0carrot-jetlink-window'
ASKED = b'"window_view":true'  # in the comma's snapshot. No other text in it can hold these quotes.
STREAM = 'driverEncodeData'
START = 'import json, sys; *given, sys.path[:] = json.loads(sys.argv[1]); import hud_window; hud_window.serve(*given)'
TELL = .25      # s after which the program is told again what to look at
EVERY = .05     # s from one picture to the next
COST = .03      # s that one takes to be decoded, until that is known: 15 ms of a comma 4's on an Orin NX, 33 of a comma 3X's
KEPT = 90       # pictures since the last whole one: more, and something is wrong with them
LIGHT_TAU = .5  # s
AGAIN = 10.     # s until it is started once more


@dataclass(frozen=True)
class Window:
  """The part of the driver camera's picture around a window"""
  side: str
  corners: tuple      # 0..1 of the whole picture, see cluster_window
  crop: tuple         # x, y, width, height in it
  whole: tuple        # width, height
  taken: float        # when, by this computer's clock
  light: float        # 0..255, of its brightest parts
  planes: tuple = ()  # Y, U, V: rows of width, width / 2, width / 2

  @property
  def size(self):
    return self.crop[2:]

  @property
  def strides(self):
    return self.crop[2], self.crop[2] // 2, self.crop[2] // 2


class WindowVideo:
  """The panel's side. While it is open, wanted exists: cluster_link asks the comma for the recording by it."""
  newest = None  # its thread: a new one begins when the one before has ended

  def __init__(self, wanted, address=ADDRESS):
    self.wanted, self.failed, self.closing, self.process = Path(wanted), False, False, None
    self.held, self.told = None, (None, 0.)
    try:
      self.thread = threading.Thread(target=self._run, args=(WindowVideo.newest, address), name='window-listen', daemon=True)
      self.thread.start()
    except RuntimeError as exc:
      raise OSError(str(exc)) from exc
    WindowVideo.newest = self.thread

  def look(self, side, area=None):
    """side: 'left', 'right' or None, then nothing is decoded. area: cluster_window.read_area's"""
    now, process, what = time.monotonic(), self.process, (side, area)
    if side is None:
      self.held = None
    if process is None or what == self.told[0] and now - self.told[1] < TELL:
      return
    line = json.dumps([side, area, hud_road.clock.shift]).encode() + b'\n'
    try:
      os.write(process.stdin.fileno(), line)  # so short a one is written as a whole or not
      self.told = what, now
    except BlockingIOError:
      pass
    except (OSError, ValueError):  # it has ended: _run says so
      pass

  def latest(self):
    """The newest Window or None"""
    return self.held

  def _run(self, before, address):
    try:
      if before is not None:
        before.join(timeout=5)
      ours, theirs = os.pipe()
      with Connection(ours, writable=False) as pipe:
        try:
          if self.closing:
            return
          process = subprocess.Popen([sys.executable, '-Bsuc', START, json.dumps([str(self.wanted), address, theirs, sys.path])],
                                     stdin=subprocess.PIPE, pass_fds=(theirs,))
          os.set_blocking(process.stdin.fileno(), False)
          self.process = process
          if self.closing:  # and close() has not seen it yet
            return
        finally:
          os.close(theirs)
        while True:
          self._take(pipe)
    except EOFError:
      pass
    except Exception as exc:
      print(f'Window camera: {exc!r}', flush=True)
    finally:
      if self.process is not None:
        self.process.kill()
        self.process.wait()
        self.process.stdin.close()
      self.wanted.unlink(missing_ok=True)
      self.held, self.failed = None, not self.closing

  def _take(self, pipe):
    side, corners, crop, whole, taken, light = pipe.recv()
    data = memoryview(pipe.recv_bytes())
    pixels = crop[2] * crop[3]
    planes = data[:pixels], data[pixels:pixels * 5 // 4], data[pixels * 5 // 4:]
    window = Window(side, corners, crop, whole, taken, light, planes)
    if self.told[0] is not None and self.told[0][0] == side:  # not one of the other side that was still on its way
      self.held = window

  def close(self):
    self.closing = True
    if self.process is not None:
      self.process.kill()  # it has nothing to save, and _run takes the rest away


class WindowReader(hud_road.RoadReader):
  """In the program of its own"""
  def __init__(self, wanted, address, show):
    self.look, self.offset = (None, None), None  # what the panel asks for, and what this clock shows more than the comma's
    self.show_window = show
    super().__init__(wanted, address, shift=lambda: self.offset, plain=True, stream=STREAM)

  def _decode(self):
    import av
    av.CodecContext.create('hevc', 'r')  # an error if this computer cannot read them
    if not self._ready():
      return
    said, self.kept, self.last, self.codec, self.done, self.light = None, None, None, None, 0, None
    self.cost, self.between = COST, 30  # pictures from one whole one to the next
    self.wholes, self.left_out = 0, None  # how many whole ones have come, and which one's was left out for the next
    while not self.stopped.is_set():
      try:
        for message in self._came():
          self._keep(*message)
        self._show(*self.look)
      except Exception as exc:  # a damaged one: go on with the next whole one
        self.kept = self.codec = None
        if str(exc) != said:
          said = str(exc)
          print(f'Window picture: {exc!r}', flush=True)

  def _came(self):
    """All that is there, or the first that comes"""
    came = []
    try:
      came.append(self.pending.get(timeout=.05))
      while True:
        came.append(self.pending.get_nowait())
    except queue.Empty:
      return came

  def _keep(self, epoch, _sequence, raw, arrived):
    from openpilot.cereal import log
    with log.Event.from_bytes(raw) as event:
      if event.which() != self.stream:
        return
      road = getattr(event, self.stream)
      index, key = road.idx, bool(road.idx.flags & hud_road.KEYFRAME)
      follows, self.last = self.last == (epoch, index.encodeId - 1), (epoch, index.encodeId)
      if len(road.data) != index.len:
        raise ValueError('Length')
      if not follows:
        self.codec = None
      if key:
        if follows and self.kept:
          self.between = len(self.kept)
        self.kept, self.done = [], 0
        self.wholes += 1
      elif not follows or self.kept is not None and len(self.kept) >= KEPT:
        self.kept = None
      if self.kept is not None:
        self.kept.append(((bytes(road.header) if key else b'') + bytes(road.data), index.frameId, index.timestampEof / 1e9, arrived))

  def _whole_is_sooner(self):
    """Whether it is quicker to wait for the next whole picture than to go through all since the last one while more come"""
    waiting = len(self.kept)
    return waiting * self.cost > (self.between - waiting) * (EVERY - self.cost)

  def _show(self, side, area):
    """What came since the last time, as fast as it goes, but only the newest is told: at first that may be a second of them"""
    if side is None:
      self.codec, self.done, self.light, self.left_out = None, 0, None, None
      return
    import av
    if not self.kept or self.done >= len(self.kept):
      return
    if self.codec is None:
      if self.left_out == self.wholes:
        return
      if self.left_out is None and len(self.kept) > 1 and self._whole_is_sooner():  # once: what it costs is known only by doing it
        self.left_out = self.wholes
        return
      self.codec, self.done, self.left_out = av.CodecContext.create('hevc', 'r'), 0, None
      self.codec.thread_count = 1  # with more PyAV can hang for good
      self.codec.options = {'skip_loop_filter': 'all'}  # a fifth less work, and nothing of it is seen in so small a picture
    newest, began, before = None, time.monotonic(), self.done
    while self.done < len(self.kept):
      data, frame, t, arrived = self.kept[self.done]
      self.done += 1
      packet = av.Packet(data)
      packet.pts = frame
      for picture in self.codec.decode(packet):
        if picture.is_corrupt:
          raise ValueError('Damaged')
        newest = picture, t, arrived
    count = self.done - before
    self.cost += ((time.monotonic() - began) / count - self.cost) * min(1., count / 10)
    if newest is not None:
      self._tell(side, area, *newest)

  def _tell(self, side, area, picture, t, arrived):
    import numpy as np
    from cluster_window import corners_of, crop
    offset, now = self.offset, time.monotonic()
    taken = arrived if offset is None else min(arrived, t + offset)
    if now - taken > hud_road.LATE:
      return
    if picture.format.name != 'yuv420p':
      picture = picture.reformat(format='yuv420p')
    whole = picture.width, picture.height
    corners = corners_of(area, side, whole)
    if corners is None:
      raise ValueError(f'Camera {whole}')
    x, y, width, height = part = crop(corners, whole)
    planes = [np.frombuffer(plane, np.uint8).reshape(-1, plane.line_size) for plane in picture.planes]
    planes = [planes[0][y:y + height, x:x + width], *(plane[y // 2:(y + height) // 2, x // 2:(x + width) // 2] for plane in planes[1:])]
    light = float(np.percentile(planes[0][::4, ::4], 97))
    self.light = light if self.light is None else self.light + (light - self.light) * min(1., .05 / LIGHT_TAU)
    self.show_window((side, corners, part, whole, taken, self.light), b''.join(plane.tobytes() for plane in planes))


def serve(wanted, address, pipe):
  """The program: ends with the one that has started it."""
  os.nice(5)
  out = Connection(pipe, readable=False)

  def show(head, data):
    out.send(head)
    out.send_bytes(data)
  reader, heard = WindowReader(Path(wanted), address, show), b''
  while not reader.failed:
    if not select.select([0], [], [], .2)[0]:
      continue
    if not (more := os.read(0, 1 << 16)):
      break
    *lines, heard = (heard + more).split(b'\n')
    if lines:
      side, area, reader.offset = json.loads(lines[-1])
      reader.look = side, area
  reader.close()
