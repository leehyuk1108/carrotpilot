"""Who drives in the lane right beside us, seen through the front doors' windows in the driver camera's recording
(selfdrive/carrot/road_marks/windows.py): for a car whose blind spots nobody watches, and beside our doors, where no radar and no other
camera looks. For drawing, and for AutoTurnControl 4 to wait while somebody is there (selfdrive/carrot/road_view.py).

A program of its own beside hud_marks.py, which tells it how fast we are, reads what it has found (run/sides) and goes on without it when
it has failed. While run/sides-ready is there, the comma is asked for the pictures (RoadMarks.driverCamera). They stay in this program's
memory: nothing of them is kept or goes on. What is kept is where in them there is glass, for the next drive.
"""
from collections import deque
import json
import math
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import time

ADDRESS = '\0carrot-jetlink-sides'
STREAM = 'driverEncodeData'
STORE = Path('/var/lib/hl-cluster/windows.json')  # hl-cluster.service's
# m/s, below 0 when it goes back; rad/s it turns to the left; rad the road camera looks down; its height in m; what this computer's clock shows
# more than the comma's; when
CAR = struct.Struct('<6d')
TOLD = struct.Struct('<d2B')  # when the picture was taken, by the comma's clock; whether somebody is on the left, on the right
FRESH = .5       # s that what is known of the car is true
GAP = .12        # s from one picture to the next: more, and one was lost
TURNED = .5      # deg the camera's angle may be off before all is laid out anew
AGAIN, LONGEST = 30., 600.  # s until it is started once more after it has ended by itself, twice as long each time
SAVE = 60.       # s
SURE = 1000       # looks of those before that count on the next drive, which may be in another car: a few minutes teach it anew


class Sides:
  """hud_marks.py's side. Nothing here waits for the program."""
  def __init__(self, run, python=sys.executable):
    self.run, self.python = Path(run), python
    self.process, self.retry, self.wait, self.since, self.ending = None, 0., AGAIN, 0., []
    self._clear()  # of one that was killed

  def car(self, speed, turn, pitch, height, shift):
    """What the car does, as often as it is heard."""
    now = time.monotonic()
    self.ending = [process for process in self.ending if process.poll() is None]
    if self.process is None:
      if now < self.retry or self.ending:
        return
      try:
        self.process = subprocess.Popen([self.python, '-Bsu', str(Path(__file__).resolve()), str(self.run)], stdin=subprocess.PIPE,
                                        stdout=subprocess.DEVNULL)
        os.set_blocking(self.process.stdin.fileno(), False)
        self.since = now
      except OSError as exc:
        self._failed(exc)
        return
    try:
      if self.process.poll() is not None:
        raise OSError(f'ended with {self.process.returncode}')
      os.write(self.process.stdin.fileno(), CAR.pack(speed, turn, pitch, height, shift, now))  # so short a one is written as a whole or not
    except OSError as exc:  # also when it does not read them any more
      self._failed(exc)

  @property
  def ready(self):
    """Whether it takes pictures now."""
    return self.process is not None and (self.run / 'sides-ready').exists()

  def found(self):
    """(when the picture was taken, whether somebody is on the left, on the right) or None"""
    if not self.ready:
      return None
    try:
      t, left, right = TOLD.unpack((self.run / 'sides').read_bytes())
    except (OSError, struct.error):
      return None
    return t, bool(left), bool(right)

  def _failed(self, why):
    print(f'Windows: {why!r}', file=sys.stderr, flush=True)
    if time.monotonic() - self.since > LONGEST:
      self.wait = AGAIN
    process = self.process
    self.close()
    if process is not None:
      process.kill()
    self.retry, self.wait = time.monotonic() + self.wait, min(LONGEST, 2 * self.wait)

  def close(self):
    process, self.process = self.process, None
    if process is None:
      return
    try:
      process.stdin.close()  # it ends by this, and keeps what it has learned
    except OSError:
      pass
    self.ending.append(process)
    self._clear()

  def _clear(self):
    for name in ('sides-ready', 'sides'):
      try:
        (self.run / name).unlink(missing_ok=True)
      except OSError as exc:
        print(f'Windows: {exc!r}', file=sys.stderr, flush=True)


# --- the program -----------------------------------------------------------------------------------------------------
class Glass:
  """What was learned of the windows, by the size of the camera's picture"""
  def __init__(self, path=STORE):
    self.path = path
    try:
      kept = json.loads(path.read_text())
      self.kept = kept if isinstance(kept, dict) else {}
    except (OSError, ValueError):
      self.kept = {}

  def of(self, size):
    """What windows.Windows takes: for the left and the right one"""
    import numpy as np
    from openpilot.selfdrive.carrot.road_marks.windows import COLUMNS, GROUND, ROWS
    try:
      learned = np.array(self.kept['x'.join(map(str, size))], float)
      if learned.shape == (2, 3, len(ROWS), len(COLUMNS)):  # of before how fast the ground streams by was learned
        learned = np.concatenate([learned, np.full((2, 1, len(ROWS), len(COLUMNS)), GROUND[0])], 1)
      if learned.shape != (2, 4, len(ROWS), len(COLUMNS)) or not (np.isfinite(learned).all() and (learned >= 0).all() and (learned[:, 2] <= 1).all()):
        return None, None
      learned[:, :2] *= np.minimum(1, SURE / np.maximum(1, learned[:, 1].max((1, 2))))[:, None, None, None]
      return tuple(learned)
    except (KeyError, TypeError, ValueError):
      return None, None

  def keep(self, size, windows):
    self.kept['x'.join(map(str, size))] = [side.learned.round(2).tolist() for side in windows.sides]
    temporary = self.path.with_suffix('.tmp')
    temporary.write_text(json.dumps(self.kept))
    os.replace(temporary, self.path)


class Watch:
  """Pictures and what the car does in, who is beside us out"""
  def __init__(self, glass):
    self.glass, self.windows, self.key, self.last = glass, None, None, None
    self.car = None, 0., 0., 0., None, -math.inf

  def picture(self, picture):
    """(left, right): nobody while it is not known how fast we are, or we go back. None: this one was there before"""
    from openpilot.selfdrive.carrot.road_marks.windows import FOCAL, Windows
    speed, turn, pitch, height, _shift, at = self.car
    if speed is None or not abs(picture.taken - at) < FRESH or not (math.copysign(1, speed) > 0 and speed < 90 and abs(turn) < 3 and abs(pitch) < .3):
      if self.windows is not None:
        self.windows.forget()
      self.last = None
      return False, False
    if picture.size not in FOCAL or picture.strides[1] != picture.strides[2]:
      raise ValueError(f'Camera {picture.size}, {picture.strides}')
    height = height if 1 < height < 2 else 1.33
    key, before = (picture.size, picture.strides[:2]), self.key
    if before is None or before[0] != key or abs(before[1] - math.degrees(pitch)) > TURNED or abs(before[2] - height) > .1:
      learned = [side.learned for side in self.windows.sides] if before is not None and before[0] == key else self.glass.of(picture.size)
      self.windows, self.key, self.last = Windows(*key, math.degrees(pitch), height, learned), (key, math.degrees(pitch), height), None
    dt = 0. if self.last is None else picture.t - self.last
    if self.last is not None and -1 < dt <= 0:
      return None
    if not 0 < dt < GAP:
      self.windows.forget(dt if dt > 0 else math.inf)
      dt = .05
    self.last = picture.t
    return self.windows.step(*picture.planes, speed, dt, turn)

  def save(self):
    if self.windows is not None:
      self.glass.keep(self.key[0][0], self.windows)


def serve(run):
  """Ends with the one that has started it, as its input is closed then."""
  import hud_road
  os.nice(3)  # with hud_marks's: behind all else here
  pictures, watch, temporary = deque(maxlen=4), Watch(Glass()), run / 'sides.tmp'
  heard, said, saved = b'', None, time.monotonic()
  (run / 'sides').unlink(missing_ok=True)
  reader = hud_road.RoadReader(run / 'sides-ready', ADDRESS, plain=True, stream=STREAM, shift=lambda: watch.car[4])
  reader.show = pictures.append

  def say(exc):
    nonlocal said
    if repr(exc) != said:
      said = repr(exc)
      print(f'Windows: {said}', file=sys.stderr, flush=True)

  try:
    while not reader.failed:
      if select.select([0], [], [], 0 if pictures else .005)[0]:
        if not (more := os.read(0, 1 << 12)):
          break
        heard += more
        if whole := len(heard) // CAR.size * CAR.size:
          watch.car, heard = CAR.unpack(heard[whole - CAR.size:whole]), heard[whole:]
      if not pictures:
        continue
      picture = pictures.popleft()
      if time.monotonic() - picture.taken > FRESH:
        continue
      try:
        beside = watch.picture(picture)
        if beside is not None:
          temporary.write_bytes(TOLD.pack(picture.t, *beside))
          os.replace(temporary, run / 'sides')
        if time.monotonic() - saved > SAVE:
          saved = time.monotonic()
          watch.save()
      except Exception as exc:
        say(exc)
  finally:
    reader.close()
    for path in (temporary, run / 'sides'):  # also when the one that has started it was killed
      path.unlink(missing_ok=True)
    try:
      watch.save()
    except Exception as exc:
      say(exc)


if __name__ == '__main__':
  sys.path[:0] = [str(Path(__file__).resolve().parents[2] / part) for part in ('', 'tools/jetlink', 'openpilot/selfdrive/carrot/cluster')]
  serve(Path(sys.argv[1]))
