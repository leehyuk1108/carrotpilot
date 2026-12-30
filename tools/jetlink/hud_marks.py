"""What is painted on the road and stands on it, found on the Jetson in the road camera's recording (selfdrive/carrot/road_marks), and
who else is on it (hud_cars.py): for the cluster's drawn road here, and for the web page's on the comma, which gets it back
(cluster_link). Drawing, and what AutoTurnControl 4 asks of it (selfdrive/carrot/road_view.py).

A program of its own, so that neither the panel nor the driving model has to wait for it: cluster_link.receive runs it as long as
the comma asks for it. The recording comes as for the AR view (hud_road), what the car does out of the snapshots.
"""
from collections import deque
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import time

ADDRESS = '\0carrot-jetlink-marks'
PYTHON = '/opt/carrot-jetlink/venv/bin/python3'  # hl-cluster.service's
RUN = Path('/run/hl-cluster')
ASKED = b'"road_marks":true'  # in the comma's snapshot. No other text in it can hold these quotes.
LOOKED_AT = Path('/dev/shm/road-marks-wanted')  # on the comma: server/features/viz_can.py touches it while somebody has that page open
SERVICES = 'modelV2', 'cameraOdometry', 'liveCalibration', 'liveTracks', 'carState'
FRESH = .5     # s
NEAR = .15     # s from what the wheels said to the moment it is taken for
MOST = 1 << 16  # bytes of a message: a crowded road has 10 KB
AGAIN = 20.    # s until it is started once more after it has ended by itself
APART = 4, 3., 10  # it looks at a picture this many after the one before and so many metres on, or after so many when it stands
EVERY = 2      # pictures for one answer
WAIT = .25     # s that a picture waits for what the car did meanwhile
BESIDE = 25.   # m from the car to the model's lines where the car is: farther aside it is not on that road
FAR = 300.     # m: nothing the model or the radar tells is farther aside
TURNED = .002  # rad the camera's angles may be off before all is laid out anew
HEIGHT = 1.34  # m, of the camera when nobody knows


def told(run, after=0.):
  """(when by this computer's clock, the message), one newer than after, or None."""
  from hud_protocol import HEADER
  try:
    data = (Path(run) / 'marks').read_bytes()
    at, = HEADER.unpack_from(data)
  except (OSError, struct.error):
    return None
  if at == after or len(data) > HEADER.size + MOST or not 0 <= time.monotonic() - at < FRESH:
    return None
  return at, data[HEADER.size:]


def wanted(onroad, mode, panel, atc=0):
  """On the comma: whether there is somebody to see it, on the panel or in the web page, or the car changes lanes by itself on the
  motorway (AutoTurnControl 4): it asks where it is on the road and who is beside it (selfdrive/carrot/road_view.py)."""
  if not onroad:
    return False
  if atc == 4:
    return True
  try:
    return panel and mode in (3, 5) or 0 <= time.time() - LOOKED_AT.stat().st_mtime < 3
  except OSError:
    return False


class Keeper:
  """Has the program run while it is asked for. It ends with the one that has started it, as its input is closed then."""
  def __init__(self, run=RUN, python=PYTHON):
    self.run, self.python, self.process, self.retry = Path(run), python, None, 0.
    self.ending = []  # those told to end, until they have
    self.told = 0.

  def want(self, asked):
    if self.process is not None and self.process.poll() is not None:
      self._end()
      self.retry = time.monotonic() + AGAIN
    self.ending = [process for process in self.ending if process.poll() is None]
    if asked and self.process is None and not self.ending and time.monotonic() >= self.retry:
      try:
        self.process = subprocess.Popen([self.python, '-Bsu', str(Path(__file__).resolve()), str(self.run)], stdin=subprocess.PIPE,
                                        stdout=subprocess.DEVNULL, env={**os.environ, 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'})
      except OSError as exc:
        print(f'Road marks: {exc!r}', file=sys.stderr, flush=True)
        self.retry = time.monotonic() + AGAIN
    elif not asked and self.process is not None:
      self._end()

  @property
  def ready(self):
    """Whether it takes pictures now."""
    return self.process is not None and (self.run / 'marks-ready').exists()

  def answer(self):
    """The message if there is a new one, else b''."""
    if self.process is None or (new := told(self.run, self.told)) is None:
      return b''
    self.told = new[0]
    return new[1]

  def _end(self):
    process, self.process = self.process, None
    try:
      process.stdin.close()
      process.kill()
    except OSError:
      pass
    self.ending.append(process)  # The car's data must not wait for it.
    for name in ('marks-ready', 'marks'):
      try:
        (self.run / name).unlink(missing_ok=True)
      except OSError as exc:
        print(f'Road marks: {exc!r}', file=sys.stderr, flush=True)

  def give_up(self):
    """It cannot be given pictures: not before some time again."""
    self.close()
    self.retry = time.monotonic() + AGAIN

  def close(self):
    if self.process is not None:
      self._end()


class Finder:
  """Takes what the car does and the pictures, both by the comma's clock, and says what is on the road at the moment of a picture."""
  def __init__(self, lib):
    from openpilot.selfdrive.carrot.road_marks.cars import Cars
    from openpilot.selfdrive.carrot.road_marks.marks import RoadMarks
    from openpilot.selfdrive.carrot.road_marks.pace import Pace
    self.marks, self.cars, self.others_seen = RoadMarks(lib), Cars(), ([], None)  # (as plain values, when)
    self.way = deque(maxlen=40)  # s, m/s, rad/s (left positive), not used yet
    self.model = self.meant = self.angles = self.view = self.hill = None
    self.told = -FRESH, None      # what the last message said of the road, and when
    self.others, self.standing, self.height, self.signal, self.changes = [], False, HEIGHT, 0, 0
    self.heard = self.modelled = None  # s, the newest of either
    self.pace, self.wheels = Pace(), deque(maxlen=20)  # s, m/s
    self.stood = self.tracked = self.read = -1e9  # s, when the last word of the car, the radar and the map came
    self.frame, self.last, self.far, self.since, self.count = None, None, 0., 99, 0

  @property
  def known(self):
    """Up to when it is known what the car did."""
    return self.heard

  def car(self, sm):
    """Nothing that is no number goes further: it would stay in the map, and the finder's C++ makes places in arrays of it."""
    import numpy as np
    from openpilot.selfdrive.carrot.road_marks.cars import lower
    now, before = time.monotonic(), self.heard
    if sm.updated['carState'] and not sm.valid['carState']:
      self.wheels.clear()
    elif sm.updated['carState'] and sm.alive['carState']:
      c = sm['carState']
      self.standing, self.stood, self.signal = bool(c.standstill), now, int(c.leftBlinker) - int(c.rightBlinker)
      at, speed = sm.generations['carState'] * 1e-9, float(c.vEgo)      # not every car tells that it goes back
      speed = -abs(speed) if str(c.gearShifter) == 'reverse' else speed
      if self.wheels and at < self.wheels[-1][0] or not abs(speed) < 100:
        self.wheels.clear()
      if abs(speed) < 100:                        # it is no NaN
        self.wheels.append((at, speed))
    if now - self.stood >= FRESH:
      self.standing, self.signal, self.changes = False, 0, 0
    if self.standing:
      self.pace.stand()
    if now - self.tracked > FRESH:
      self.others = self.marks.traffic = []
    if sm.updated['cameraOdometry'] and sm.valid['cameraOdometry'] and sm.alive['cameraOdometry']:
      o = sm['cameraOdometry']
      if len(o.trans) == 3 and len(o.rot) == 3 and abs(o.trans[0]) < 100 and abs(o.rot[2]) < 5:  # neither is NaN
        self.heard = o.timestampEof * 1e-9
        if before is not None and self.heard < before:  # the clock was set back: what was before that is still to come
          self.way.clear()
        self.way.append((self.heard, 0. if self.standing else self.speed(float(o.trans[0])), 0. if self.standing else -float(o.rot[2])))
    if sm.updated['liveCalibration'] and sm.valid['liveCalibration']:
      c = sm['liveCalibration']
      if len(c.rpyCalib) == 3 and np.isfinite(c.rpyCalib).all():
        self.angles = tuple(c.rpyCalib)
        self.height = float(c.height[0]) if len(c.height) and 1. < c.height[0] < 2. else HEIGHT
    if sm.updated['liveTracks'] and sm.valid['liveTracks'] and sm.alive['liveTracks']:
      self.tracked = now
      speed = self.way[-1][1] if self.way else self.marks.speed
      drive = [(p.dRel + 1.52, p.yRel, p.vRel + speed) for p in sm['liveTracks'].points if abs(p.vRel + speed) > 2.5 and abs(p.yRel) < FAR]
      self.others, self.marks.traffic = [p[:2] for p in drive if -3.48 < p[0] < 46.52], drive
    if sm.updated['modelV2'] and sm.valid['modelV2'] and sm.alive['modelV2']:
      m = sm['modelV2']
      lines = [*m.laneLines, *m.roadEdges]
      whole = len(m.laneLines) == 4 and len(m.roadEdges) == 2 and {len(line.y) for line in lines} == {len(m.laneLines[0].x)} != {0}
      late = 1. if self.modelled is None else self.modelled - m.timestampEof * 1e-9
      if whole and not 0 <= late < 1:             # a picture told again is no other look; when 1, the clock was set back
        def left(lines):
          return -np.array([line.y for line in lines], np.float32)
        model = [np.array(m.laneLines[0].x, np.float32), left(m.laneLines), np.array(m.laneLineProbs, np.float32),
                 left(m.roadEdges), np.array(m.roadEdgeStds, np.float32)]
        if (all(np.isfinite(part).all() and (np.abs(part) < 1e4).all() for part in model) and len(model[2]) == 4 and len(model[4]) == 2 and
            len(model[0]) >= 10 and model[0][0] < 3 and model[0][-1] > 50 and
            (np.abs(model[1][:, 0]) < BESIDE).all() and
            (np.diff(model[0]) > 0).all() and (np.diff(model[0]) < 15).all()):  # some of a cut off one would do for the whole way
          leads = [(lead.x[0], -lead.y[0]) for lead in m.leadsV3 if lead.prob > .5 and len(lead.x) and len(lead.y)]
          way = np.array([m.position.x, m.position.y], float) * ((1.,), (-1.,)) if len(m.position.x) == len(m.position.y) > 9 else None
          way = way if way is not None and (np.abs(way) < 1e3).all() else None      # none is NaN
          self.model = *model, way, [lead for lead in leads if abs(lead[0]) < FAR and abs(lead[1]) < FAR]
          heights = [list(line.z) for line in m.laneLines]
          self.hill = lower(model[0], heights[1:3], model[2][1:3]) if len(heights[1]) == len(heights[2]) else None
          self.modelled = m.timestampEof * 1e-9
          on = str(m.meta.laneChangeState) in ('laneChangeStarting', 'laneChangeFinishing')
          self.changes = {'left': 1, 'right': -1}.get(str(m.meta.laneChangeDirection), 0) if on else 0

  def speed(self, seen):
    """seen: by the camera, at self.heard; made as even as the wheels are"""
    import numpy as np
    before = max((w for w in self.wheels if w[0] <= self.heard), default=None)
    after = min((w for w in self.wheels if w[0] > self.heard), default=None)
    (a, v), (b, w) = before or after or (-1e9, 0.), after or before or (-1e9, 0.)
    known = b - a < 2 * NEAR and min(abs(self.heard - a), abs(self.heard - b)) < NEAR
    return self.pace(seen, float(np.interp(self.heard, (a, b), (v, w))) if known else None, a < b)

  def junctions(self, told):
    """what the comma reads in its map (road_marks/junctions.Reader)"""
    marks = self.marks
    try:
      if told is None or told['t'] == self.read or marks.time is None or not abs(marks.time - told['t']) < 1:
        return
      self.read, way, all_ = told['t'], marks.speed * (marks.time - told['t']), []
      for s, arms, on in told['at'][:12]:
        arms = [(float(a), float(wide), int(rank)) for a, wide, rank in arms[:6]]
        if abs(s) < 1e3 and all(abs(a) < 4 and 2 < wide < 60 and 0 <= rank <= 5 for a, wide, rank in arms) and (on is None or abs(on) < 4):
          all_.append((s - way, arms, on))
      marks.tidy.crossroads.hear(all_, marks.tidy, marks)
    except (KeyError, TypeError, ValueError):
      pass

  def fresh(self, picture, now):
    """now: by the comma's clock. Whether what is known of this picture is still true."""
    return max(abs(now - t) for t in (picture.t, self.heard, self.modelled)) <= FRESH

  def drives(self):
    """What hud_sides.py has to know: how fast we are and turn, and how the camera looks, or None"""
    if time.monotonic() - self.stood >= FRESH or not self.wheels or self.angles is None:
      return None
    return self.wheels[-1][1], self.way[-1][2] if self.way else self.marks.turn, float(self.angles[1]), self.height

  def _to(self, t, speed, turn):
    marks = self.marks
    if marks.time is None or not 0 <= marks.time - t < 1:
      marks.move(t, speed, turn)
    else:
      marks.speed, marks.turn = speed, turn

  def picture(self, picture):
    """The answer as plain values, or None: not at every picture, or it is not known enough yet."""
    if self.model is None or self.angles is None or self.heard is None:
      return None
    if picture.t - min(self.heard, self.modelled) > FRESH:  # Nobody knows where the car is by now. Only the camera still works.
      return None
    if self.last is not None and picture.t < self.last:
      if self.heard > self.last - .03:  # only this one is late
        return None
      self.marks.reset()  # the clock was set back
      self.marks.time = self.marks.placed = None
      self.far, self.since = APART[1], APART[0]
    self.last = picture.t
    now = self.marks.speed, self.marks.turn
    while self.way and self.way[0][0] <= picture.t:
      t, *now = self.way.popleft()
      self._to(t, *now)
    if self.marks.time is None or not -.1 < picture.t - self.marks.time < FRESH:
      return None
    self._to(picture.t, *now)
    passed = 99 if self.frame is None or picture.frame_id <= self.frame else picture.frame_id - self.frame
    self.frame = picture.frame_id
    self.since += passed
    self.far += abs(now[0]) * .05 * passed
    least, metres, standing = APART
    looks = self.since >= least and (self.far >= metres or self.since >= standing)
    if looks:
      self.far, self.since = 0., 0
      self._look(picture)
    self.count += passed
    if self.marks.placed is None or not (looks or self.count >= EVERY):
      return None
    self.count = 0
    if self.meant is not self.model:  # it goes on from where the car was then
      self.meant = self.model
      self.marks.means(self.model[-2])
    self.marks.signal, self.marks.changes = self.signal, self.changes
    others, when = self.others_seen
    others = dict(others=others, othersEof=round(when * 1e9)) if when is not None and 0 <= picture.t - when < FRESH else {}
    self.told = picture.t, self.marks.message()
    return dict(frameId=picture.frame_id, timestampEof=round(picture.t * 1e9), valid=True, **self.told[1], **others)

  def see(self, t, size, found):
    """found: hud_cars.Eye.found"""
    from cluster_ar import FOCAL
    from openpilot.selfdrive.carrot.road_marks.cars import Camera, border
    if self.view is None or self.model is None or size not in FOCAL or self.marks.time is None or not abs(self.marks.time - t) < FRESH:
      return
    camera = Camera(self.view[1], FOCAL[size], *size)
    edge = border(self.told[1]) if abs(t - self.told[0]) < FRESH else None
    self.others_seen = self.cars.see(t, found, camera, self.marks.speed, self.marks.turn, self.model[-2], edge, self.hill), t

  def _look(self, picture):
    import numpy as np
    from cluster_ar import FOCAL
    from openpilot.common.transformations.camera import get_view_frame_from_road_frame
    (width, height), focal = picture.size, FOCAL.get(picture.size)
    if focal is None:
      raise ValueError(f'Camera {picture.size}')
    angles = *self.angles, self.height / 10  # 2 cm count as much
    if self.view is None or max(abs(a - b) for a, b in zip(angles, self.view[0], strict=True)) > TURNED:
      self.view = angles, get_view_frame_from_road_frame(*self.angles, self.height)
    stride, half, other = picture.strides
    if half != other or stride < width or half < width // 2:
      raise ValueError(f'Strides {picture.strides}')
    # as the camera has it: Y, then U and V by turns
    raw = np.empty(stride * height + 2 * half * (height // 2), np.uint8)
    raw[:stride * height] = picture.planes[0][:stride * height]
    raw[stride * height::2], raw[stride * height + 1::2] = (plane[:half * (height // 2)] for plane in picture.planes[1:])
    self.marks.place(self.view[1], np.array([[focal, 0., width / 2], [0., focal, height / 2], [0., 0., 1.]]), width, height, stride, 2 * half)
    x, lines, probs, edges, stds, _way, leads = self.model
    self.marks.see(raw, stride * height, x, lines, probs, edges, stds, leads + self.others)


def serve(run):
  """The program: ends with the one that has started it."""
  import hud_cars
  os.nice(5)
  eye = hud_cars.Eye()
  eye.begin()
  import hud
  import hud_protocol
  import hud_road
  import hud_sides
  from openpilot.cereal import log
  from openpilot.selfdrive.carrot.road_marks.marks import library
  hud_protocol.HUD_PACKET = run / 'snapshot'
  finder, sm, pictures = Finder(library()), hud.RemoteSubMaster(SERVICES), deque(maxlen=8)
  reader = hud_road.RoadReader(run / 'marks-ready', ADDRESS, plain=True)
  reader.show = pictures.append
  temporary, said, sides = run / 'marks.tmp', None, hud_sides.Sides(run)

  def say(exc):
    nonlocal said
    if repr(exc) != said:
      said = repr(exc)
      print(f'Road marks: {said}', file=sys.stderr, flush=True)

  try:
    while not reader.failed and not select.select([sys.stdin], [], [], 0)[0]:
      try:
        sm.update()
        finder.car(sm)
        if sm.updated['carState'] and (drives := finder.drives()) is not None and hud_protocol.clock.shift is not None:
          sides.car(*drives, hud_protocol.clock.shift)
        snapshot = hud_protocol.read_snapshot()
        finder.junctions(snapshot[1].get('junctions') if snapshot else None)
      except Exception as exc:
        say(exc)
      try:
        if (found := eye.found()) is not None:
          finder.see(*found)
      except Exception as exc:
        from openpilot.selfdrive.carrot.road_marks.cars import Cars
        finder.cars, finder.others_seen = Cars(), ([], None)
        say(exc)
      if not pictures:
        time.sleep(.005)
        continue
      picture, known = pictures[0], finder.known
      if (known is None or known < picture.t - .03) and time.monotonic() - picture.taken < WAIT:
        time.sleep(.005)
        continue
      pictures.popleft()
      if time.monotonic() - picture.taken > FRESH:
        continue
      try:
        eye.look(picture)
        answer = finder.picture(picture)
        made = time.monotonic()
        if answer is not None and finder.fresh(picture, made - hud_protocol.clock.shift):
          answer['driverCamera'] = sides.ready
          if (beside := sides.found()) is not None and abs(picture.t - beside[0]) < FRESH:
            answer.update(besideEof=round(beside[0] * 1e9), leftBeside=beside[1], rightBeside=beside[2])
          event = log.Event.new_message(logMonoTime=round((made - hud_protocol.clock.shift) * 1e9), valid=True, roadMarks=answer)
          if len(raw := event.to_bytes()) > MOST:
            raise ValueError(f'{len(raw)} bytes')
          temporary.write_bytes(hud_protocol.HEADER.pack(made) + raw)
          os.replace(temporary, run / 'marks')
      except Exception as exc:
        finder = Finder(finder.marks.lib)
        say(exc)
  finally:
    eye.close()
    sides.close()
    reader.close()
    temporary.unlink(missing_ok=True)


if __name__ == '__main__':
  sys.path[:0] = [str(Path(__file__).resolve().parents[2] / part) for part in ('', 'tools/jetlink', 'openpilot/selfdrive/carrot/cluster')]
  serve(Path(sys.argv[1]))
