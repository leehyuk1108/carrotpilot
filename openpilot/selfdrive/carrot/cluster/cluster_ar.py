"""The road drawn over the comma's camera picture (ClusterHudDisplayMode 4, on a Jetson): what the model says, made steady.

The model looks at every picture anew, so a lane line lies a few centimetres elsewhere in each of them. Near the car a
centimetre is over 2 px on the panel, and the lines shake by 10-75 px. A filter alone would make them trail behind in
curves. Lane lines stand still on the ground, though, and the camera's own motion is known: move what is known by how far
the car went and turned since the last picture, and only then correct it a little towards the new one.

Everything here is in the model's frame: x metres ahead of the camera, y to the right, z down.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field, replace
import math

import numpy as np

NEAR_M, FAR_M, POINTS = 4.0, 90.0, 40
X = np.linspace(math.sqrt(NEAR_M), math.sqrt(FAR_M), POINTS) ** 2
S = np.linspace(0.0, math.sqrt(72.0), POINTS) ** 2     # m driven on the path: in a turn it goes sideways, and even back, so it is not a line over X
RADAR_TO_CAMERA_M = 1.52     # radarState measures from the front bumper's radar, this far ahead of the camera
MAX_DT_S = 0.25              # a longer gap starts anew
LANE_TAU_S = 0.55
PATH_TAU_S = 0.12            # with 0.55 it came 0.2 to 0.7 s late into a turn or another lane; this leaves a quarter of the shaking
PATH_JUMP_S = 0.08           # in a turn the model says "straight on" for a frame or two at times: only what stays longer counts
ROAD_TAU_S = 0.9             # the road's height ahead
PROB_TAU_S = 0.6
EDGE_TAU_S = 0.28            # the lane's edges, when the lines they lean on come and go
LEAD_TAU_S = 0.40
LEAD_SIDE_TAU_S = 0.50
MAX_STEP_M = 0.45            # an innovation larger than this counts as this much
LOST_S = 0.35                # a line that stays elsewhere this long is another line
LANE_W_M = (2.6, 4.2)
STOP_TAU_S = 0.6
STOP_MAX_M = 60.0            # beyond, the model does not know yet where it will stop
STOP_CONFIRM_S = 0.3
BUMPER_M = 2.0               # the car's front, and with it the line it stops at, ahead of the camera
STALE_S = 0.5                # the road is not drawn from a model older than this
PICTURE_STALE_S = 0.45       # and a picture taken this long ago, or this far behind the model, gives way to the drawn scene
PICTURE_PAUSE_S = 0.3        # on one older than this nothing is drawn; it is up to 0.2 s old before the next one comes
KEPT = 12                    # model frames, to draw on a picture only what was known of its moment
# The brakes it takes to end up behind the car ahead. In 136 minutes of driving (2026-12) it never took over 1.5 m/s^2.
CLOSE_GAP_M = 3.0
CLOSE_ON, CLOSE_OFF = 2.0, 1.3
CLOSE_ON_S, CLOSE_OFF_S = 0.15, 0.6
# width, height of the comma's road camera -> focal length (openpilot.common.transformations.camera)
FOCAL = {(1344, 760): 1141.5, (1928, 1208): 2648.0}

# The Jetson's display program puts its receiver of the camera's recording here (tools/jetlink/hud_road.py). A comma has
# none: drawing over the camera takes more than it can spare beside the driving model.
open_video = None


def smoothstep(x):
  # np.clip takes ten times as long
  x = min(1.0, max(0.0, float(x))) if isinstance(x, (float, int)) else np.minimum(np.maximum(x, 0.0), 1.0)
  return x * x * (3.0 - 2.0 * x)


def gain(dt: float, tau: float) -> float:
  return 1.0 - math.exp(-dt / tau)


def _cubic(x: np.ndarray) -> np.ndarray:
  u = x / FAR_M
  return np.stack([np.ones_like(u), u, u ** 2, u ** 3], axis=1)


# Values over X to the cubic nearest to them, near points counting more: a road has no wiggles shorter than that.
_NEAR = 1.0 / (1.0 + X / 18.0)
TO_CUBIC = np.linalg.pinv(_cubic(X) * _NEAR[:, None]) * _NEAR
FIT = _cubic(X) @ TO_CUBIC
_FAR_LESS = 1.0 / (1.0 + X / 20.0)     # a line is told less exactly the farther it is


def resample(xs, values) -> np.ndarray:
  """A model line on X; beyond its end it goes on straight, no steeper than a road does."""
  xs, values = np.asarray(xs, float), np.asarray(values, float)
  out = np.interp(X, xs, values)
  beyond = X > xs[-1]
  if beyond.any():
    back = max(xs[0], xs[-1] - max(3.0, xs[-1] * 0.4))
    slope = (values[-1] - float(np.interp(back, xs, values))) / max(3.0, xs[-1] - back)
    out[beyond] = values[-1] + (X[beyond] - xs[-1]) * max(-0.12, min(0.12, slope))
  return out


def moved(y: np.ndarray, ds: float, dyaw: float, side: float = 0.0) -> np.ndarray:
  """A line on the ground, or several (L x N), after the car went ds metres on and side metres to the right, and turned dyaw to the right."""
  return y @ (_cubic(X + ds) @ TO_CUBIC).T - X * dyaw - side


def along(x, y) -> tuple[np.ndarray, float]:
  """The model's path on S, x and y of each point, and how long it is. Beyond its end it goes straight on."""
  p = np.stack([np.asarray(x, float), np.asarray(y, float)], axis=1)
  s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
  length = float(s[-1])
  if length < 0.5:                      # the car stands
    return np.stack([S, np.zeros_like(S)], axis=1), length
  new = np.concatenate([[True], np.diff(s) > 1e-6])
  s, p = s[new], p[new]
  out = np.stack([np.interp(S, s, p[:, k]) for k in (0, 1)], axis=1)
  back = max(0.0, length - max(3.0, length * 0.3))
  way = p[-1] - [np.interp(back, s, p[:, k]) for k in (0, 1)]
  size = float(np.hypot(*way))
  beyond = S > length
  out[beyond] = p[-1] + (S[beyond] - length)[:, None] * (way / size if size > 1e-3 else (1.0, 0.0))
  return out, length


def driven(way: np.ndarray, ds: float, dyaw: float, side: float = 0.0) -> np.ndarray:
  """A path on S after the car moved, as moved() does it for a line."""
  s = S + ds
  out = np.stack([np.interp(s, S, way[:, k]) for k in (0, 1)], axis=1)
  end = way[-1] - way[-4]
  beyond = s > S[-1]
  out[beyond] = way[-1] + (s[beyond] - S[-1])[:, None] * end / max(1e-3, float(np.hypot(*end)))
  out -= (ds, side)
  c, n = math.cos(dyaw), math.sin(dyaw)
  return np.stack([out[:, 0] * c + out[:, 1] * n, out[:, 1] * c - out[:, 0] * n], axis=1)


def nearest(way: np.ndarray, x: float, y: float) -> tuple[float, float]:
  """How far a place is from the path, and how far along the path it is."""
  a, d = way[:-1], np.diff(way, axis=0)
  k = np.clip(((x - a[:, 0]) * d[:, 0] + (y - a[:, 1]) * d[:, 1]) / np.maximum((d ** 2).sum(axis=1), 1e-9), 0.0, 1.0)
  away = np.hypot(*(a + d * k[:, None] - (x, y)).T)
  i = int(np.argmin(away))
  return float(away[i]), float(S[i] + k[i] * (S[i + 1] - S[i]))


def over_x(way: np.ndarray) -> np.ndarray:
  """A path as a line on X, as far as it goes ahead."""
  turned = np.flatnonzero(np.diff(way[:, 0]) <= 0.02)
  n = max(4, int(turned[0]) + 1 if len(turned) else len(way))
  xs = np.maximum.accumulate(way[:n, 0]) + np.arange(n) * 1e-6
  return resample(xs, way[:n, 1])


def held(miss: np.ndarray, since: float, dt: float) -> tuple[np.ndarray, float]:
  """What to count of the difference to the newest line, and for how long it has been too large to believe. The whole line is
  taken back, not its far end alone: that would bend it, and driving on brings the bend nearer."""
  big = float(np.max(np.abs(miss) * _FAR_LESS))
  since = since + dt if big > MAX_STEP_M else 0.0
  return miss * min(1.0, MAX_STEP_M / big) if 0.0 < since <= LOST_S else miss, since


@dataclass(eq=False)
class ArInput:
  """One model frame."""
  frame_id: int
  t: float                                    # s, the picture's own time
  path: tuple                                 # x, y, z
  lanes: tuple                                # four of them, left to right
  probs: tuple
  rpy: tuple = (0.0, 0.0, 0.0)
  height: float = 1.36
  speed: float = 0.0
  yaw_rate: float = 0.0                       # rad/s, to the right
  side_speed: float = 0.0                     # m/s, to the right: the camera never points quite where the car goes
  lead: tuple | None = None                   # distance from the bumper, to the left, closing speed (negative)
  lead_middle: float | None = None            # where the model sees the middle of that car, to the right
  stop: float | None = None                   # how far it goes until it stops for a red light
  yaw_known: bool = True                      # else yaw_rate is 0 because nobody told it


@dataclass(eq=False)
class Picture:
  """One picture of the comma's road camera."""
  frame_id: int
  t: float                                    # s, as in ArInput
  size: tuple[int, int]
  planes: tuple                               # Y, U, V rows as they lie in memory
  strides: tuple[int, int, int]
  lift: float = 0.0                           # Steady.offset
  light: float = 128.0                        # how bright the road is, 0-255
  taken: float = 0.0                          # t by this computer's time.monotonic()


@dataclass(eq=False)
class ArRoad:
  """What to draw, on X."""
  way: np.ndarray                             # where the car goes, on S: x, y
  length: float                               # m, as far as the model says
  path: np.ndarray                            # the same as a line, as far as it goes ahead
  z: np.ndarray                               # the road surface
  lanes: np.ndarray                           # 4 x N
  probs: np.ndarray
  left: np.ndarray                            # the lane's edges, there even where no line is seen
  right: np.ndarray
  rpy: tuple
  height: float
  lead: tuple | None = None                   # distance from the camera, to the right
  lead_alpha: float = 0.0
  lead_m: int = 0                             # as written under it
  lead_v: float = 0.0
  close: bool = False                         # it comes up fast
  stop: float = 0.0                           # how far until it stops, and whether to show it
  stop_alpha: float = 0.0


@dataclass
class _Lead:
  d: float = 0.0
  y: float = 0.0
  middle: float = 0.0                         # from y to the middle of the car: only for drawing, the radar alone says which car it is
  v: float = 0.0
  alpha: float = 0.0
  shown: float = 0.0
  away: float = 0.0
  close: bool = False
  since: float = 0.0


@dataclass
class RoadFilter:
  last: ArInput | None = None
  way: np.ndarray | None = None
  length: float = 0.0
  z: np.ndarray | None = None
  lanes: np.ndarray | None = None
  probs: np.ndarray | None = None
  left: np.ndarray | None = None
  right: np.ndarray | None = None
  width: float = 3.3
  off: list = field(default_factory=lambda: [0.0] * 4)   # for how long the model has seen them elsewhere
  path_off: float | None = None               # for how long the model's path has been somewhere else
  z_off: float = 0.0
  lead: _Lead = field(default_factory=_Lead)
  rpy: np.ndarray | None = None
  height: float = 1.36
  stop: float = 0.0
  stop_alpha: float = 0.0
  stop_seen: float = 0.0

  kept: deque = field(default_factory=lambda: deque(maxlen=KEPT))   # (ArInput, ArRoad), the last ones

  def reset(self) -> None:
    self.__init__()

  def update(self, new: ArInput) -> ArRoad:
    way, length = along(new.path[0], new.path[1])
    z = FIT @ (resample(new.path[0], new.path[2]) + new.height)
    lanes = np.stack([resample(line[0], line[1]) for line in new.lanes]) @ FIT.T
    probs = np.asarray(new.probs, float)
    dt = new.t - self.last.t if self.last is not None else 1e9
    if self.last is None or not 0.0 < dt <= MAX_DT_S:
      if dt == 0.0:
        return self.kept[-1][1]
      self.reset()
      self.way, self.length, self.z, self.lanes, self.probs = way, length, z, lanes, probs
      self.rpy, self.height = np.asarray(new.rpy, float), new.height
      self.left, self.right = self._edges()
    else:
      step = max(0.0, new.speed) * dt, new.yaw_rate * dt, new.side_speed * dt
      lines = moved(np.concatenate([[self.left, self.right], self.lanes]), *step)
      self.left, self.right, self.lanes = lines[0], lines[1], lines[2:]
      self._same_lines(lanes, probs)
      self.probs = self.probs + gain(dt, PROB_TAU_S) * (probs - self.probs)
      for i in range(4):
        self._correct(i, lanes[i], probs[i], dt)
      self._way(driven(self.way, *step), way, length, dt)
      # about to stop, the path is a few metres long and says little about the road beyond
      sure = float(smoothstep((float(new.path[0][-1]) - 3.0) / 15.0))
      miss, self.z_off = held(z - self.z, self.z_off, dt)
      self.z = self.z + sure * gain(dt, ROAD_TAU_S) * miss
      slow = gain(dt, 2.0)
      self.rpy = self.rpy + slow * (np.asarray(new.rpy, float) - self.rpy)
      self.height += slow * (new.height - self.height)
      wide = float(np.mean(self.lanes[2][:12] - self.lanes[1][:12]))
      if min(self.probs[1], self.probs[2]) > 0.4 and LANE_W_M[0] < wide < LANE_W_M[1]:
        self.width += gain(dt, 1.5) * (wide - self.width)
      a = gain(dt, EDGE_TAU_S)
      left, right = self._edges()
      self.left, self.right = self.left + a * (left - self.left), self.right + a * (right - self.right)
    self._lead(new, min(dt, MAX_DT_S))
    self._stop(new, min(dt, MAX_DT_S))
    self.last, road = new, self._road()
    self.kept.append((new, road))
    return road

  def _way(self, before: np.ndarray, new: np.ndarray, length: float, dt: float) -> None:
    miss = new - before
    size = np.hypot(miss[:, 0], miss[:, 1]) / (1.0 + S / 20.0)
    jump = float(size[S <= max(4.0, length)].max()) > MAX_STEP_M
    # counted from the first one: the time before it, however long, says nothing
    self.path_off = None if not jump else 0.0 if self.path_off is None else self.path_off + dt
    if jump and self.path_off < PATH_JUMP_S:
      self.way = before
      return
    self.way = before + float(smoothstep((length - 1.0) / 6.0)) * gain(dt, PATH_TAU_S) * miss
    self.length += gain(dt, 0.2) * (length - self.length)

  def _same_lines(self, lanes: np.ndarray, probs: np.ndarray) -> None:
    """Crossing a line makes the model's third line its second. The lines keep their places; only their numbers change."""
    k = 8
    apart = np.abs((lanes[:, None, :k] - self.lanes[None, :, :k]).sum(axis=2) / k)
    def cost(shift):
      total = weight = 0.0
      for i in range(4):
        j = i + shift
        if 0 <= j < 4:
          w = float(min(probs[i], self.probs[j])) + 0.02
          total += w * min(2.0, float(apart[i, j]))
          weight += w
      return total / weight if weight else 9.0
    stay = cost(0)
    shift = min((-1, 1), key=cost)
    if stay > 1.2 and cost(shift) < 0.6 * stay:
      index = [i + shift for i in range(4)]
      self.lanes = np.stack([self.lanes[j] if 0 <= j < 4 else lanes[i] for i, j in enumerate(index)])
      self.probs = np.array([self.probs[j] if 0 <= j < 4 else 0.0 for j in index])
      self.off = [0.0] * 4

  def _correct(self, i: int, line: np.ndarray, prob: float, dt: float) -> None:
    miss = line - self.lanes[i]
    self.off[i] = self.off[i] + dt if float(np.max(np.abs(miss) * _FAR_LESS)) > 0.9 else 0.0
    if self.off[i] > LOST_S:   # another line than before: fades out here and in there
      self.probs[i] *= 0.6
      if self.probs[i] < 0.12:
        self.lanes[i], self.off[i], self.probs[i] = line, 0.0, 0.0
      return
    a = gain(dt, LANE_TAU_S) * (0.25 + 0.75 * float(np.clip(prob, 0.0, 1.0)))
    self.lanes[i] = self.lanes[i] + a * held(miss, 0.0, dt)[0]

  def _edges(self) -> tuple[np.ndarray, np.ndarray]:
    """The car's two lines, or as wide around the one that is there, or around the path."""
    left, right, lp, rp = self.lanes[1], self.lanes[2], self.probs[1], self.probs[2]
    path = over_x(self.way)
    from_path = path - self.width * 0.5, path + self.width * 0.5
    lw, rw = float(smoothstep((lp - 0.15) / 0.3)), float(smoothstep((rp - 0.15) / 0.3))
    other_l = (right - self.width) * rw + from_path[0] * (1.0 - rw)
    other_r = (left + self.width) * lw + from_path[1] * (1.0 - lw)
    return left * lw + other_l * (1.0 - lw), right * rw + other_r * (1.0 - rw)

  def _lead(self, new: ArInput, dt: float) -> None:
    lead = self.lead
    seen = new.lead is not None
    if seen:
      d, y, v = new.lead[0] + RADAR_TO_CAMERA_M, -new.lead[1], new.lead[2]
      middle = new.lead_middle - y if new.lead_middle is not None else 0.0
      far = abs(d - lead.d) > max(4.0, 0.18 * d) or abs(y - lead.y) > 1.8
      if lead.alpha <= 0.02 or dt >= MAX_DT_S:
        lead.d, lead.y, lead.v, lead.away, lead.shown, lead.middle = d, y, v, 0.0, new.lead[0], middle
        far = False
      if far:
        lead.away += dt
        lead.d += lead.v * dt
        seen = lead.away < 0.15   # another car: this mark goes, and a new one comes where that one is
      else:
        lead.away = 0.0
        lead.v += gain(dt, 0.35) * (v - lead.v)
        lead.d += lead.v * dt
        lead.d += gain(dt, LEAD_TAU_S) * (d - lead.d)
        lead.y -= lead.d * new.yaw_rate * dt
        lead.y += gain(dt, LEAD_SIDE_TAU_S) * (y - lead.y)
        lead.middle += gain(dt, LEAD_SIDE_TAU_S) * (middle - lead.middle)
    else:
      lead.d += lead.v * dt
    lead.alpha = min(1.0, lead.alpha + dt / 0.25) if seen else max(0.0, lead.alpha - dt / 0.25)
    bumper = lead.d - RADAR_TO_CAMERA_M
    if abs(bumper - lead.shown) > 0.8:   # the number does not flicker between two
      lead.shown = bumper
    self._closing(new, dt)

  def _closing(self, new: ArInput, dt: float) -> None:
    lead = self.lead
    need = 0.0
    if lead.alpha > 0.5 and lead.v < -1.5 and new.speed > 3.0:
      need = lead.v ** 2 / (2.0 * max(0.5, lead.d - RADAR_TO_CAMERA_M - CLOSE_GAP_M))
    change = need < CLOSE_OFF if lead.close else need >= CLOSE_ON
    lead.since = lead.since + dt if change and dt < MAX_DT_S else 0.0   # the first after a gap does not count as time
    if lead.since >= (CLOSE_OFF_S if lead.close else CLOSE_ON_S):
      lead.close, lead.since = not lead.close, 0.0

  def _stop(self, new: ArInput, dt: float) -> None:
    lead = self.lead
    ahead = new.stop is not None and 0.0 <= new.stop < STOP_MAX_M
    if ahead and lead.alpha > 0.5 and lead.d - RADAR_TO_CAMERA_M < new.stop + 1.0:
      ahead = False                    # it stops behind that car, which has its own mark
    self.stop = max(0.0, self.stop - max(0.0, new.speed) * dt)
    if ahead:
      if self.stop_alpha <= 0.0 and self.stop_seen <= 0.0:
        self.stop = new.stop
      self.stop += gain(dt, STOP_TAU_S) * max(-4.0, min(4.0, new.stop - self.stop))
      self.stop_seen += dt
    else:
      self.stop_seen = 0.0
    on = self.stop_seen >= STOP_CONFIRM_S
    self.stop_alpha = min(1.0, self.stop_alpha + dt / 0.35) if on else max(0.0, self.stop_alpha - dt / 0.35)

  def at(self, t: float) -> ArRoad | None:
    """The road as it lies in the picture of time t, by what the model had made of the pictures until then: they are there before
    its answer. A car that it sees only later is not drawn into an old picture."""
    last, road = next((pair for pair in reversed(self.kept) if pair[0].t <= t + 1e-3), (None, None))
    if last is None or t - last.t > STALE_S:
      return None
    dt, road = max(0.0, t - last.t), replace(road)
    if dt == 0.0:
      return road
    step = max(0.0, last.speed) * dt, last.yaw_rate * dt, last.side_speed * dt
    road.way, road.length = driven(road.way, *step), max(0.0, road.length - step[0])
    lines = moved(np.concatenate([[road.left, road.right], road.lanes]), *step)
    road.path, road.left, road.right, road.lanes = over_x(road.way), lines[0], lines[1], lines[2:]
    if road.lead is not None:
      road.lead = max(0.5, road.lead[0] + road.lead_v * dt), road.lead[1] - road.lead[0] * last.yaw_rate * dt
    road.stop = max(0.0, road.stop - step[0])
    return road

  def _road(self) -> ArRoad:
    lead = self.lead
    return ArRoad(self.way, self.length, over_x(self.way), self.z, self.lanes, self.probs, self.left, self.right, tuple(self.rpy), self.height,
                  (lead.d, lead.y + lead.middle) if lead.alpha > 0.0 else None, lead.alpha, max(0, int(round(lead.shown))), lead.v,
                  lead.close, self.stop, self.stop_alpha)


class Steady:
  """The car nods over every bump, and the picture with it: 9 px up and down on the panel in town, 45 px at most. How far
  one picture lies below the last is read from the pictures themselves (the brightness of the far scene by rows, in 24
  columns), so it depends on no model or device. offset is what to take back, in the picture's pixels; a lasting tilt,
  as on a slope, goes from it within seconds."""
  BLOCKS = 24
  TAU_S = 1.6

  def __init__(self) -> None:
    self.last: np.ndarray | None = None
    self.offset = 0.0

  @classmethod
  def rows(cls, luma: np.ndarray) -> np.ndarray:
    h, w = luma.shape
    part = luma[int(h * 0.20):int(h * 0.52), int(w * 0.10):int(w * 0.90):5]
    n, k = part.shape[1] // cls.BLOCKS, max(4, h // 63)
    rows = part[:, :n * cls.BLOCKS].reshape(part.shape[0], cls.BLOCKS, n).mean(axis=2, dtype=np.float32).T
    total = np.cumsum(np.pad(rows, ((0, 0), (k + 1, k)), mode="edge"), axis=1)
    return rows - (total[:, 2 * k + 1:] - total[:, :-2 * k - 1]) / (2 * k + 1)

  @staticmethod
  def shift(last: np.ndarray, rows: np.ndarray, reach: int) -> float:
    """How many pixels further down rows lies than last; 0 when they do not look alike."""
    inner = last[:, reach:-reach]
    size = np.abs(inner).mean(axis=1) + 0.5
    span = inner.shape[1]
    there = np.lib.stride_tricks.sliding_window_view(rows, span, axis=1)   # blocks x shifts x rows
    miss = (np.abs(there - inner[:, None, :]).mean(axis=2) / size[:, None]).sum(axis=0)
    k = int(miss.argmin())
    if not 0 < k < 2 * reach or miss[k] > 0.92 * float(np.median(miss)):
      return 0.0
    a, b, c = (float(v) for v in miss[k - 1:k + 2])
    return k - reach + (0.5 * (a - c) / (a - 2 * b + c) if a - 2 * b + c > 0 else 0.0)

  def update(self, luma: np.ndarray, dt: float) -> float:
    rows = self.rows(luma)
    if self.last is None or self.last.shape != rows.shape or not 0.0 < dt < 0.3:
      self.offset = 0.0
    else:
      self.offset = self.offset * math.exp(-dt / self.TAU_S) + self.shift(self.last, rows, luma.shape[0] // 32)
      limit = luma.shape[0] * 0.05
      self.offset = max(-limit, min(limit, self.offset))
    self.last = rows
    return self.offset


DRIVER_ALERTS = ("driverdistracted", "driverunresponsive", "toodistracted", "steersaturated", "sleepwarning")
CRASH_ALERTS = ("fcw", "aeb", "stockfcw", "stockaeb")


def alert_light(alert) -> str | None:
  """The light at the panel's ends: "red" for a crash ahead or anything as grave, "orange" when the driver has to look or to steer."""
  if alert is None:
    return None
  name = str(getattr(alert, "alert_type", "") or "").split("/")[0].lower()
  if name in CRASH_ALERTS:
    return "red"
  if any(name.endswith(kind) or name.rstrip("123").endswith(kind) for kind in DRIVER_ALERTS):
    return "orange"
  return "red" if int(getattr(alert, "status", 0) or 0) >= 2 else None


class Ease:
  """Values between 0 and 1 that go where they are told in their own time."""

  def __init__(self) -> None:
    self.values: dict[str, float] = {}

  def update(self, dt: float, **targets) -> None:
    for name, target in targets.items():
      now, target = self.values.get(name, 0.0), float(target)
      step = dt / (0.25 if target > now else 0.32)
      self.values[name] = min(target, now + step) if target > now else max(target, now - step)

  def __getitem__(self, name: str) -> float:
    return float(smoothstep(self.values.get(name, 0.0)))


def lead_middle(distance: float, left: float, seen) -> float | None:
  """How far to the right the middle of the car ahead is, when the model sees the car the radar tells of. The radar tells the place
  of what reflects, up to 1.3 m from there (2026-12)."""
  if len(seen) and float(seen[0].prob) > 0.5:
    ahead, right = float(seen[0].x[0]) - RADAR_TO_CAMERA_M, float(seen[0].y[0])
    if abs(ahead - distance) < max(4.0, 0.2 * distance) and abs(right + left) < 2.5:
      return right
  return None


def read_input(model, radar, calibration, odometry, plan, speed: float) -> ArInput | None:
  """An ArInput from openpilot's messages, or None while they say nothing usable."""
  try:
    path = tuple(np.array(list(v), float) for v in (model.position.x, model.position.y, model.position.z))
    lanes = tuple(tuple(np.array(list(v), float) for v in (line.x, line.y, line.z)) for line in model.laneLines)
    probs = tuple(float(v) for v in model.laneLineProbs)
    if len(path[0]) < 4 or len(lanes) != 4 or len(probs) != 4 or any(len(line[0]) < 4 for line in lanes):
      return None
    rpy = tuple(float(v) for v in calibration.rpyCalib) if calibration is not None else ()
    height = tuple(float(v) for v in calibration.height) if calibration is not None else ()
    if len(rpy) != 3:
      return None
    side = yaw = 0.0
    if yaw_known := odometry is not None and len(odometry.trans) == 3 and len(odometry.rot) == 3:
      side, yaw = float(odometry.trans[1]), float(odometry.rot[2])
    lead = middle = None
    if radar is not None and radar.leadOne.status:
      lead = float(radar.leadOne.dRel), float(radar.leadOne.yRel), float(radar.leadOne.vRel)
      middle = lead_middle(lead[0], lead[1], getattr(model, "leadsV3", ()))
    stop = float(path[0][31]) if plan is not None and int(plan.trafficState) == 1 and len(path[0]) > 31 else None
    new = ArInput(int(model.frameId), int(model.timestampEof) / 1e9, path, lanes, probs, rpy, height[0] if height else 1.36,
                  float(speed), yaw, side, lead, middle, None if stop is None else max(0.0, stop), yaw_known)
    numbers = [*rpy, new.height, new.speed, yaw, side, *(lead or ()), *([] if stop is None else [stop]), *probs]
    if not all(math.isfinite(v) for v in numbers) or not all(np.isfinite(v).all() for line in (path, *lanes) for v in line):
      return None
    return new
  except (AttributeError, TypeError, ValueError, IndexError):
    return None
