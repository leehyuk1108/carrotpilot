"""What is painted on the road (cereal RoadMarks, made in selfdrive/carrot/road_marks) for the custom cluster's drawn road.

Only for ClusterHudDisplayMode 3 and 5. No raylib here: this reads the message, moves what it says along with the car between two
messages, and says where the drawn traffic light stands and which lamp is lit. cluster_road_draw.py draws it.
Positions are modelV2's: metres, x forward, y to the right. The message has the road tidied up: all its lines run beside one
curve, the middle of our lane, a lane's width apart; a line is named by its place, 0 left of us and 1 right of us.
"""
from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass
from functools import lru_cache
from typing import NamedTuple

import numpy as np

try:
  import cluster_layout2 as L2
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2

STALE_S = 0.5            # without a message for this long only the model's own lines are drawn
FADE_S = 0.3             # what comes, goes or gets another style
PICTURE_MAX_S = 0.7      # and a picture older than this says nothing any more, however late or often its message comes
RESET_S = 1.0            # two messages further apart than this have nothing to do with each other
MAX_MARKS, MAX_POINTS, MAX_MARK_POINTS = 200, 6000, 64
MAX_MARK_M = 60.0        # nothing painted is longer or wider
MAX_PIECES, MAX_CELLS = 6000, 1_500_000      # what cutting up all marks of a message may take: pieces, and steps on the way to them
MAX_LINES, MAX_PLACE, MAX_CENTER_POINTS, MAX_OPEN = 24, 12, 200, 8
MAX_BENDS, MAX_BEND_M = 8, 40.0
MAX_LANE_COUNT, MAX_POSTS = 9, 120
MAX_OTHERS, OTHERS = 40, ("car", "truck", "moto", "ped")
MAX_SIDES, MAX_SIDE_POINTS = 8, 24
FOR_GOOD_M = 1000.0      # an opening that ends there does not end
LANE_MIN_M, LANE_MAX_M = 2.0, 6.0
KINDS = ("crosswalk", "stopLine", "arrow", "symbol", "hatch")
FAINT = {"hatch": 0.74}  # of how much is seen of other paint: ground that nobody may drive on is full of it
COLORS = ("white", "yellow", "blue")
# a style's strands from left to right: how far from the line's middle, as part of the space between two of them; dashed
STRANDS = {"solid": ((0.0, False),), "dashed": ((0.0, True),), "doubleSolid": ((-0.5, False), (0.5, False)),
           "solidDashed": ((-0.5, False), (0.5, True)), "dashedSolid": ((-0.5, True), (0.5, False))}

MARK_FADE_S = 0.12       # time constant; the message fades them itself, ten times a second
GLIDE_S = 0.15           # time constant: what a new message puts a little elsewhere gets there
BESIDE_M = 6.0                 # hatched ground comes with what is told already of it so near
GLIDE_MAX_M = 1.0        # further away it is another one
KERB_S = 0.2             # time constant
MAX_KERB_M = 60.0
SIDE_STEPS = 4           # a side road's kerbs are drawn with as many pieces between two of their points
NEAR_M = -7.5            # the panel's lower edge
FAN_LENGTH_M, FAN_WIDTH_M = 6.0, 1.5  # larger marks are cut up, so that the scene's fades run across them
CUT_LENGTH_M, CUT_WIDTH_M = 1.6, 1.2

COURSE_RATE = 3.0        # 1/s: where a line bends, begins or ends goes to where a new message has it a little elsewhere
COURSE_SAME_M = 8.0, 1.0  # along the road and across it: further away it is another one
ROUND_M = 2.5            # a line bends over this length to either side of the corner
TIP_M = 1.0              # and comes and goes over that one where it begins and ends
MORE_ROWS = 48           # places that are added for that, at most
ONE_LINE_M, ONE_COLOR = 0.1, 12.0      # two lines nearer to each other than this, of colours that are as alike, are one
CENTER_STEP_M = 2.5
LANE_CHANGE_AT_M = 10.0  # where a new message's lane is compared with the one before
OPEN_SAME_M = 4.0
RUN_MIN_M = 0.15
LANE_CHANGE_S = 0.3      # the strip of lanes going over to other numbers

SIGNAL_FADE_S = 0.3
SIGNAL_GREEN_S = 2.0     # after red; the C4's screen shows green as long (ui/mici/onroad/traffic_light.py)
SIGNAL_RED_GAP_S = 2.0   # trafficState is 0 for a moment between red and green
SIGNAL_GREEN_GAP_S = 2.5 # the camera's green one is another one when it has not seen it for so long
SIGNAL_M = 30.0          # where the light stands when neither a stop line nor the plan says it
SIGNAL_NEAR_M, SIGNAL_FAR_M = 7.0, 60.0
SIGNAL_TOLD_M = 150.0    # from the navigation: further away it is not the light ahead of us
ANOTHER_RUN_S = 10.0     # as the web's
SIGNAL_PASSED_M = -2.0
SIGNAL_EASE_S = 0.35
BUMPER_M = 2.0           # the car's front ahead of the camera (cluster_ar)
RED, YELLOW, GREEN = 0, 1, 2          # left to right on a Korean light


@dataclass(frozen=True, slots=True)
class Mark:
  id: int
  kind: str
  color: str
  alpha: float
  xy: np.ndarray   # n x 2
  cx: float = 0.0  # its middle
  cy: float = 0.0


@dataclass(frozen=True, slots=True)
class LineTold:
  place: int            # it runs (place - 0.5) lanes to the right of the middle of ours
  style: str
  color: str
  alpha: float
  edge: bool            # the road ends here
  begin: float = -FOR_GOOD_M      # it is there from so many metres ahead
  end: float = FOR_GOOD_M         # up to there
  bends: tuple[tuple[float, float, float, float], ...] = ()      # x0, x1, y0, y1: up to x0 it runs y0 m to the right of its place, from x1
  #                                                                on y1, and straight over in between; the next one goes on from there

  @property
  def shaped(self) -> bool:
    """Whether it does not just run in its place all along."""
    return bool(self.bends) or self.begin > -FOR_GOOD_M or self.end < FOR_GOOD_M

  def aside(self, x: float) -> float | None:
    """How far to the right of its place it runs that far ahead; None: it is not there."""
    if not self.begin <= x <= self.end:
      return None
    return float(np.interp(x, [v for bend in self.bends for v in bend[:2]], [v for bend in self.bends for v in bend[2:]])) if self.bends else 0.0


@dataclass(frozen=True, slots=True)
class Post:
  id: int
  x: float
  y: float
  height: float
  alpha: float
  striped: bool


@dataclass(frozen=True, slots=True)
class SideTold:
  """A road that goes off to a side. near, far: n x 2, its two kerbs from ours round the corner and out, smooth; fade: how much of
  each of these points is seen; inner: 2 x 2, on the middle of our road before and behind the junction."""
  id: int
  alpha: float
  near: np.ndarray
  far: np.ndarray
  fade: np.ndarray
  line_from: int         # from this point on there is a yellow line in its middle; as many as there are points: none
  inner: np.ndarray


@dataclass(frozen=True, slots=True)
class Other:
  """Somebody on the road: his near end, ahead of the camera and to the right."""
  id: int
  kind: str                             # car, truck, moto, ped
  x: float
  y: float
  speed: float                          # m/s over the ground along our way
  across: float = 0.0                   # and across it, to the right
  faces: int = 0                        # 1: he goes our way, also when he stands just now, -1: toward us, 0: across it, or not told


@dataclass(frozen=True, slots=True)
class RoadMarksInput:
  """One message. eof, when its picture was taken, is by the comma's clock; at, the same, and received by this computer's (they
  differ on a Jetson)."""
  eof: float
  at: float
  received: float
  speed: float = 0.0
  yaw_rate: float = 0.0
  marks: tuple[Mark, ...] = ()
  lines: tuple[LineTold, ...] = ()
  lane_width: float = 0.0
  center: np.ndarray | None = None      # n x 2, the middle of our lane; none: the road is not known
  kerbs: tuple[np.ndarray | None, np.ndarray | None] = (None, None)      # left and right, n x 2: how far the road reaches from
  #                                       there to that side, and how much of its end is seen
  open: tuple[tuple[float, float], ...] = ()       # from, to: no line there
  lane_count: int = 0                   # lanes our way, and ours of them from the left; 0: not known
  lane_index: int = 0
  posts: tuple[Post, ...] = ()
  sides: tuple[SideTold, ...] = ()
  mouths: tuple[tuple[tuple[float, float], ...], tuple[tuple[float, float], ...]] = ((), ())      # as open, for the left and the right kerb
  end: float | None = None              # so far ahead our road ends; without a center only that it does
  others: tuple[Other, ...] = ()        # who else is on the road, as the Jetson has seen them in the road camera's picture
  others_t: float = 0.0                 # when: by the comma's clock, and by this computer's; 0: it does not look
  others_at: float = 0.0
  beside: tuple[bool, bool] = (False, False)       # whether somebody drives in the lane right beside us, left and right, seen through
  #                                                  the windows in the driver camera's picture
  beside_t: float = 0.0                 # when, as others_t and others_at
  beside_at: float = 0.0


def _get(obj, name: str):
  return obj[name] if isinstance(obj, dict) else getattr(obj, name)


def _added(obj, name: str, default):
  """A field that a recording or a comma of before does not have."""
  return obj.get(name, default) if isinstance(obj, dict) else getattr(obj, name, default)


def _marks(told) -> list[Mark]:
  """All their points in one array: a message brings hundreds, ten times a second."""
  heads, flat = [], []
  for m in told:
    kind, alpha, xy = str(_get(m, "kind")), float(_get(m, "alpha")), _get(m, "xy")
    size = len(xy)               # looked at before any of it is read
    if kind not in KINDS or not alpha > 0.0 or not 6 <= size <= 2 * MAX_MARK_POINTS or size % 2:
      continue
    if len(heads) >= MAX_MARKS or len(flat) + size > 2 * MAX_POINTS:
      break
    heads.append((int(_get(m, "id")), kind, str(_get(m, "color")), min(1.0, alpha), size // 2))
    flat += list(xy)
  if not heads:
    return []
  points = np.array(flat, float).reshape(-1, 2)
  count = np.array([head[-1] for head in heads])
  first = np.cumsum(count) - count
  middle = np.add.reduceat(points, first, axis=0) / count[:, None]
  sound = np.logical_and.reduceat((np.abs(points) < 300.0).all(axis=1), first)        # a nan is not
  sound &= (np.maximum.reduceat(points, first, axis=0) - np.minimum.reduceat(points, first, axis=0) <= MAX_MARK_M).all(axis=1)
  return [Mark(name, kind, color, alpha, points[at:at + n], float(cx), float(cy))
          for (name, kind, color, alpha, n), at, (cx, cy), good in zip(heads, first, middle, sound, strict=True) if good]


def _posts(told) -> Iterable[Post]:
  for i, post in enumerate(told):
    if i >= MAX_POSTS:
      break
    x, y, height, alpha = (float(_get(post, name)) for name in ("x", "y", "height", "alpha"))
    if math.isfinite(x + y + height) and abs(x) < 300.0 and abs(y) < 100.0 and height > 0.05 and alpha > 0.0:
      yield Post(int(_get(post, "id")), x, y, min(height, 3.0), min(1.0, alpha), bool(_get(post, "striped")))


def _others(told) -> Iterable[Other]:
  names = set()
  for one in told:
    x, y, speed, across = (float(_get(one, part)) for part in ("x", "y", "speed", "across"))
    name, kind = int(_get(one, "id")), str(_get(one, "kind"))
    sound = math.isfinite(x + y + speed + across) and 0.0 < x < 200.0 and abs(y) < 60.0 and max(abs(speed), abs(across)) < 90.0
    if sound and kind in OTHERS and name not in names:
      names.add(name)
      faces = int(_added(one, "faces", 0))
      yield Other(name, kind, x, y, speed, across, (faces > 0) - (faces < 0))
      if len(names) >= MAX_OTHERS:
        break


def _curve(x: np.ndarray, y: np.ndarray, at: np.ndarray) -> np.ndarray:
  """The smooth curve through the points, there."""
  slope = np.gradient(y, x)
  k = np.clip(np.searchsorted(x, at, side="right") - 1, 0, len(x) - 2)
  h = x[k + 1] - x[k]
  t = (at - x[k]) / h
  u = 1.0 - t
  return (1.0 + 2.0 * t) * u * u * y[k] + t * u * u * h * slope[k] + t * t * (3.0 - 2.0 * t) * y[k + 1] - t * t * u * h * slope[k + 1]


def _smooth(p: np.ndarray) -> np.ndarray:
  """A line through the points, SIDE_STEPS pieces between two of them: round where they are close together, straight along the
  long pieces."""
  d = np.diff(p, axis=0)
  size = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)[:, None]
  way = d / size
  slope = np.empty_like(p)
  slope[1:-1] = (way[1:] * size[1:] + way[:-1] * size[:-1]) / (size[1:] + size[:-1])       # the longer of the two says more
  slope[0], slope[-1] = way[0], way[-1]
  if len(p) > 2:
    slope[0] = 2.0 * way[0] - slope[1]
  t = (np.arange(SIDE_STEPS) / SIDE_STEPS)[None, :, None]
  u, a, b = 1.0 - t, slope[:-1, None] * size[:, None], slope[1:, None] * size[:, None]
  inside = (1.0 + 2.0 * t) * u * u * p[:-1, None] + t * u * u * a + t * t * (3.0 - 2.0 * t) * p[1:, None] - t * t * u * b
  return np.concatenate([inside.reshape(-1, 2), p[-1:]])


def _pairs(flat) -> np.ndarray | None:
  """x0, y0, x1, y1, ... as n x 2, or None."""
  if not 4 <= len(flat) <= 2 * MAX_SIDE_POINTS or len(flat) % 2:
    return None
  p = np.array(list(flat), float).reshape(-1, 2)
  return p if np.abs(p).max() < 300.0 else None          # a nan is not


def _sides(told) -> Iterable[SideTold]:
  names = set()
  for i, side in enumerate(told):
    if i >= MAX_SIDES:
      break
    name, alpha = int(_get(side, "id")), float(_get(side, "alpha"))
    near, far, inner = (_pairs(_get(side, end)) for end in ("near", "far", "inner"))
    if not alpha > 0.0 or name in names or near is None or far is None or near.shape != far.shape:
      continue
    names.add(name)
    n = len(near)
    last = (n - 2) * SIDE_STEPS
    near, far = _smooth(near), _smooth(far)
    fade = np.concatenate([np.ones(last), np.linspace(1.0, 0.0, SIDE_STEPS + 1)])
    if inner is None or len(inner) != 2:
      inner = np.stack([near[0], far[0]])                # nothing to fill
    yield SideTold(name, min(1.0, alpha), near, far, fade, max(0, n - 3) * SIDE_STEPS if bool(_get(side, "centerLine")) else len(near), inner)


def _spans(flat) -> tuple[tuple[float, float], ...]:
  """from, to, from, to, ... """
  ends = [float(v) for _i, v in zip(range(2 * MAX_OPEN), flat, strict=False)]
  return tuple(sorted((a, b) for a, b in zip(ends[::2], ends[1::2], strict=False) if abs(a) < 300.0 and -300.0 < b <= FOR_GOOD_M and b - a > RUN_MIN_M))


def _center(flat, kerbs=()) -> tuple[np.ndarray | None, tuple[np.ndarray | None, np.ndarray | None]]:
  """x0, y0, x1, y1 .. as a smooth curve with a point every CENTER_STEP_M, or None. kerbs: for the left and the right a
  distance and an alpha for each of the points; they come back for the curve's, or None."""
  none = None, (None, None)
  if not 4 <= len(flat) <= 2 * MAX_CENTER_POINTS or len(flat) % 2:
    return none
  xy = np.array(list(flat), float)
  if not np.abs(xy).max() < 300.0:
    return none
  xy = xy.reshape(-1, 2)
  ahead = np.concatenate([[True], np.diff(np.maximum.accumulate(xy[:, 0])) > 0.05])       # only ever ahead
  size, xy = len(xy), xy[ahead]
  if xy[-1, 0] - xy[0, 0] < 10.0:
    return none
  x = xy[:, 0]
  at = np.linspace(x[0], x[-1], max(2, round((x[-1] - x[0]) / CENTER_STEP_M) + 1))
  sides: list[np.ndarray | None] = [None, None]
  for i, (off, alpha) in enumerate(kerbs):
    if len(off) != size or len(alpha) != size:
      continue
    off, alpha = np.array(list(off), float), np.array(list(alpha), float)
    if ((off >= 0.0) & (off <= MAX_KERB_M)).all() and np.isfinite(alpha).all():
      sides[i] = np.stack([_curve(x, off[ahead], at), np.interp(at, x, np.clip(alpha[ahead], 0.0, 1.0))], axis=1)
  return np.stack([at, _curve(x, xy[:, 1], at)], axis=1), (sides[0], sides[1])


def stations(p: np.ndarray) -> np.ndarray:
  """How far along a curve its points are, from where the car is (x = 0)."""
  way = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1])))])
  return way - np.interp(0.0, p[:, 0], way)


def _extent(line) -> tuple:
  """Where a line begins and ends, and its bends. One that is not told well is there all along, in its place."""
  whole = -FOR_GOOD_M, FOR_GOOD_M, ()
  begin, end, flat = float(_added(line, "begin", 0.0)), float(_added(line, "end", 0.0)), _added(line, "bends", ())
  if begin == 0.0 == end:
    begin, end = whole[:2]
  if not (math.isfinite(begin) and math.isfinite(end)) or len(flat) % 4 or len(flat) > 4 * MAX_BENDS:
    return whole
  begin, end = max(begin, -FOR_GOOD_M), min(end, FOR_GOOD_M)
  if not begin < end:
    return whole
  if not len(flat):
    return begin, end, ()
  at = np.array(list(flat), float).reshape(-1, 4)
  if not (np.abs(at[:, :2]).max() <= FOR_GOOD_M and np.abs(at[:, 2:]).max() <= MAX_BEND_M and (np.diff(at[:, :2].reshape(-1)) >= 0.0).all()):
    return whole
  return begin, end, tuple(map(tuple, at.tolist()))


def _lines(told) -> Iterable[LineTold]:
  places = set()
  for i, line in enumerate(told):
    if i >= MAX_LINES:
      break
    place, alpha, style, color = int(_get(line, "place")), float(_get(line, "alpha")), str(_get(line, "style")), str(_get(line, "color"))
    if alpha > 0.0 and abs(place) <= MAX_PLACE and place not in places and style in STRANDS and color in COLORS:
      places.add(place)
      yield LineTold(place, style, color, min(1.0, alpha), bool(_get(line, "edge")), *_extent(line))


def read_message(data, received: float, lag_s: float | None = None, at: float | None = None) -> RoadMarksInput | None:
  """data: RoadMarks, or the same as a dict. lag_s: from the picture to the message, by the comma's clock; at: when the
  message was made, by this computer's. None when it says that it is not valid, or its picture is too old."""
  if not bool(_get(data, "valid")) or (lag_s is not None and not 0.0 <= lag_s <= PICTURE_MAX_S):
    return None
  speed, yaw_rate = float(_get(data, "speed")), float(_get(data, "yawRate"))
  if not (math.isfinite(speed) and math.isfinite(yaw_rate) and abs(speed) < 90.0 and abs(yaw_rate) < 3.0):
    return None
  marks = _marks(_get(data, "marks"))
  width, lines = float(_added(data, "laneWidth", 0.0)), ()
  center, kerbs = _center(_added(data, "center", ()), [(_added(data, f"{side}Edge", ()), _added(data, f"{side}EdgeAlpha", ())) for side in ("left", "right")])
  if not LANE_MIN_M <= width <= LANE_MAX_M:
    center, kerbs = None, (None, None)
  if center is not None:
    lines = tuple(_lines(_added(data, "lines", ())))
  count, index = int(_added(data, "laneCount", 0)), int(_added(data, "laneIndex", 0))
  if not 1 <= index <= count <= MAX_LANE_COUNT:
    count = index = 0
  end = float(_added(data, "roadEnd", 0.0))
  made = received if at is None else at
  eof, others_t, others = int(_get(data, "timestampEof")) * 1e-9, int(_added(data, "othersEof", 0)) * 1e-9, ()
  if 0.0 <= eof - others_t <= PICTURE_MAX_S:
    others = tuple(_others(_added(data, "others", ())))
  else:
    others_t = 0.0
  beside_t = int(_added(data, "besideEof", 0)) * 1e-9
  if beside_t and abs(eof - beside_t) <= PICTURE_MAX_S:
    beside = bool(_get(data, "leftBeside")), bool(_get(data, "rightBeside"))
  else:
    beside, beside_t = (False, False), 0.0
  taken = made - (0.1 if lag_s is None else lag_s)     # the road's picture, by this computer's clock
  return RoadMarksInput(int(_get(data, "timestampEof")) * 1e-9, taken, received, speed, yaw_rate, tuple(marks), lines,
                        width, center, kerbs, _spans(_added(data, "open", ())), count, index, tuple(_posts(_added(data, "posts", ()))),
                        tuple(_sides(_added(data, "sides", ()))), (_spans(_added(data, "leftOpen", ())), _spans(_added(data, "rightOpen", ()))),
                        end if end != 0.0 and abs(end) < 300.0 else None, others, others_t,
                        taken - (eof - others_t) if others_t else 0.0, beside, beside_t, taken - (eof - beside_t) if beside_t else 0.0)


# --- the car's way ---------------------------------------------------------------------------------------------------
@dataclass(slots=True)
class Pose:
  """Where the car is and points to since the first message; travel: how far it has driven."""
  x: float = 0.0
  y: float = 0.0
  heading: float = 0.0   # positive to the left, as yawRate
  travel: float = 0.0

  def moved(self, speed: float, yaw_rate: float, dt: float) -> Pose:
    way, middle = speed * dt, self.heading + yaw_rate * dt * 0.5
    return Pose(self.x + way * math.cos(middle), self.y - way * math.sin(middle), self.heading + yaw_rate * dt, self.travel + way)

  def world(self, p: np.ndarray) -> np.ndarray:
    c, s = math.cos(self.heading), math.sin(self.heading)
    return np.stack([self.x + p[:, 0] * c + p[:, 1] * s, self.y - p[:, 0] * s + p[:, 1] * c], axis=1)

  def place(self, x: float, y: float) -> tuple[float, float]:
    c, s = math.cos(self.heading), math.sin(self.heading)
    return self.x + x * c + y * s, self.y - x * s + y * c

  def sight(self, x: float, y: float) -> tuple[float, float]:
    """seen(), of one place."""
    c, s, x, y = math.cos(self.heading), math.sin(self.heading), x - self.x, y - self.y
    return x * c - y * s, x * s + y * c

  def seen(self, w: np.ndarray) -> np.ndarray:
    c, s = math.cos(self.heading), math.sin(self.heading)
    x, y = w[:, 0] - self.x, w[:, 1] - self.y
    return np.stack([x * c - y * s, x * s + y * c], axis=1)


# --- outlines to triangles -------------------------------------------------------------------------------------------
@lru_cache(maxsize=64)
def fan(n: int) -> np.ndarray:
  i = np.arange(1, n - 1)
  return np.stack([np.zeros_like(i), i, i + 1], axis=1).reshape(-1)


@lru_cache(maxsize=64)
def _quads(n: int) -> np.ndarray:
  return (np.arange(n)[:, None] * 4 + np.array([0, 1, 2, 0, 2, 3])).reshape(-1)


def turning(rings: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """Which of m x n x 2 outlines are convex, and their areas (the sign says which way round they run)."""
  after = np.roll(rings, -1, axis=1)
  d = after - rings
  e = np.roll(d, -1, axis=1)
  cross = d[..., 0] * e[..., 1] - d[..., 1] * e[..., 0]
  area = 0.5 * np.sum(rings[..., 0] * after[..., 1] - rings[..., 1] * after[..., 0], axis=1)
  small = 1e-6 * np.maximum(1.0, np.abs(area))[:, None]
  return (cross >= -small).all(axis=1) | (cross <= small).all(axis=1), area


def finer(ring: np.ndarray) -> np.ndarray:
  """The outline with points between those that are far apart."""
  d = np.roll(ring, -1, axis=0) - ring
  n = np.maximum(1, np.ceil(np.maximum(np.abs(d[:, 0]) / CUT_LENGTH_M, np.abs(d[:, 1]) / CUT_WIDTH_M))).astype(int)
  if n.max() == 1:
    return ring
  of = np.repeat(np.arange(len(ring)), n)
  t = (np.arange(len(of)) - np.repeat(np.cumsum(n) - n, n)) / n[of]
  return ring[of] + d[of] * t[:, None]


def cells(ring: np.ndarray) -> int:
  """How much work cut() has with it, before it does any."""
  return len(ring) * (len(ring) + 1 + int(np.ptp(ring[:, 0]) / CUT_LENGTH_M))


def cut(ring: np.ndarray, most: int = MAX_PIECES) -> np.ndarray | None:
  """q x 4 x 2: any outline as pieces between two distances ahead, none wider than CUT_WIDTH_M. A concave one is right too.
  None: it would be more than so many pieces."""
  a, b = ring, np.roll(ring, -1, axis=0)
  swap = a[:, 0] > b[:, 0]
  lo, hi = np.where(swap[:, None], b, a), np.where(swap[:, None], a, b)
  first, last = float(ring[:, 0].min()), float(ring[:, 0].max())
  levels = np.unique(np.concatenate([np.round(ring[:, 0], 3), np.arange(first, last, CUT_LENGTH_M)]))
  x0, x1 = levels[:-1], levels[1:]
  middle = (x0 + x1) * 0.5
  over = (lo[None, :, 0] < middle[:, None]) & (hi[None, :, 0] > middle[:, None])
  slope = (hi[:, 1] - lo[:, 1]) / np.maximum(hi[:, 0] - lo[:, 0], 1e-9)

  def across(x):
    return lo[None, :, 1] + (x[:, None] - lo[None, :, 0]) * slope[None, :]
  order = np.argsort(np.where(over, across(middle), np.inf), axis=1)
  count = over.sum(axis=1) // 2
  row = np.repeat(np.arange(len(middle)), count)
  if not len(row):
    return np.zeros((0, 4, 2))
  k = np.arange(len(row)) - np.repeat(np.cumsum(count) - count, count)
  left, right = order[row, 2 * k], order[row, 2 * k + 1]
  near, far = across(x0), across(x1)
  l0, r0, l1, r1 = near[row, left], near[row, right], far[row, left], far[row, right]
  n = np.maximum(1, np.ceil(np.maximum(r0 - l0, r1 - l1) / CUT_WIDTH_M)).astype(int)
  if n.sum() > most:
    return None
  of = np.repeat(np.arange(len(row)), n)
  j = np.arange(len(of)) - np.repeat(np.cumsum(n) - n, n)
  t0, t1 = j / n[of], (j + 1) / n[of]
  out = np.empty((len(of), 4, 2))
  out[:, 0, 0] = out[:, 1, 0] = x0[row[of]]
  out[:, 2, 0] = out[:, 3, 0] = x1[row[of]]
  w0, w1 = (r0 - l0)[of], (r1 - l1)[of]
  out[:, 0, 1], out[:, 1, 1] = l0[of] + w0 * t0, l0[of] + w0 * t1
  out[:, 3, 1], out[:, 2, 1] = l1[of] + w1 * t0, l1[of] + w1 * t1
  return out


class Shapes:
  """Several marks as one set of arrays. points[:edge] are the outlines, whose soft edge lies outside them; the rest is
  only for the surface. Everything that a frame needs is worked out here, when a message comes."""

  def __init__(self, rings: list[np.ndarray]) -> None:
    outline, inner, surface, around, owner, inner_owner, sides = [], [], [], [], [], [], []
    at, parts, work, room = 0, [], MAX_CELLS, MAX_PIECES
    alike: dict[int, list[int]] = {}
    for i, ring in enumerate(rings):
      alike.setdefault(len(ring), []).append(i)

    def add(group: np.ndarray, names: np.ndarray, area: np.ndarray, whole: bool) -> None:
      nonlocal at
      m, n = group.shape[:2]
      base = at + np.arange(m)[:, None] * n
      if whole:
        surface.append((base + fan(n)).reshape(-1))
      k = np.arange(n)
      around.append((base[..., None] + np.stack([np.roll(k, 1), k, np.roll(k, -1)], axis=1)).reshape(-1, 3))
      outline.append(group.reshape(-1, 2))
      owner.append(np.repeat(names, n))
      sides.append(np.repeat(np.where(area > 0.0, 1.0, -1.0), n))
      at += m * n

    for names in alike.values():        # most are bars of four corners: all of them at once
      group, names = np.stack([rings[i] for i in names]), np.array(names)
      size = group.max(axis=1) - group.min(axis=1)
      convex, area = turning(group)
      whole = convex & (size[:, 0] <= FAN_LENGTH_M) & (size[:, 1] <= FAN_WIDTH_M)
      if whole.any():
        add(group[whole], names[whole], area[whole], True)
      for ring, i, a in zip(group[~whole], names[~whole], area[~whole], strict=True):
        work -= cells(ring)
        quads = cut(ring, room) if work >= 0 else None
        if quads is None:              # no paint is like that: it is left out, the others are not
          continue
        room -= len(quads)
        parts.append((i, quads))
        add(finer(ring)[None], np.array([i]), np.array([a]), False)
    self.edge = at
    for i, quads in parts:
      surface.append(_quads(len(quads)) + at)
      inner.append(quads.reshape(-1, 2))
      inner_owner.append(np.full(4 * len(quads), i))
      at += 4 * len(quads)
    self.points = np.concatenate(outline + inner) if at else np.zeros((0, 2))
    self.owner = np.concatenate(owner + inner_owner) if at else np.zeros(0, int)
    self.side = np.concatenate(sides) if sides else np.zeros(0)
    ring = np.concatenate(around) if around else np.zeros((0, 3), int)
    self.before, here, self.after = ring[:, 0], ring[:, 1], ring[:, 2]
    # the soft edge: from the outline (here, after) to the same points pushed out, which a frame puts behind all points
    out = here + at
    rim = np.stack([here, self.after, self.after + at, here, self.after + at, out], axis=1).reshape(-1)
    self.index = np.concatenate([*surface, rim]) if at else np.zeros(0, int)


# --- the lines -------------------------------------------------------------------------------------------------------
def without(runs: list[tuple[float, float, float]], gaps: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
  """Runs of paint (from, to, how much of it is seen) with gaps (from, to, how far they have opened)."""
  for lo, hi, opened in gaps:
    if opened <= 0.0:
      continue
    out = []
    for a, b, seen in runs:
      if b <= lo or a >= hi:
        out.append((a, b, seen))
        continue
      if lo - a >= RUN_MIN_M:
        out.append((a, lo, seen))
      if opened < 1.0:
        out.append((max(a, lo), min(b, hi), seen * (1.0 - opened)))
      if b - hi >= RUN_MIN_M:
        out.append((hi, b, seen))
    runs = out
  return runs


class Course:
  """Where a line that does not just run in its place begins, bends and ends: by the way along the road, so that all of it stays on
  the ground while we drive. What a new message has a little elsewhere goes there with time."""
  __slots__ = ("bends", "kind", "off", "speed", "told")

  def __init__(self, told: LineTold, along) -> None:
    """along: which way along the road is that far ahead."""
    begins, ends, self.bends = told.begin > -FOR_GOOD_M, told.end < FOR_GOOD_M, len(told.bends)
    at = np.array([told.begin, told.end, *(v for bend in told.bends for v in bend[:2])], float)
    aside = [v for bend in told.bends for v in bend[2:]]
    at = np.where(np.abs(at) < FOR_GOOD_M, along(at), at * 1e3)
    self.told = np.concatenate([at, aside])
    self.off = self.speed = np.zeros(len(self.told))
    self.kind = begins, ends, tuple(int(np.sign(round(b - a, 1))) for a, b in zip(aside[::2], aside[1::2], strict=True))

  def same(self, other: Course | None) -> bool:
    if other is None or other.kind != self.kind:
      return False
    n, off = 2 + 2 * self.bends, np.abs(other.told - self.told)
    return bool((off[:n] < COURSE_SAME_M[0]).all() and (off[n:] < COURSE_SAME_M[1]).all())

  def tell(self, other: Course) -> None:
    self.off, self.told = self.off + self.told - other.told, other.told

  def step(self, dt: float) -> None:
    push, fade = self.speed + COURSE_RATE * self.off, math.exp(-COURSE_RATE * dt)          # critically damped
    self.off, self.speed = (self.off + push * dt) * fade, (self.speed - COURSE_RATE * push * dt) * fade

  def corners(self) -> tuple:
    """Where it begins and ends, how far aside it is at first, and [(where it bends, by how much)]."""
    now = (self.told + self.off).tolist()
    at, aside = now[2:2 + 2 * self.bends], now[2 + 2 * self.bends:]
    if not at:
      return now[0], now[1], 0.0, ()
    corners = []
    for i in range(0, len(at), 2):
      size = max(0.1, at[i + 1] - at[i])
      lean = (aside[i + 1] - aside[i]) / size
      corners += [(at[i], lean), (at[i] + size, -lean)]
    return now[0], now[1], aside[0], corners

  def aside(self, s: float) -> float | None:
    """LineTold.aside(), there along the way."""
    begin, end, first, corners = self.corners()
    return first + sum(lean * max(0.0, s - at) for at, lean in corners) if begin <= s <= end else None


def with_corners(s: np.ndarray, told: list[Course | None]) -> np.ndarray:
  """The places s along the road, and some more where one of these bends, begins or ends. Those stay on the ground as it does."""
  at, corners, step = [], (-2, -1, 0, 1, 2), ROUND_M * 0.5
  for course in told:
    if course is not None:
      begin, end, _first, bends = course.corners()
      at += [begin] * course.kind[0] + [end] * course.kind[1] + [x for x, _lean in bends]
  more = {round(x / step) + i for x in at for i in corners if s[1] < x < s[-2]}
  more = np.array(sorted(more)[:MORE_ROWS], float) * step
  return np.sort(np.concatenate([s, more[(more > s[1]) & (more < s[-2])]]))


def courses(told: list[Course | None], s: np.ndarray, soft: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """Of so many lines at the places s along the road: how far to the right of its place each runs, and how much of it is there.
  soft: over how many metres an end goes there at least."""
  out, left = np.zeros((len(told), *s.shape)), np.ones((len(told), *s.shape))
  tip, half = np.maximum(TIP_M, soft), ROUND_M
  first_of, at, lean = [], [], []
  for i, course in enumerate(told):
    if course is None:
      continue
    begin, end, first, corners = course.corners()
    if course.kind[0]:
      left[i] = _rise((s - begin) / tip)
    if course.kind[1]:
      left[i] *= 1.0 - _rise((s - end) / tip)
    out[i] = first
    if corners:
      first_of.append((i, len(at), len(at) + len(corners)))
      at += [x for x, _lean in corners]
      lean += [k for _x, k in corners]
  if at:                                         # straight on both sides of a corner, and round in between
    wide = (-1,) + (1,) * s.ndim
    u = s - np.array(at).reshape(wide)
    into = np.minimum(np.maximum(u + half, 0.0), 2.0 * half)
    over = (into * into / (4.0 * half) + np.maximum(u - half, 0.0)) * np.array(lean).reshape(wide)
    for i, a, b in first_of:
      out[i] += over[a:b].sum(axis=0)
  return out, left


def _rise(t: np.ndarray) -> np.ndarray:
  """0 up to half of 1 before 0, 1 from there after it on."""
  t = np.minimum(np.maximum(t + 0.5, 0.0), 1.0)
  return t * t * (3.0 - 2.0 * t)


def joined(off: np.ndarray, alpha: np.ndarray, colors: np.ndarray, goes: list[bool]) -> np.ndarray:
  """Lines at their places off, one row each: where one that goes lies in the very place of one that comes and looks like it, all of
  it is drawn as that one. Two half seen lines over each other are less than a whole one, and it would flicker."""
  for i in np.flatnonzero(goes):
    for k in np.flatnonzero(~np.array(goes)):
      if np.abs(colors[i] - colors[k]).max() < ONE_COLOR:
        share = alpha[i] * np.minimum(np.maximum(2.0 - np.abs(off[i] - off[k]) / ONE_LINE_M, 0.0), 1.0)
        share = np.minimum(share, np.maximum(0.0, 1.0 - alpha[k]))
        alpha[k] += share
        alpha[i] -= share
  return alpha


@dataclass(slots=True)
class Look:
  """How a line was drawn before it got another course: that goes as the new one comes."""
  course: Course | None
  styles: dict[str, float]
  colors: dict[str, float]
  share: float


class Line:
  """One line of the road. seen: how much of it has come; styles and colors: how much of it is drawn in which; course: None when
  it runs in its place all along; past: the looks that go."""
  __slots__ = ("alpha", "colors", "course", "edge", "past", "seen", "styles", "told")

  def __init__(self, told: LineTold, seen: float, course: Course | None = None) -> None:
    self.told: LineTold | None = told
    self.seen, self.alpha, self.edge = seen, told.alpha, float(told.edge)
    self.styles, self.colors = {told.style: 1.0}, {told.color: 1.0}
    self.course, self.past = course, []

  def tell(self, told: LineTold, course: Course | None) -> None:
    """A course that is only a little elsewhere is the same one. With another one all of its look goes over to the new one, in its
    place: nothing slides across the road."""
    self.told = told
    if course is None and self.course is None:
      return
    if self.course is not None and self.course.same(course):
      self.course.tell(course)
      return
    before = next((look for look in self.past if (look.course is None if course is None else course.same(look.course))), None)
    share = self.share
    if before is not None:
      self.past.remove(before)
    self.past.append(Look(self.course, self.styles, self.colors, share))
    if before is None:
      self.course, self.styles, self.colors = course, {told.style: 1.0}, {told.color: 1.0}
    else:
      self.course, self.styles, self.colors = before.course, before.styles, before.colors
      if course is not None:
        self.course.tell(course)

  @property
  def share(self) -> float:
    """How much of the way over from its looks of before is gone."""
    return 1.0 - sum(look.share for look in self.past)

  def run_on(self, dt: float, fade_s: float) -> None:
    for look in (self, *self.past):
      if look.course is not None:
        look.course.step(dt)
    for look in self.past:
      look.share -= dt / fade_s
    self.past = [look for look in self.past if look.share > 0.0]

  def step(self, dt: float) -> bool:
    """False: it has gone."""
    told = self.told
    if self.past or self.course is not None:
      self.run_on(dt, FADE_S)
    self.seen = L2.approach(self.seen, 0.0 if told is None else 1.0, dt, FADE_S)
    if told is not None:
      self.alpha += (told.alpha - self.alpha) * L2.ease(dt, MARK_FADE_S)
      self.edge = L2.approach(self.edge, float(told.edge), dt, FADE_S)
      _over(self.styles, told.style, dt)
      _over(self.colors, told.color, dt)
    return self.seen > 0.0


def _over(shares: dict[str, float], to: str, dt: float) -> None:
  """One of several ways to draw it takes over from the others."""
  if shares.get(to) == 1.0 and len(shares) == 1:
    return
  shares.setdefault(to, 0.0)
  for name in list(shares):
    shares[name] = L2.approach(shares[name], float(name == to), dt, FADE_S)
    if shares[name] <= 0.0 and name != to:
      del shares[name]


class Kerb:
  """Where the road ends on one side, beside the middle of our lane at each of its points. shown: how much of it has taken over
  from the end that the last line has."""
  __slots__ = ("off", "seen", "shown", "told")

  def __init__(self, told: np.ndarray, shown: float) -> None:
    self.told: np.ndarray | None = told
    self.off, self.seen, self.shown = told[:, 0].copy(), told[:, 1].copy(), shown

  def step(self, dt: float) -> bool:
    """False: it has gone."""
    self.shown = L2.approach(self.shown, float(self.told is not None), dt, FADE_S)
    if self.told is not None:
      # where it is suddenly somewhere else it goes and comes again there; it does not sweep across the road
      moved = np.abs(self.told[:, 0] - self.off) > GLIDE_MAX_M
      if moved.any():
        moved = np.convolve(moved, np.ones(5), "same") > 0.0
      self.seen += (np.where(moved, 0.0, self.told[:, 1]) - self.seen) * L2.ease(dt, KERB_S * 0.5)
      k = np.where(moved, self.seen < 0.05, L2.ease(dt, KERB_S))
      self.off += (self.told[:, 0] - self.off) * k
    return self.shown > 0.0


class Side:
  """A road that goes off to a side, where the last message had it in the world."""
  __slots__ = ("off", "points", "shown", "told")

  def __init__(self, told: SideTold, pose: Pose) -> None:
    self.told: SideTold | None = None
    self.shown, self.off = 0.0, np.zeros(0)
    self.tell(told, pose, None)

  def tell(self, told: SideTold, pose: Pose, before: Pose | None) -> None:
    """before: where the car was thought to be until this message."""
    points = pose.world(np.concatenate([told.near, told.far, told.inner]))
    same = before is not None and points.shape == self.points.shape
    self.off = pose.world(before.seen(self.points + self.off)) - points if same else np.zeros_like(points)
    self.points, self.told = points, told

  def seen(self, now: Pose) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """near, far and inner from where the car is now."""
    p, n = now.seen(self.points + self.off), len(self.told.near)
    return p[:n], p[n:2 * n], p[2 * n:]


@dataclass(slots=True)
class Gap:
  """Where no line, or no kerb, is drawn, by the way driven. opened: 0..1."""
  a: float
  b: float
  told: tuple[float, float] | None
  opened: float = 0.0


# --- which lane -------------------------------------------------------------------------------------------------------
class LaneStrip:
  """The strip of lanes under our car: how much of it, of each of its fields and of its words is seen."""

  def __init__(self) -> None:
    self.alpha = 0.0
    self.place = 0.0                    # of the filled field, 0 the leftmost
    self.fields = [0.0] * MAX_LANE_COUNT
    self.words = ("", "")               # before, now
    self.turn = 1.0

  def update(self, count: int, index: int, dt: float) -> bool:
    shown = count > 0 and index > 0
    if shown:
      word = f"{index}차로 / {count}"
      if self.alpha <= 0.0:
        self.place, self.words, self.turn = float(index - 1), ("", word), 1.0
        self.fields = [float(i < count) for i in range(MAX_LANE_COUNT)]
      elif word != self.words[1]:
        self.words, self.turn = (self.words[1], word), 0.0
      step = max(1.0, abs(index - 1 - self.place))
      self.place = L2.approach(self.place / step, (index - 1) / step, dt, LANE_CHANGE_S) * step
      self.fields = [L2.approach(v, float(i < count), dt, LANE_CHANGE_S) for i, v in enumerate(self.fields)]
      self.turn = L2.approach(self.turn, 1.0, dt, LANE_CHANGE_S)
    self.alpha = L2.approach(self.alpha, float(shown), dt, LANE_CHANGE_S)
    return self.alpha > 0.0


# --- the traffic light -----------------------------------------------------------------------------------------------
class Said(NamedTuple):
  """When something was told: by this computer's clock, and by the comma's own (0: not known)."""
  at: float
  made: float = 0.0


NEVER = Said(-math.inf)


def later(a: Said, b: Said) -> float:
  """How much later one thing was told than another, s. The comma's clock counts where it is known of both: one of them may have been
  long on its way. Where the two clocks say the opposite by far the comma has started again (as later() in the web's pretty_marks.js)."""
  came, made = a.at - b.at, a.made - b.made
  return made if a.made > 0.0 and b.made > 0.0 and not (made * came < 0.0 and abs(made) > ANOTHER_RUN_S) else came


class Told(NamedTuple):
  """What the navigation says of the light before us: the seconds left are 0 where it does not know them."""
  lamp: str
  seconds: int
  said: Said


def navigation_light(state, now: float) -> tuple[Told | None, float | None]:
  """And how far away it is, if it says so. A light that is still far away is not the one that we come to first."""
  signal = getattr(state, "nav_signal", None)
  if signal is None or not signal.fresh(now) or (signal.distance_m or 0.0) > SIGNAL_TOLD_M:
    return None, None
  return Told(signal.lamp, signal.remaining(now), Said(signal.received_at, signal.said_at)), signal.distance_m or None


def plan_light(state) -> tuple[int, int, Said | None]:
  at = getattr(state, "road_signal_at", None)
  return (*state.road_signal, None if at is None else Said(*at))


class SignalRule:
  """Which lamp to show. trafficState 1 is a red light. 2 is not a green one: it only says that the model means to drive on,
  which it does on every open road, so green has to come right after red, be seen by the camera or be told by the navigation.
  And only as long as nobody, whoever it is, has told of a red one since then. When the navigation tells of a red one after the
  camera began to see a green one, it is red for as long as the navigation says so, also while the camera goes on seeing green:
  the two of them do not take turns. Who told of it last is found as the web does (SignalLight in pretty_marks.js): by when it was
  told, not by when it was drawn. Less than 0: there is no plan, or none to go by, and nothing that comes later is right after what
  was before. The same rule goes on when another road is drawn."""

  def __init__(self) -> None:
    self.stop_at = self.go_at = -math.inf          # when the plan was last drawn that stops for a red one; and right after that one that drives on
    self.go = NEVER                                # and when that was told
    self.red = NEVER                               # somebody told of a red one last
    self.green_from = self.green = NEVER           # since when the camera has seen a green one, and when last
    self.over = False                              # the navigation's red one is newer than that
    self.state = 0
    self.last = -math.inf

  def lamp(self, traffic: int, seen: int, navigation: Told | None, now: float, said: Said | None = None) -> int | None:
    """said: when the plan told of traffic and seen. Without that: now."""
    said = said or Said(now)
    if not 0.0 <= now - self.last <= RESET_S:
      self.over = False
    self.last = now
    if traffic == 1:
      self.stop_at, self.go_at = now, -math.inf
    elif traffic == 2 and self.state != 2:
      self.go_at, self.go = now if now - self.stop_at <= SIGNAL_RED_GAP_S else -math.inf, said
    elif traffic != 2:
      self.go_at = -math.inf
      if traffic < 0:
        self.stop_at = -math.inf
    self.state = traffic
    if traffic == 1 or seen == 1:
      self.red = said if later(said, self.red) > 0.0 else self.red
      self.green_from = self.green = NEVER
    elif seen == 2 and later(said, self.green) > 0.0:
      if later(said, self.green) >= SIGNAL_GREEN_GAP_S:
        self.green_from = said
      self.green = said
    red = navigation is not None and navigation.lamp == "red"
    newer = red and later(navigation.said, self.green_from) > 0.0
    if newer and later(navigation.said, self.red) > 0.0:
      self.red = navigation.said
    self.over = newer and (self.over or now - self.green.at < SIGNAL_GREEN_GAP_S)
    if traffic == 1 or self.over:
      return RED
    if seen == 1:
      return None
    if (seen == 2 and later(said, self.red) > 0.0) or self.is_green(navigation) or \
       (0.0 <= now - self.go_at < SIGNAL_GREEN_S and later(self.go, self.red) > 0.0 and not red):
      return GREEN
    return None

  def is_green(self, navigation: Told | None) -> bool:
    """Whether the navigation's word is of a green one, and the last one."""
    return navigation is not None and navigation.lamp == "green" and later(navigation.said, self.red) > 0.0

  def seconds(self, lamp: int | None, navigation: Told | None) -> int:
    """How long that lamp still shines: the navigation's, when it means the same one."""
    if navigation is None or lamp is None:
      return 0
    same = self.is_green(navigation) if lamp == GREEN else navigation.lamp == "red" and later(navigation.said, self.green_from) > 0.0
    return navigation.seconds if same else 0


@dataclass(frozen=True, slots=True)
class SignalView:
  forward: float
  lateral: float
  alpha: float
  lamps: tuple[float, float, float]
  seconds: int


class Signal:
  """Where the light stands and how bright each lamp is."""

  def __init__(self, rule: SignalRule | None = None) -> None:
    self.rule = rule or SignalRule()
    self.lamps = [0.0, 0.0, 0.0]
    self.alpha = 0.0
    self.forward = self.lateral = 0.0
    self.fixed = False
    self.passed: int | None = None

  def update(self, now: float, dt: float, speed: float, plan: tuple[int, int, Said | None], navigation: Told | None,
             line: tuple[float, float] | None, stop: float | None, told_m: float | None, side) -> SignalView | None:
    """plan: longitudinalPlan's trafficState and signalObservationColor, and when it said so; line: the stop line of our lane; stop:
    where the model stops; told_m: how far the navigation says it is; side: the road's middle at x."""
    lamp = self.rule.lamp(plan[0], plan[1], navigation, now, plan[2])
    if lamp is None or lamp != self.passed:
      self.passed = None
    place = line[0] if line else stop if plan[0] == 1 and stop is not None else told_m
    if place is None:
      place = SIGNAL_M
    if self.alpha <= 0.0:
      self.forward, self.fixed = place, line is not None
    elif lamp is not None:
      # what stands on the road comes nearer by itself; the 30 m do not
      moved = speed * dt if line or self.fixed else 0.0
      self.fixed = self.fixed or line is not None
      self.forward -= moved
      if line or not self.fixed:
        self.forward += (place - self.forward) * L2.ease(dt, SIGNAL_EASE_S)
    elif self.fixed:
      self.forward -= speed * dt
    if self.fixed and self.forward < SIGNAL_PASSED_M and lamp is not None:
      self.passed = lamp
    if self.passed is not None:
      lamp = None
    self.alpha = L2.approach(self.alpha, 0.0 if lamp is None else 1.0, dt, SIGNAL_FADE_S)
    if lamp is not None:         # a light that goes keeps its lamp
      for i in range(3):
        self.lamps[i] = L2.approach(self.lamps[i], float(i == lamp), dt, SIGNAL_FADE_S)
    if self.alpha <= 0.0:
      self.lamps, self.fixed = [0.0, 0.0, 0.0], False
      return None
    at = max(SIGNAL_NEAR_M, min(SIGNAL_FAR_M, self.forward))
    want = line[1] if line else side(at)
    self.lateral = want if self.alpha < 0.1 else self.lateral + (want - self.lateral) * L2.ease(dt, SIGNAL_EASE_S)
    return SignalView(at, self.lateral, self.alpha, (self.lamps[0], self.lamps[1], self.lamps[2]), self.rule.seconds(lamp, navigation))


# --- all of it, frame by frame ---------------------------------------------------------------------------------------
class Held:
  """A mark that is shown: as the message had it, from where the car was then."""
  __slots__ = ("alpha", "color", "cx", "cy", "gap", "kind", "ox", "oy", "pose", "told", "wx", "wy", "xy")

  def __init__(self, mark: Mark, pose: Pose) -> None:
    self.kind, self.color, self.told, self.xy = mark.kind, mark.color, mark.alpha, mark.xy
    self.cx, self.cy, self.pose = mark.cx, mark.cy, pose
    self.wx, self.wy = pose.place(mark.cx, mark.cy)       # its middle in the world
    self.alpha = self.ox = self.oy = 0.0                  # how much of it is seen; its way over from another place, m
    self.gap = np.zeros_like(self.xy) if mark.kind == "hatch" else None      # of hatched ground the way over of each corner: its pieces stay together


@dataclass(slots=True)
class Posts:
  """The posts beside the lanes, one row each."""
  ids: list[int]
  world: np.ndarray      # n x 2
  height: np.ndarray
  striped: np.ndarray
  told: np.ndarray       # how much of it the message shows
  shown: np.ndarray
  off: np.ndarray        # n x 2, m


@dataclass(slots=True)
class Layer:
  shapes: Shapes
  marks: list[Held]
  shown: np.ndarray      # per mark
  told: np.ndarray
  off: np.ndarray        # per mark, m
  gap: np.ndarray        # per point: hatched ground is one piece of many bars, whose corners go over by themselves
  left: float = 1.0      # of these ways


class RoadMarksView:
  def __init__(self, rule: SignalRule | None = None) -> None:
    self.signal = Signal(rule)
    self.strip = LaneStrip()
    self.last: float | None = None
    self.amount = 0.0
    self.heard: RoadMarksInput | None = None     # the last picture's message as it first came
    self._forget()

  def _forget(self) -> None:
    self.message: RoadMarksInput | None = None
    self.marks: dict[int, Held] = {}
    self.pose = Pose()           # at the last message
    self.now = Pose()            # at this frame
    self.road = 0.0              # how much of the message's road is drawn, the rest is the model's own lines
    self.lines: dict[int, Line] = {}         # by their place
    self.width = 0.0
    self.center = self.slide = np.zeros(0)   # the middle of our lane in the world, and its way over from where it was, m to the right
    self.sides = [0.0, 0.0]      # the places of the outermost lines
    self.kerbs: list[Kerb | None] = [None, None]
    self.gaps: list[Gap] = []
    self.mouths: list[list[Gap]] = [[], []]  # in our left and our right kerb
    self.ends: list[Gap] = []                # from where our road ends on
    self.roads: dict[int, Side] = {}         # those that go off to a side; the ones that go are still told what they were
    self.going: set[int] = set()
    self.joined = 0.0            # while the car turns where our road ends: the far kerb goes on from one of them to the other
    self.paint: Layer | None = None
    self.posts: Posts | None = None
    self.shift: float | None = None

  def update(self, state, now: float) -> bool:
    """One frame. False: nothing of this is on the screen."""
    message = getattr(state, "road_marks", None)
    dt = 0.0 if self.last is None else now - self.last
    self.last = now
    if not 0.0 <= dt <= RESET_S:
      self._forget()
      self.signal, self.strip, self.amount, dt = Signal(self.signal.rule), LaneStrip(), 0.0, 0.0
    if message is not None:
      # the same picture sent again, or one from before it, is nothing new and does not keep what is shown alive
      if self.heard is not None and -RESET_S <= message.eof - self.heard.eof <= 0.0:
        message = self.heard
      self.heard = message
    fresh = message is not None and now - message.received <= STALE_S and now - message.at <= PICTURE_MAX_S
    if not fresh and self.amount <= 0.0:
      if self.message is not None:
        self._forget()
        self.strip = LaneStrip()
      return False
    if fresh and (self.message is None or message.eof != self.message.eof):
      self._take(message)
    self.amount = L2.approach(self.amount, 1.0 if fresh else 0.0, dt, FADE_S)
    known = self.message
    # The way since then. Not much further than the messages go: without them the last speed is only a guess.
    since = min(max(0.0, now - (self.shift or 0.0) - known.eof), STALE_S + PICTURE_MAX_S)
    self.now = self.pose.moved(known.speed if abs(known.speed) > 0.1 else 0.0, known.yaw_rate, since)
    for layer in (self.paint, self.posts):
      if layer is not None:
        layer.shown += (layer.told - layer.shown) * L2.ease(dt, MARK_FADE_S)
        layer.off *= math.exp(-dt / GLIDE_S)
    if self.paint is not None:
      self.paint.left *= math.exp(-dt / GLIDE_S)
    told = known.center is not None
    self.road = L2.approach(self.road, float(fresh and told), dt, FADE_S)
    if len(self.center):
      self.slide *= math.exp(-dt / GLIDE_S)
      self.lines = {place: line for place, line in self.lines.items() if line.step(dt)}
      self.kerbs = [kerb if kerb is not None and kerb.step(dt) else None for kerb in self.kerbs]
      self.width += (known.lane_width - self.width) * L2.ease(dt, GLIDE_S) if told else 0.0
      ends = [place for place, line in self.lines.items() if line.told is not None]
      for i, to in enumerate((min(ends), max(ends)) if ends else ()):
        self.sides[i] += (to - self.sides[i]) * L2.ease(dt, GLIDE_S)
    for gaps in (self.gaps, *self.mouths, self.ends):
      for gap in gaps:
        gap.opened = L2.approach(gap.opened, float(gap.told is not None), dt, FADE_S)
        if gap.told is not None:
          gap.a, gap.b = (v + (to - v) * L2.ease(dt, GLIDE_S) for v, to in zip((gap.a, gap.b), gap.told, strict=True))
      gaps[:] = [gap for gap in gaps if gap.told is not None or gap.opened > 0.0]
    self.joined = L2.approach(self.joined, float(known.center is None and known.end is not None), dt, FADE_S)
    for name, side in list(self.roads.items()):
      side.shown += ((0.0 if name in self.going else side.told.alpha) - side.shown) * L2.ease(dt, MARK_FADE_S)
      side.off *= math.exp(-dt / KERB_S)
      if name in self.going and side.shown < 0.01:
        del self.roads[name]
    self.strip.update(known.lane_count if fresh else 0, known.lane_index if fresh else 0, dt)
    return True

  def _take(self, message: RoadMarksInput) -> None:
    before, old = self.message, None
    if before is None or not 0.0 < message.eof - before.eof <= RESET_S:
      amount = self.amount
      self._forget()
      self.amount = amount
    else:
      # this frame's places of what is shown, by the old message
      if self.paint is not None:
        for held, alpha, off in zip(self.paint.marks, self.paint.shown, self.paint.off, strict=True):
          held.alpha, held.ox, held.oy = float(alpha), float(off[0]), float(off[1])
          if held.gap is not None:
            held.gap = held.gap * self.paint.left
      old = self.pose.moved(before.speed, before.yaw_rate, message.eof - before.eof)
      self.pose = self.pose.moved((before.speed + message.speed) * 0.5, (before.yaw_rate + message.yaw_rate) * 0.5, message.eof - before.eof)
      dx, dy = self.pose.x - old.x, self.pose.y - old.y        # the same place looked this much nearer until now
      for held in self.marks.values():
        if held.gap is not None:
          held.gap = held.gap + (dx, dy)
          continue
        held.ox += dx
        held.oy += dy
      if self.posts is not None:
        self.posts.off += (dx, dy)
    shift = message.at - message.eof
    self.shift = shift if self.shift is None or abs(shift - self.shift) > 0.1 else self.shift + (shift - self.shift) * 0.1
    self.message = message
    known = {name for name, held in self.marks.items() if held.gap is not None}
    gone, self.marks = self.marks, {}
    for mark in message.marks:
      held, last = Held(mark, self.pose), gone.pop(mark.id, None)
      if last is not None and last.kind == held.kind:
        held.alpha = last.alpha
        if held.gap is not None:
          gap = last.pose.world(last.xy) + last.gap - held.pose.world(held.xy) if len(last.xy) == len(held.xy) else None
          if gap is not None and np.abs(gap).max() <= GLIDE_MAX_M:
            held.gap = gap
          else:                           # it is another one: it comes with those beside it, which may go on where it begins
            known.discard(mark.id)
          self.marks[mark.id] = held
          continue
        ox, oy = last.wx + last.ox - held.wx, last.wy + last.oy - held.wy
        if math.hypot(ox, oy) <= GLIDE_MAX_M:
          held.ox, held.oy = ox, oy
      self.marks[mark.id] = held
    for name, held in gone.items():
      held.told = 0.0
      if held.alpha > 0.02 and name not in self.marks:
        self.marks[name] = held
    self._together(known)
    self.paint = self._layer()
    self._posts(message)
    for told in message.sides:
      if told.id in self.roads:
        self.roads[told.id].tell(told, self.pose, old)
      else:
        self.roads[told.id] = Side(told, self.pose)
    self.going = self.roads.keys() - {told.id for told in message.sides}
    self.gaps = self._open(message, self.gaps, message.open)
    self.mouths = [self._open(message, gaps, told) for gaps, told in zip(self.mouths, message.mouths, strict=True)]
    self.ends = self._open(message, self.ends, () if message.end is None or message.center is None else ((message.end, FOR_GOOD_M),))
    if message.center is not None:
      self._road(message)

  def _posts(self, message: RoadMarksInput) -> None:
    old, new = self.posts, message.posts
    if old is None and not new:
      return
    row = {name: i for i, name in enumerate(old.ids)} if old is not None else {}
    now = {post.id: post for post in new}
    gone = [i for name, i in row.items() if name not in now and old.shown[i] > 0.02]
    ids = [*now, *(old.ids[i] for i in gone)]
    if not ids:
      self.posts = None
      return
    n = len(now)
    out = Posts(ids, np.zeros((len(ids), 2)), np.ones(len(ids)), np.zeros(len(ids), bool), np.zeros(len(ids)), np.zeros(len(ids)), np.zeros((len(ids), 2)))
    if now:
      out.world[:n] = self.pose.world(np.array([(post.x, post.y) for post in now.values()]))
    for i, post in enumerate(now.values()):
      out.height[i], out.striped[i], out.told[i] = post.height, post.striped, post.alpha
      before = row.get(post.id)
      if before is not None:
        out.shown[i], out.height[i] = old.shown[before], old.height[before] + 0.3 * (post.height - old.height[before])
        off = old.world[before] + old.off[before] - out.world[i]
        out.off[i] = off if math.hypot(*off) <= GLIDE_MAX_M else 0.0
    for i, before in enumerate(gone, n):
      out.world[i], out.off[i], out.height[i] = old.world[before], old.off[before], old.height[before]
      out.striped[i], out.shown[i] = old.striped[before], old.shown[before]
    self.posts = out

  def _together(self, known: set[int]) -> None:
    """What comes anew of hatched ground goes over with that beside it."""
    hatch = [(name in known, held) for name, held in self.marks.items() if held.gap is not None]
    old, new = [held for was, held in hatch if was], [held for was, held in hatch if not was]
    if not old or not new:
      return
    places, gaps = np.concatenate([held.pose.world(held.xy) for held in old]), np.concatenate([held.gap for held in old])
    for held in new:
      d = held.pose.world(held.xy)[:, None] - places
      d = d[..., 0] ** 2 + d[..., 1] ** 2
      held.gap = gaps[np.argmin(d, axis=1)] * (d.min(axis=1) < BESIDE_M ** 2)[:, None]

  def _layer(self) -> Layer | None:
    marks = list(self.marks.values())
    if not marks:
      return None
    pose = self.pose
    shapes = Shapes([m.xy if m.pose is pose else pose.seen(m.pose.world(m.xy)) for m in marks])      # cut up as we see it now
    shapes.points = pose.world(shapes.points)
    gap = np.zeros_like(shapes.points)
    for i, held in enumerate(marks):
      if held.gap is not None and held.gap.any():
        mine = np.flatnonzero(shapes.owner == i)
        d = shapes.points[mine][:, None] - held.pose.world(held.xy)
        gap[mine] = held.gap[np.argmin(d[..., 0] ** 2 + d[..., 1] ** 2, axis=1)]
    return Layer(shapes, marks, np.array([m.alpha for m in marks]), np.array([m.told for m in marks]), np.array([(m.ox, m.oy) for m in marks]), gap)

  def _open(self, message: RoadMarksInput, old: list[Gap], told: tuple[tuple[float, float], ...]) -> list[Gap]:
    """The gaps that there are now: those of before that are still told of, new ones, and the ones that go."""
    gaps = []
    ends = np.array(told, float).reshape(-1)
    if message.center is not None and len(ends):
      x = message.center[:, 0]
      ends = np.interp(ends, x, stations(message.center)) + np.minimum(0.0, ends - x[0]) + np.maximum(0.0, ends - x[-1])
    for a, b in (ends + self.pose.travel).reshape(-1, 2).tolist():
      gap = min(old, key=lambda gap, a=a, b=b: abs(gap.a + gap.b - a - b), default=None)
      if gap is not None and abs(gap.a + gap.b - a - b) < 2.0 * OPEN_SAME_M:
        old.remove(gap)
        gap.told = a, b
      else:
        gap = Gap(a, b, (a, b))
      gaps.append(gap)
    for gap in old:
      gap.told = None
      gaps.append(gap)
    return gaps

  def _by_way(self, message: RoadMarksInput, x: np.ndarray) -> np.ndarray:
    """What is so far ahead of the camera, by the way driven."""
    at = message.center[:, 0]
    return np.interp(x, at, stations(message.center)) + np.minimum(0.0, x - at[0]) + np.maximum(0.0, x - at[-1]) + self.pose.travel

  def _road(self, message: RoadMarksInput) -> None:
    """The message's lines, the road's ends and the curve that they run beside. Over a line the car gets into another lane: the message then
    counts the places from there, and its curve is that lane's. On the screen the lines stay where they are."""
    new = message.center
    slide = np.zeros(len(new))
    kerbs, self.kerbs = self.kerbs, [None, None]
    first = self.road <= 0.0 or not len(self.center)                 # then all of the road comes at once
    if not first:
      old = self.pose.seen(self.center)
      old[:, 1] += self.slide
      at = np.clip(new[:, 0], old[0, 0], old[-1, 0])            # past the end of the old one as there
      slide = np.interp(at, old[:, 0], old[:, 1]) - np.interp(at, new[:, 0], new[:, 1])
      lanes = round(-float(np.interp(LANE_CHANGE_AT_M, new[:, 0], slide)) / message.lane_width)
      for side, kerb in zip((1.0, -1.0), kerbs, strict=True):
        if kerb is not None:
          kerb.off = np.interp(new[:, 0], old[:, 0], kerb.off) + side * lanes * message.lane_width
          kerb.seen = np.interp(new[:, 0], old[:, 0], kerb.seen)
      if lanes:
        slide += lanes * message.lane_width * np.hypot(1.0, np.gradient(new[:, 1], new[:, 0]))
        self.lines = {place - lanes: line for place, line in self.lines.items()}
        self.sides = [side - lanes for side in self.sides]
    else:
      self.lines, self.width, kerbs = {}, message.lane_width, [None, None]
      # in front of a crosswalk no line may be seen
      count, index = (message.lane_count, message.lane_index) if message.lane_count else (1, 1)
      places = [line.place for line in message.lines] or [1 - index, 1 + count - index]
      self.sides = [float(min(places)), float(max(places))]
    self.center, self.slide = self.pose.world(new), slide
    for i, (kerb, now) in enumerate(zip(kerbs, message.kerbs, strict=True)):
      if kerb is not None:
        kerb.told = now
      elif now is not None:
        kerb = Kerb(now, float(first))
      self.kerbs[i] = kerb
    told = {line.place: line for line in message.lines}
    own = {place: Course(line, lambda x: self._by_way(message, x)) for place, line in told.items() if line.shaped}
    for place, line in self.lines.items():
      if place in told:
        line.tell(told.pop(place), own.get(place))
      else:
        line.told = None
    for place, line in told.items():
      self.lines[place] = Line(line, float(first), own.get(place))

  def middle(self) -> np.ndarray:
    """n x 2: where the middle of our lane is seen now."""
    p = self.now.seen(self.center)
    p[:, 1] += self.slide
    return p

  def courses(self) -> list[Course | None]:
    """Of each line that does not just run in its place, or did not a moment ago; empty: there is none."""
    return [look.course for line in self.lines.values() if line.course is not None or line.past for look in (line, *line.past)]

  def seen_at(self, place: int, s: float) -> float:
    """How much is seen of a line that runs in that place there, so far ahead, whichever it is."""
    most = 0.0
    for own, line in self.lines.items():
      aside = 0.0 if line.course is None else line.course.aside(s + self.now.travel)
      if aside is not None and abs(own - place + aside / max(self.width, 1.0)) < 0.3:
        most = max(most, line.seen * line.share)
    return most

  def rim(self, right: bool, s: np.ndarray) -> np.ndarray:
    """How far to the right of the middle of our lane the outermost line is that is there at each of the places s ahead."""
    out, sign = None, 1.0 if right else -1.0
    for place in sorted((place for place in self.lines if (place > 0) == right), key=abs):
      line = self.lines[place]
      looks = line, *line.past
      aside, left = courses([look.course for look in looks], s + self.now.travel, np.zeros(len(s)))
      share = np.array([look.share for look in looks])[:, None]
      at, there = (place - 0.5) * self.width + (aside * share).sum(axis=0), (left * share).sum(axis=0) * line.seen
      out = at if out is None else out + sign * np.maximum(sign * (at - out), 0.0) * there
    return np.full(len(s), sign * 0.5 * self.width) if out is None else out

  def open_now(self, gaps: list[Gap] | None = None) -> list[tuple[float, float, float]]:
    """[(from, to, how far it has opened)] along the road ahead, for the lines or for others. Where it ends there is nothing more."""
    way = self.now.travel
    return [(gap.a - way, gap.b - way, gap.opened * self.amount) for gap in (*(self.gaps if gaps is None else gaps), *self.ends)]

  def end_now(self) -> tuple[float, float] | None:
    """(how far along the road ahead it ends, how much of that is seen)"""
    gap = max(self.ends, key=lambda gap: gap.opened, default=None)
    return None if gap is None else (gap.a - self.now.travel, gap.opened * self.amount)

  def crossing(self) -> float | None:
    """How far ahead the middle of the nearest junction is."""
    ahead = []
    for name, side in self.roads.items():
      if name not in self.going:
        n = len(side.told.near)
        x = float(self.now.seen(side.points[[0, n]])[:, 0].mean())
        if x > 0.0:
          ahead.append(x)
    return min(ahead, default=None)

  def stop_line(self, center) -> tuple[float, float] | None:
    """(x, y) of the nearest stop line across our way. center: the way's lateral at a distance ahead."""
    best = None
    for held in self.paint.marks if self.paint is not None else ():
      if held.kind != "stopLine" or held.told <= 0.0:
        continue
      p = self.now.seen(held.pose.world(held.xy))
      x = float(p[:, 0].mean())
      middle = center(max(0.0, x))
      if SIGNAL_PASSED_M - 1.0 < x < SIGNAL_FAR_M and p[:, 1].min() < middle + 0.8 and p[:, 1].max() > middle - 0.8 and (best is None or x < best[0]):
        best = x, min(max(middle, float(p[:, 1].min())), float(p[:, 1].max()))
    return best

  def light(self, state, path, now: float, dt: float) -> SignalView | None:
    """The traffic light, with a message or without: the planner and the navigation tell of it. path: the way as it is drawn."""
    def center(x):
      return L2.lateral_at(path, x) or 0.0
    navigation, metres = navigation_light(state, now)
    way = state.model_path
    speed = self.message.speed if self.message is not None else max(0.0, state.speed_kph) / 3.6
    return self.signal.update(now, dt, speed, plan_light(state), navigation, self.stop_line(center), way[-1].forward_m + BUMPER_M if way else None,
                              metres, center)
