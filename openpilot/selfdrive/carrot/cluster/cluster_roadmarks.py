"""What is painted on the road (cereal RoadMarks, made in selfdrive/carrot/road_marks) for the HLV cluster's road.

No raylib here: this reads the message, and says how its lines run and turn into others. cluster_ffsd_road.py moves them along with the car.
Positions are modelV2's: metres, x forward, y to the right. The message has the road tidied up: all its lines run beside one
curve, the middle of our lane, a lane's width apart; a line is named by its place, 0 left of us and 1 right of us.
"""
from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass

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
MAX_CELLS = 1_500_000    # how many steps cutting up all marks of a message may take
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
GLIDE_MAX_M = 1.0        # further away it is another one
MAX_KERB_M = 60.0
SIDE_STEPS = 4           # a side road's kerbs are drawn with as many pieces between two of their points
CUT_LENGTH_M, CUT_WIDTH_M = 1.6, 1.2

COURSE_RATE = 3.0        # 1/s: where a line bends, begins or ends goes to where a new message has it a little elsewhere
COURSE_SAME_M = 8.0, 1.0  # along the road and across it: further away it is another one
ROUND_M = 2.5            # a line bends over this length to either side of the corner
TIP_M = 1.0              # and comes and goes over that one where it begins and ends
MORE_ROWS = 48           # places that are added for that, at most
ONE_LINE_M, ONE_COLOR = 0.1, 12.0      # two lines nearer to each other than this, of colours that are as alike, are one
CENTER_STEP_M = 2.5
OPEN_SAME_M = 4.0
RUN_MIN_M = 0.15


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


def cells(ring: np.ndarray) -> int:
  """How much work it is to cut up, before any of it is done."""
  return len(ring) * (len(ring) + 1 + int(np.ptp(ring[:, 0]) / CUT_LENGTH_M))


# --- the lines -------------------------------------------------------------------------------------------------------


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
