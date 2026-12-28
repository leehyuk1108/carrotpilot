"""The road of the FFSD cluster (ClusterHudDisplayMode 5) from frame to frame. No raylib here; cluster_ffsd_draw.py draws it.

All of it lies on the ground: the middle of our lane is a row of stations STEP_M apart that stay where they are while the car
drives past them (cluster_ffsd_world.Motion), and every line of the road is so far to the side of each. A message, be it the
road marks' (cluster_roadmarks) or the model's, is laid where the car was when its picture was taken. What it has elsewhere
goes there with settle(), sideways only: along the road nothing ever slides, so the dashes go by as fast as we drive.
A line stays the same line when we change lanes, when lanes come and go, and when one kind of message takes over from the other.
"""
from __future__ import annotations

import math
from copy import copy
from dataclasses import dataclass, replace

import numpy as np

try:
  import cluster_layout2 as L2
  import cluster_roadmarks as M
  from cluster_ffsd_camera import Spring
  from cluster_ffsd_world import AHEAD_S, KEEP_S, ModelTold, Motion, settle
  from cluster_lanes import LaneLight
  from cluster_road import clip, steady
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_roadmarks as M
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_camera import Spring
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_world import AHEAD_S, KEEP_S, ModelTold, Motion, settle
  from openpilot.selfdrive.carrot.cluster.cluster_lanes import LaneLight
  from openpilot.selfdrive.carrot.cluster.cluster_road import clip, steady

STEP_M, BACK_M, AHEAD_M = 2.5, 25.0, 130.0
COUNT = int((BACK_M + AHEAD_M) / STEP_M) + 1
FADE_S = 0.35                # what comes and goes
ALPHA_S = 0.2                # time constant: what a message says of how much of something is seen
# 1/s, how fast lines go to where they are told, that far ahead: far away every message has them a little elsewhere
RATE_AT_M, RATE = (8.0, 25.0, 60.0, 110.0), (4.0, 2.4, 1.4, 1.0)
AFAR_M, SWEEP_M, BESIDE_M = 14.0, 1.6, 0.35     # from there on a road that is told more than that elsewhere does not sweep over: what of it is not
#                              next to where it was goes and comes again there; further ahead it takes more, as much as looks the same
UNHURRIED_MPS, UNHURRIED_M, HURRY = 0.2, 0.3, 2.0     # _unhurried
EASY_M = 0.12                # aside from station to station: a bend and not a corner
MARK_RATE, SIDE_RATE = 2.0, 1.6
SPAN_RATE = 8.0, 2.0         # an opening's ends are told as they are to move; one without an end comes from afar in no time
OPEN_SOFT_M, OPEN_SOFT_S = 2.0, 0.6      # what a line's end at an opening goes over, at least; and when that moves
SAME_LINE = 0.45             # lanes: a line that is told nearer to one that is there is that one
IN_PLACE = 0.3               # and one that bends is still in its place
MARKS_HOLD_S = 0.4           # without the marks' road for longer than this it is the model's
MODEL_STALE_S = 0.6
LOOKS_S = 3.0                # for so long the lines keep the look that the marks told last
SCALE_S, SCALE_MPS = 4.0, 3.0      # the marks' metres along the road are the wheels' ones (their own come short), over this time
JUMP_M = 1.0                 # a kerb that is further from where it was goes and comes again there
UNSURE_S = 1.2               # as long as it takes a kerb to go that is not told so surely any more: often it is again in a moment
OWN_AT_M = 10.0
NEAR_ROWS = 60               # of a message's curve, one for each metre: as far as we look for where we are on it
ELSEWHERE_AT_M, ELSEWHERE_M = 32.0, 5.0     # a road that is so much elsewhere this near is another one
LANE_M = (2.6, 4.6)
PROB = (0.12, 0.40)          # of the model's own lines; as much as it takes to see one
PROB_FAR = (0.35, 0.60)      # and of those one lane further
EDGE_SURE = (0.05, 0.45)
CHANGE_S, CHANGE_FROM, CHANGE_MPS, CHANGE_LEAN = 1.5, 0.25, 4.0, (0.2, 0.35, 1.7)     # Changing: how long it holds, from how many lanes aside on, no slower
CHANGE_QUIET = 0.12, 0.15, 0.3               # only the signal: lanes aside and m/s to the side as the model has it, and lanes from there to where we have them
CHANGE_NEW = 0.3              # and lanes from where it belongs: a line that was not seen before
CHANGE_BLIND_S, BENDS_AT_M = 5.0, (2.0, 12.0)       # nothing is seen of the lines; there the road lies right
OVER = 0.55, 0.7             # lanes from the middle of ours: we are in the next one; when nobody says that we go there
UNDER_M, UNDER_HALF_M = 3.0, 1.0
LEAST_STEP_M = 0.02          # two points of a line that are nearer to each other are one
BUMPER_M = 1.5               # our car is drawn a little smaller, so its front is here


class Glide:
  """A number that follows another one, which may jump: then it goes over to it, and its speed does not jump either."""
  __slots__ = ("off", "speed", "told", "value")

  def __init__(self, told: float) -> None:
    self.told = self.value = told
    self.off = self.speed = 0.0

  def to(self, told: float, rate: float, dt: float, moved: float = 0.0) -> float:
    """moved: how far the number itself went since the last frame; the rest of the way to told is a jump."""
    self.off += self.told + moved - told
    self.told = told
    self.off, self.speed = settle(self.off, self.speed, rate, dt)
    self.value = told + self.off
    return self.value


class RoadLine(M.Line):
  """One line of the road, and which row of the numbers beside the stations is its."""
  __slots__ = ("place", "row", "uid")

  def __init__(self, told: M.LineTold, uid: int, row: int, seen: float, course: M.Course | None = None) -> None:
    super().__init__(told, seen, course)
    self.uid, self.row, self.place = uid, row, told.place

  def step(self, dt: float) -> bool:
    told = self.told
    if self.past or self.course is not None:
      self.run_on(dt, FADE_S)
    self.seen = L2.approach(self.seen, 0.0 if told is None else 1.0, dt, FADE_S)
    if told is not None:
      self.alpha += (told.alpha - self.alpha) * L2.ease(dt, ALPHA_S)
      self.edge = L2.approach(self.edge, float(told.edge), dt, FADE_S)
      M._over(self.styles, told.style, dt)
      M._over(self.colors, told.color, dt)
    return self.seen > 0.0


@dataclass(slots=True)
class RoadTold:
  """One message's road, from where the car was at t."""
  t: float
  curve: np.ndarray                        # n x 2, the middle of our lane, only ever ahead
  lines: list[tuple[M.LineTold, float | np.ndarray]]      # and how far to the right of it, one number or one for each of its points
  kerbs: tuple = (None, None)              # n x 2 each: how far the road reaches to that side, how much of its end is seen
  width: float = 3.3
  sure: bool = True                        # it knows the lines' styles


@dataclass(slots=True)
class Span:
  """Where no line, or no kerb, is: from station a to station b."""
  a: Glide
  b: Glide
  told: tuple[float, float] | None
  opened: float = 0.0
  fast: float = 0.0            # m/s, how fast its ends move


class Side:
  """A road that goes off to a side."""
  __slots__ = ("off", "points", "shown", "speed", "told")

  def __init__(self, told: M.SideTold, pose: M.Pose) -> None:
    self.told, self.shown = told, 0.0
    self.points = pose.world(np.concatenate([told.near, told.far, told.inner]))
    self.off = self.speed = np.zeros_like(self.points)

  def tell(self, told: M.SideTold, pose: M.Pose) -> None:
    points = pose.world(np.concatenate([told.near, told.far, told.inner]))
    if points.shape == self.points.shape:
      self.off = self.off + self.points - points
    else:
      self.off = self.speed = np.zeros_like(points)
    self.points, self.told = points, told

  def seen(self, now: M.Pose) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    p, n = now.seen(self.points + self.off), len(self.told.near)
    return p[:n], p[n:2 * n], p[2 * n:]


# --- what is painted -------------------------------------------------------------------------------------------------
LINE_NEAR_M = 0.4            # hatched ground that begins no farther from a line belongs to it
WIDE_M = 1.6                 # a mark is cut into pieces no wider than this


def split(ring: np.ndarray) -> list[tuple]:
  """An outline (ahead, right) as pieces beside each other, each [(from, to) at its left, (from, to) at its right] with their
  lateral, and whether paint goes on beyond that side: (y0, lo0, hi0, y1, lo1, hi1, ends at y0, ends at y1)."""
  a, b = ring, np.roll(ring, -1, axis=0)
  swap = a[:, 1] > b[:, 1]
  lo, hi = np.where(swap[:, None], b, a), np.where(swap[:, None], a, b)
  first, last = float(ring[:, 1].min()), float(ring[:, 1].max())
  levels = np.unique(np.concatenate([np.round(ring[:, 1], 2), np.arange(first, last, WIDE_M)]))
  y0, y1 = levels[:-1], levels[1:]
  middle = (y0 + y1) * 0.5
  over = (lo[None, :, 1] < middle[:, None]) & (hi[None, :, 1] > middle[:, None])
  slope = (hi[:, 0] - lo[:, 0]) / np.maximum(hi[:, 1] - lo[:, 1], 1e-9)

  def across(y):
    return lo[None, :, 0] + clip(y[:, None] - lo[None, :, 1], 0.0, hi[None, :, 1] - lo[None, :, 1]) * slope[None, :]
  order = np.argsort(np.where(over, across(middle), np.inf), axis=1)
  near, far, count = across(y0), across(y1), over.sum(axis=1) // 2
  bands = []
  for i, n in enumerate(count.tolist()):
    bands.append([(float(near[i, order[i, 2 * k]]), float(near[i, order[i, 2 * k + 1]]), float(far[i, order[i, 2 * k]]), float(far[i, order[i, 2 * k + 1]]))
                  for k in range(n)])
  out = []
  for i, band in enumerate(bands):
    left = [piece[2:] for piece in bands[i - 1]] if i else []
    right = [piece[:2] for piece in bands[i + 1]] if i + 1 < len(bands) else []
    for lo0, hi0, lo1, hi1 in band:
      out.append((y0[i], lo0, hi0, y1[i], lo1, hi1, not any(abs(p - lo0) + abs(q - hi0) < 0.05 for p, q in left),
                  not any(abs(p - lo1) + abs(q - hi1) < 0.05 for p, q in right)))
  return out


def bars(rings: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """k x 12, the pieces of m x 4 x 2 outlines: where the left side of each begins (ahead, right), which way that runs and how far; the
  same of its right side; and whether the paint ends beyond them. And of which outline each is. A bar stays one, however it lies."""
  d = np.roll(rings, -1, axis=1) - rings
  size = np.maximum(np.hypot(d[..., 0], d[..., 1]), 1e-6)
  m = np.arange(len(rings))
  k = (np.abs(d[:, 0, 0]) + np.abs(d[:, 2, 0]) < np.abs(d[:, 1, 0]) + np.abs(d[:, 3, 0])).astype(int)      # the two sides that run along the road
  ends = []
  for i in (k, k + 2):
    a, way, length = rings[m, i], d[m, i], size[m, i]
    back = way[:, 0] < 0.0
    a = np.where(back[:, None], a + way, a)
    ends.append(np.concatenate([a, np.where(back[:, None], -way, way) / length[:, None], length[:, None]], axis=1))
  a, b = ends
  n = np.maximum(1, np.ceil(np.hypot(*(b - a)[:, :2].T) / WIDE_M)).astype(int)
  of = np.repeat(m, n)
  j = np.arange(len(of)) - np.repeat(np.cumsum(n) - n, n)
  a, step = a[of], (b - a)[of] / n[of][:, None]
  return np.concatenate([a + step * j[:, None], a + step * (j + 1)[:, None], (j == 0)[:, None], (j == n[of] - 1)[:, None]], axis=1), of


def pieces(ring: np.ndarray) -> np.ndarray:
  """The same of one outline of any shape."""
  parts = [(lo0, y0, 1.0, 0.0, hi0 - lo0, lo1, y1, 1.0, 0.0, hi1 - lo1, a, b) for y0, lo0, hi0, y1, lo1, hi1, a, b in split(ring)]
  return np.array(parts, float).reshape(-1, 12)


def nearest(places: np.ndarray, known: np.ndarray, gaps: np.ndarray) -> np.ndarray:
  """The gaps (k x 2) of those of the known places that are nearest to the m x 4 x 2 ones."""
  d = places[:, :, None] - known
  return gaps[np.argmin(d[..., 0] ** 2 + d[..., 1] ** 2, axis=2)]


def joined(rings: np.ndarray) -> np.ndarray:
  """m x 2: which of the m x 4 x 2 outlines ends where this one begins, and which begins where it ends (-1: none)."""
  a, b = (rings[:, 0] + rings[:, 3]) * 0.5, (rings[:, 1] + rings[:, 2]) * 0.5
  d = np.abs(b[:, None] - a).max(axis=2) + 9.0 * np.eye(len(rings))           # the end of each (rows) to the beginning of each (columns)
  near = d < 0.03
  return np.stack([np.where(near.any(axis=0), near.argmax(axis=0), -1), np.where(near.any(axis=1), near.argmax(axis=1), -1)], axis=1)


class Held:
  """Corners (m x 4) that belong to a line: by which station they are, and how far to the right of it. free: there is no road that any of
  them could belong to, and s and aside are their places in the world."""
  __slots__ = ("aside", "free", "gap", "line", "pace", "s")

  def __init__(self, s: np.ndarray, aside: np.ndarray, line: np.ndarray, free: bool = False) -> None:
    self.s, self.aside, self.line, self.free = s, aside, line, free         # RoadLine.uid; -1: the middle of our lane
    self.gap, self.pace = np.zeros((2, *s.shape, 2))       # what is left of the way over, along the road and to the right

  def more(self, other: Held, rows: np.ndarray) -> Held:
    out = Held(*(np.concatenate([getattr(self, name), getattr(other, name)[rows]]) for name in ("s", "aside", "line")), other.free)
    out.gap, out.pace = (np.concatenate([getattr(self, name), getattr(other, name)[rows]]) for name in ("gap", "pace"))
    return out

  def over(self, rows: np.ndarray, gap: np.ndarray, pace: np.ndarray) -> None:
    """These rows go over from so far off, and the others come with them."""
    self.gap[rows], self.pace[rows] = gap, pace
    fresh = np.setdiff1d(np.arange(len(self.s)), rows)
    if len(fresh):
      place, known = (np.stack([self.s[k], self.aside[k]], axis=2) for k in (fresh, rows))
      self.gap[fresh], self.pace[fresh] = (nearest(place, known.reshape(-1, 2), v[rows].reshape(-1, 2)) for v in (self.gap, self.pace))


def lying(corners: np.ndarray) -> Held:
  """Corners (m x 4 x 2, in the world) as long as there is no road."""
  return Held(corners[..., 0], corners[..., 1], np.full(len(corners), -1), True)


NO_CORNERS = Held(np.zeros((0, 4)), np.zeros((0, 4)), np.zeros(0, int))


class Paint:
  """All marks on the road, in arrays: one row for each mark, and one for each of their pieces."""

  def __init__(self) -> None:
    self.count = 0
    self.names: list = []
    self.uids: list[int] = []
    self.kinds: list[str] = []
    self.colors: list[str] = []
    self.rings: list[np.ndarray] = []                     # their corners, in the world
    self.middle = self.off = self.speed = np.zeros((0, 2))
    self.told = self.shown = self.left = np.zeros(0)       # left: of an arrow that our car drives over
    self.faint = np.ones(0)                               # how much is seen of such paint at most
    self.under = np.zeros(0, bool)
    self.of = self.still_of = np.zeros(0, int)
    self.piece = self.still_piece = np.zeros((0, 12))     # as bars() has them, in the world
    self.cuts: dict[int, tuple[np.ndarray, np.ndarray]] = {}       # the pieces of other shapes than bars, from their middle
    # Hatched ground is one piece of many bars that begins at a line: it goes where that one is drawn, and what else there is of a way
    # over each of the corners goes by itself, so that those which touch stay together
    self.pose = M.Pose()
    self.hatch = np.zeros(0, int)                         # which marks these are
    self.held = NO_CORNERS                                # what their corners are beside, as many rows as there are of hatch
    self.corners = np.zeros((0, 4, 2))                    # where these are now, in the world
    self.beside = np.zeros((0, 2), int)                   # and the marks that go on before and behind each mark, or -1

  def tell(self, marks, pose: M.Pose, road: Ground | None = None) -> None:
    row = {name: i for i, name in enumerate(self.names)}
    n = len(marks)
    middle = pose.world(np.array([(mark.cx, mark.cy) for mark in marks], float).reshape(-1, 2))
    same = np.array([row.get(mark.id, -1) for mark in marks], int).reshape(-1)
    same = np.array([k if k >= 0 and self.kinds[k] == mark.kind else -1 for k, mark in zip(same.tolist(), marks, strict=True)], int).reshape(-1)
    off, speed = np.zeros((n, 2)), np.zeros((n, 2))
    shown, left, under = np.zeros(n), np.ones(n), np.zeros(n, bool)
    hatch = np.array([i for i, mark in enumerate(marks) if mark.kind == "hatch" and len(mark.xy) == 4], int)
    before = {self.uids[k]: j for j, k in enumerate(self.hatch.tolist())}
    if len(self.names) and n:
      way = self.middle[same] + self.off[same] - middle
      same = np.where(np.hypot(way[:, 0], way[:, 1]) > M.GLIDE_MAX_M, -1, same)
      old = same >= 0
      was = same[old]
      off[old], speed[old], shown[old], left[old], under[old] = way[old], self.speed[was], self.shown[was], self.left[was], self.under[was]
      off[hatch] = speed[hatch] = 0.0
    else:
      same[:] = -1
    of, cut, rings = [], [], [None] * n
    flat = pose.world(np.concatenate([mark.xy for mark in marks])) if n else np.zeros((0, 2))
    at = 0
    for i, mark in enumerate(marks):
      rings[i] = flat[at:at + len(mark.xy)]
      at += len(mark.xy)
    corners, tied, beside, held = np.zeros((0, 4, 2)), NO_CORNERS, np.full((n, 2), -1), self.held
    if len(held.s) and held.free != (road is None):       # since the last message there is a road, or none any more: from where they are now
      held = lying(self.corners) if road is None else road.beside_it(self.corners)
    if len(hatch):
      corners = np.stack([rings[i] for i in hatch])
      ends = joined(corners)
      beside[hatch] = np.where(ends >= 0, hatch[ends], -1)
      tied = lying(corners) if road is None else road.hold(corners)
      rows = np.array([before.get(self.uids[same[i]], -1) if same[i] >= 0 else -1 for i in hatch.tolist()], int)
      kept = np.flatnonzero(rows >= 0)
      rows = rows[kept]
      if len(kept) and road is None:
        tied.over(kept, self.corners[rows] - corners[kept], held.pace[rows])
      elif len(kept):
        road.go_over(tied, kept, held, rows, self.corners[rows])
      corners = corners + tied.gap if road is None else road.beside_line(tied)
    is_hatch = set(hatch.tolist())
    four = [i for i, mark in enumerate(marks) if len(mark.xy) == 4 and i not in is_hatch]
    if four:
      piece, whose = bars(np.stack([marks[i].xy for i in four]))
      cut.append(_in_world(piece, pose))
      of.append(np.array(four)[whose])
    cuts, room = {}, M.MAX_CELLS
    for i, mark in enumerate(marks):
      if len(mark.xy) == 4:
        continue
      cut_up, shape = self.cuts.get(mark.id), rings[i] - middle[i]
      if cut_up is None or cut_up[0].shape != shape.shape or np.abs(cut_up[0] - shape).max() > 0.04:
        room -= M.cells(mark.xy)
        piece = _in_world(pieces(mark.xy), pose) if room >= 0 else np.zeros((0, 12))       # no paint takes more than that
        piece[:, :2] -= middle[i]
        piece[:, 5:7] -= middle[i]
        cut_up = shape, piece
      cuts[mark.id] = cut_up
      piece = cut_up[1].copy()
      piece[:, :2] += middle[i]
      piece[:, 5:7] += middle[i]
      cut.append(piece)
      of.append(np.full(len(piece), i))
    uids = []
    for k in same.tolist():
      if k < 0:
        self.count += 1
      uids.append(self.uids[k] if k >= 0 else self.count)
    told = np.array([mark.alpha for mark in marks], float).reshape(-1)
    kept = set(same.tolist())
    gone = np.array([k for k in range(len(self.names)) if k not in kept and self.shown[k] > 0.02], int)
    names, kinds, colors = [mark.id for mark in marks], [mark.kind for mark in marks], [mark.color for mark in marks]
    if len(gone):                         # what the message has no more goes where it is
      place = np.full(len(self.names), -1)
      place[gone] = n + np.arange(len(gone))
      mine = place[self.of] >= 0
      mine[len(self.still_of):] = False                   # hatched ground is cut up anew
      left_over = np.array([j for j, k in enumerate(self.hatch.tolist()) if place[k] >= 0], int)
      hatch = np.concatenate([hatch, place[self.hatch[left_over]]])
      corners = np.concatenate([corners, self.corners[left_over]])
      if len(left_over):
        tied = tied.more(held, left_over)
      beside = np.concatenate([beside, np.full((len(gone), 2), -1)])
      of.append(place[self.of[mine]])
      cut.append(self.piece[mine])
      names += [("gone", self.uids[k]) for k in gone]
      kinds += [self.kinds[k] for k in gone]
      colors += [self.colors[k] for k in gone]
      rings += [self.rings[k] for k in gone]
      uids += [self.uids[k] for k in gone]
      told = np.concatenate([told, np.zeros(len(gone))])
      middle, off, speed = (np.concatenate([a, b[gone]]) for a, b in ((middle, self.middle), (off, self.off), (speed, self.speed)))
      shown, left, under = (np.concatenate([a, b[gone]]) for a, b in ((shown, self.shown), (left, self.left), (under, self.under)))
    self.names, self.uids, self.kinds, self.colors, self.rings, self.cuts = names, uids, kinds, colors, rings, cuts
    self.faint = np.array([M.FAINT.get(kind, 1.0) for kind in kinds], float)
    self.middle, self.off, self.speed, self.told, self.shown, self.left, self.under = middle, off, speed, told, shown, left, under
    self.hatch, self.held, self.corners, self.beside, self.pose = hatch, tied, corners, beside, pose
    self.still_of, self.still_piece = (np.concatenate(of), np.concatenate(cut)) if of else (np.zeros(0, int), np.zeros((0, 12)))
    self._cut_hatch()

  def _cut_hatch(self) -> None:
    """The pieces of the hatched ground, with its corners where they are now, behind those of the other marks."""
    if not len(self.hatch):
      self.of, self.piece = self.still_of, self.still_piece
      return
    piece, whose = bars(self.pose.seen(self.corners.reshape(-1, 2)).reshape(-1, 4, 2))
    self.of = np.concatenate([self.still_of, self.hatch[whose]])
    self.piece = np.concatenate([self.still_piece, _in_world(piece, self.pose)])

  def step(self, dt: float, road: Ground | None = None) -> None:
    if self.names:
      self.shown = self.shown + (self.told - self.shown) * L2.ease(dt, ALPHA_S)
      self.off, self.speed = settle(self.off, self.speed, MARK_RATE, dt)
    held = self.held
    if len(held.s) and (held.gap.any() if held.free else road is not None):
      held.gap, held.pace = settle(held.gap, held.pace, MARK_RATE, dt)
      self.corners = np.stack([held.s, held.aside], axis=2) + held.gap if held.free else road.beside_line(held, self.corners)
      self._cut_hatch()


def _in_world(piece: np.ndarray, pose: M.Pose) -> np.ndarray:
  c, s = math.cos(pose.heading), math.sin(pose.heading)
  turned = np.array([[c, -s], [s, c]])
  out = piece.copy()
  for at in (0, 5):
    out[:, at:at + 2] = pose.world(piece[:, at:at + 2])
    out[:, at + 2:at + 4] = piece[:, at + 2:at + 4] @ turned
  return out


@dataclass(slots=True)
class Posts:
  """The posts beside the lanes, one row each."""
  ids: list[int]
  world: np.ndarray      # n x 2
  height: np.ndarray
  striped: np.ndarray
  told: np.ndarray
  shown: np.ndarray
  off: np.ndarray
  speed: np.ndarray


# --- the way that we are going to drive ------------------------------------------------------------------------------
class Route:
  """From our front bumper on, by the way along it."""
  REACH_M = 100.0
  S = np.linspace(0.0, 1.0, 44) ** 1.6 * REACH_M
  RATE = 7.0 + (2.4 - 7.0) * clip(S / 45.0, 0.0, 1.0)

  def __init__(self) -> None:
    self.told: np.ndarray | None = None        # n x 2 in the world, straight on after its end
    self.length = 0.0                          # as far as it was told, from our bumper
    self.along = np.zeros(0)
    self.off = self.speed = np.zeros((len(self.S), 2))
    self.points = np.stack([self.S + BUMPER_M, np.zeros(len(self.S))], axis=1)
    self.t = -math.inf
    self.held: tuple | None = None

  def _now(self, now: M.Pose) -> np.ndarray:
    """Where the told one is, at S from our bumper on."""
    if self.held is None or self.held[0] is not self.told or self.held[1] is not now:
      self.held = self.told, now, self._from_bumper(now)
    return self.held[2]

  def _from_bumper(self, now: M.Pose) -> np.ndarray:
    p = now.seen(self.told)
    # where it passes our bumper
    d = np.diff(p, axis=0)
    size = np.maximum(self.along[1:] - self.along[:-1], 1e-6)
    away = np.array([BUMPER_M, 0.0]) - p[:-1]
    k = clip((away * d).sum(axis=1) / size ** 2, 0.0, 1.0)
    i = int(np.argmin(((away - d * k[:, None]) ** 2).sum(axis=1)[:max(4, len(d) // 2)]))
    s = float(self.along[i] + k[i] * size[i])
    self.length = max(0.0, self.end - s)
    out = np.stack([np.interp(self.S + s, self.along, p[:, 0]), np.interp(self.S + s, self.along, p[:, 1])], axis=1)
    for _ in range(3):                         # no corner where it was told to end
      out[1:-1] = (out[:-2] + 2.0 * out[1:-1] + out[2:]) * 0.25
    # it begins right at our bumper
    fade = 1.0 - clip(self.S / 14.0, 0.0, 1.0)
    return out + (np.array([BUMPER_M, 0.0]) - out[0]) * (fade * fade * (3.0 - 2.0 * fade))[:, None]

  def tell(self, t: float, path: np.ndarray, motion: Motion, ahead: float) -> None:
    """ahead: which way (to the right) the road runs there, for a car that stands and says nothing of where it will go."""
    path = steady(path)
    p = path[np.concatenate([[True], np.diff(np.maximum.accumulate(path[:, 0])) > 0.02])] if len(path) > 1 else path
    step = np.hypot(*np.diff(p, axis=0).T) if len(p) > 1 else np.zeros(0)
    length = float(step.sum())
    # its last quarter, and not less than 5 m of it: where it means to stop, that quarter is one of centimetres
    back = p[max(0, min(len(p) - 1 - max(1, len(p) // 4), int(np.count_nonzero(np.cumsum(step[::-1])[::-1] > 5.0)) - 1))] if len(p) else np.zeros(2)
    way = p[-1] - back
    turn = math.atan2(way[1], way[0]) if length > 1.0 else 0.0
    k = min(1.0, max(0.0, (length - 3.0) / 9.0))
    turn = ahead + (turn - ahead) * k
    last = p[-1] + np.array([math.cos(turn), math.sin(turn)]) * (self.REACH_M + 60.0)
    p = np.concatenate([[p[0] - (12.0, 0.0)], p, [last]])
    before = self._now(motion.pose) if self.told is not None else None
    self.told, self.t = motion.at(t).world(p), t
    self.along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    self.end = float(self.along[-2])
    if before is not None:
      self.off = self.off + before - self._now(motion.pose)

  def known(self, t: float) -> bool:
    """Whether the model told of it lately. If not, where it was is no way that we are going to drive."""
    return self.told is not None and t - self.t < MODEL_STALE_S

  def step(self, motion: Motion, dt: float) -> None:
    if self.told is None:
      return
    self.off, self.speed = settle(self.off, self.speed, self.RATE[:, None], dt)
    self.points = self._now(motion.pose) + self.off

  def at(self, s) -> np.ndarray:
    return np.stack([np.interp(s, self.S, self.points[:, 0]), np.interp(s, self.S, self.points[:, 1])], axis=-1)

  def beside(self, x):
    """Its lateral that far ahead of the camera, as far as it goes ahead."""
    return np.interp(x, np.maximum.accumulate(self.points[:, 0]), self.points[:, 1])


# --- into the next lane ----------------------------------------------------------------------------------------------
class Changing:
  """While we change lanes the model is not sure of the lines, and has them more where they are for a car in the middle of a lane: they
  come along beside us, and are those of the next lane all at once. The road lies where it is meanwhile, and we drive over it."""

  def __init__(self) -> None:
    self.left = 0.0                          # s: we may still be changing lanes
    self.other = 0.0                         # s for which the model is sure that the lanes are elsewhere
    self.way = 0                             # to which side: -1 left, 1 right, 0 not known
    self.crossed = False
    self.width = 0.0                         # of a lane, as it was told last meanwhile
    self.unseen = 0.0                        # s for which the model has not seen the lines

  def on(self, step: float, changes: int, signal: int, speed: float, here: float, lean: float, width: float) -> bool:
    """here: m to the right that the middle of our lane is; lean: which way it runs there."""
    if not 0.0 < step < 0.5:
      unseen = self.unseen
      self.__init__()
      self.unseen, step = unseen, 0.0
    most = max(CHANGE_LEAN[0], min(CHANGE_LEAN[1], CHANGE_LEAN[2] / max(speed, 1.0))) if changes else CHANGE_LEAN[0]
    if abs(lean) > most or speed < CHANGE_MPS:
      self.left = 0.0
    else:
      self.left = CHANGE_S if changes or signal or abs(here) > CHANGE_FROM * width else max(0.0, self.left - step)
    self.way = changes or (signal if lean * signal < -0.004 else 0)
    if self.left <= 0.0:
      self.crossed, self.width = False, 0.0
    return self.left > 0.0

  def quiet(self, model: ModelTold, middle, here: float, speed: float, width: float) -> bool:
    """Only the signal is on, for now or for long: the model sees the lines of our lane, and we stay in the middle of it.
    middle: how far to the right the model has that at the car, and 1.5 m ahead; here: and we."""
    return not model.changes and min(model.probs[1:3]) > 0.5 and abs(middle[0]) < CHANGE_QUIET[0] * width and \
      abs(middle[1] - middle[0]) / 1.5 * speed < CHANGE_QUIET[1] and abs(here - middle[0]) < CHANGE_QUIET[2] * width

  def line(self, step: float, by: float, width: float) -> float:
    """by: m to the right that the model has the line that we go to of where it lies. Until we are over it that is right, however unsure it is."""
    return by * (1.0 - math.exp(-3.0 * step)) if self.way and not self.crossed and -0.5 * width < by * self.way < 0.0 else 0.0

  def over(self, there: float, width: float) -> int:
    """How many lanes to the left we are now of where we were. there: of the middle, a little ahead."""
    if abs(there) <= OVER[0 if self.way else 1] * width:
      return 0
    self.crossed = True
    return round(there / width)

  def share(self, step: float, by: float, prob: float, width: float) -> float:
    """How much of the way over to where the model has the nearest lane is gone. The road goes to the other side beside us: what goes along
    with us is most likely no line."""
    far, sure = abs(by) / width, clip((prob - 0.2) / 0.4, 0.0, 1.0)
    self.other = self.other + step if far > 0.2 and sure > 0.7 else 0.0
    return (1.0 - math.exp(-2.1 * step)) * sure * (1.0 if self.other > 1.2 else clip(1.5 - 4.0 * far, 0.0, 1.0)) * (0.25 if by * self.way > 0.0 else 1.0)


# --- all of it, frame by frame ---------------------------------------------------------------------------------------
class Ground:
  def __init__(self, rule: M.SignalRule | None = None) -> None:
    self.uid = 0
    self.rule = rule or M.SignalRule()       # of the traffic light: it goes on when all else begins anew
    self._forget()

  def _forget(self) -> None:
    self.lane = 0, 0                         # which one ours is, 1 the leftmost, and how many there are; 0: not known
    self.lit = LaneLight()
    self.signal = Light(self.rule)
    self.route = Route()
    self.message: M.RoadMarksInput | None = None
    self.heard: M.RoadMarksInput | None = None
    self.scale = None                        # of the marks' metres along the road
    self.marks_at = -math.inf                # when the marks last told of the road
    self.model_t = self.route_t = -math.inf
    self.amount = 0.0                        # how much of the marks' things is seen
    self.known = 0.0                         # and of the road
    self.lines: list[RoadLine] = []
    self.width = 3.3
    self.first = 0                           # which station the first one is
    self.point = self.way = self.way_speed = np.zeros((0, 2))       # the stations on the curve told last, in the world, and their way over
    self.want = self.off = self.speed = np.zeros((2, 0))       # how far to the right the two kerbs and then the lines are told to be, and theirs
    self.leaving = False                     # another road is told: this one goes first
    self.changing = Changing()
    self.changes = False                     # the model goes into the next lane
    self.clear = np.zeros(0)                 # how much is seen of the road at each station
    self.sweeps = False
    self.sight = self.sight_told = np.zeros((2, 0))
    self.kerb = [0.0, 0.0]
    self.kerb_told = [False, False]
    self.base = (np.zeros((0, 2)), np.zeros(0))
    self.shifted = 0                         # as many lanes to the left as we are now of where we were at first
    self.paint = Paint()
    self.posts: Posts | None = None
    self.roads: dict[int, Side] = {}
    self.going: set[int] = set()
    self.joined = 0.0
    self.gaps: list[Span] = []
    self.ends: list[Span] = []
    self.now = M.Pose()
    self.at = 0.0                            # the station beside the camera
    self.q = np.zeros((0, 2))                # the stations from where the car is now
    self.n = np.zeros((0, 2))

  # --- a frame ---
  def update(self, state, motion: Motion, told, dt: float, now: float) -> None:
    if dt <= 0.0:
      self._forget()
    self.motion, self.now = motion, motion.pose
    message = getattr(state, "road_marks", None)
    if message is not None:
      if self.heard is not None and -M.RESET_S <= message.eof - self.heard.eof <= 0.0:
        message = self.heard
      self.heard = message
    fresh = message is not None and now - message.received <= M.STALE_S and now - message.at <= M.PICTURE_MAX_S and \
      -AHEAD_S < motion.t - message.eof < KEEP_S
    if fresh and (self.message is None or message.eof != self.message.eof):
      self._take(message, told)
    self.amount = L2.approach(self.amount, 1.0 if fresh else 0.0, dt, FADE_S)
    if not fresh and self.amount <= 0.0 and self.message is not None:
      self._forget_marks()
    model = told.model if told.model is not None and -AHEAD_S < motion.t - told.model.t < MODEL_STALE_S else None
    self.changes = model is not None and bool(model.changes)
    if model is not None and model.t > self.model_t and now - self.marks_at > MARKS_HOLD_S:
      road = self._as_it_lies(model, state) or self._model_road(model, state)
      if road is not None:
        self._lay(road)
        self.model_t = model.t
    known = len(self.point) > 0 and not self.leaving and (now - self.marks_at <= MARKS_HOLD_S or motion.t - self.model_t < MODEL_STALE_S)
    self.known = L2.approach(self.known, float(known), dt, FADE_S)
    self._drive(dt)
    if model is not None and model.t > self.route.t:
      self.route.tell(model.t, model.path, motion, self._heading(20.0))
    self.route.step(motion, dt)
    self.paint.step(dt, self)
    self._run_over(dt)
    if self.posts is not None:
      self.posts.shown = self.posts.shown + (self.posts.told - self.posts.shown) * L2.ease(dt, ALPHA_S)
      self.posts.off, self.posts.speed = settle(self.posts.off, self.posts.speed, MARK_RATE, dt)
    for name, side in list(self.roads.items()):
      side.shown += ((0.0 if name in self.going else side.told.alpha) - side.shown) * L2.ease(dt, ALPHA_S)
      side.off, side.speed = settle(side.off, side.speed, SIDE_RATE, dt)
      if name in self.going and side.shown < 0.01:
        del self.roads[name]
    for spans in (self.gaps, self.ends):
      for span in spans:
        span.opened = L2.approach(span.opened, float(span.told is not None), dt, FADE_S)
        a, b = span.told or (span.a.told, span.b.told)
        before = span.a.value, span.b.value
        rate = SPAN_RATE[b - a > M.FOR_GOOD_M * 0.5]
        after = span.a.to(a, rate, dt), span.b.to(b, rate, dt)
        if dt > 0.0:
          span.fast += (max(abs(p - q) for p, q in zip(before, after, strict=True)) / dt - span.fast) * L2.ease(dt, 0.1)
      spans[:] = [span for span in spans if span.told is not None or span.opened > 0.0]
    heard = self.message
    self.joined = L2.approach(self.joined, float(fresh and heard.center is None and heard.end is not None), dt, FADE_S)
    self.lane = (heard.lane_index, heard.lane_count) if fresh else (0, 0)
    self.lit.update(getattr(state, "navi_lanes", None), *self.lane, self.shifted, dt)

  def _drive(self, dt: float) -> None:
    """The stations go by, new ones come far ahead, and what is not where it was told to be gets there."""
    if not len(self.point):
      return
    ahead = (self.first + np.arange(len(self.point))) * STEP_M - self.at
    rate = np.interp(ahead, RATE_AT_M, RATE)
    self.way, self.way_speed = _unhurried(self.way, *settle(self.way, self.way_speed, rate[:, None], dt), dt)
    self._sweep(ahead, dt)
    held = self.off[:2].copy()
    core = np.abs(held) * AFAR_M / np.maximum(ahead, AFAR_M) > JUMP_M
    away = core
    self.off, self.speed = (v[..., 0] for v in _unhurried(self.off[..., None], *(v[..., None] for v in settle(self.off, self.speed, rate, dt)), dt))
    if core.any():                       # it goes there and beside there; then it is put where it is, but for the outermost ones
      core, away = (np.stack([np.convolve(row, np.ones(n), "same") > 0.0 for row in core]) for n in (3, 7))
      gone = np.stack([np.convolve(row, np.ones(7), "same") == 0.0 for row in away & (self.sight >= 0.03)])
      self.off[:2] = np.where(core, np.where(gone, 0.0, held), self.off[:2])
      self.speed[:2] = np.where(core, 0.0, self.speed[:2])
    step = dt / FADE_S
    self.sight = self.sight + clip(np.where(away, 0.0, self.sight_told) - self.sight, np.where(away, -step, -dt / UNSURE_S), step)
    self.kerb = [L2.approach(v, float(told), dt, FADE_S) for v, told in zip(self.kerb, self.kerb_told, strict=True)]
    self.lines = [line for line in self.lines if line.step(dt)]
    self._look()
    more = int((self.at - BACK_M) / STEP_M) - self.first
    if more > 0 or more < -1:
      self._grow(more)
      self._look()

  def _sweep(self, ahead: np.ndarray, dt: float) -> None:
    """The far part of a road that turns out to run elsewhere goes, and comes again where it is."""
    size, step, to = np.hypot(self.way[:, 0], self.way[:, 1]), dt / FADE_S, np.ones(len(ahead))
    looks = size * AFAR_M / np.maximum(ahead, AFAR_M)
    self.sweeps = self.sweeps or bool(((looks > SWEEP_M) & (ahead > AFAR_M)).any())
    far = np.flatnonzero((looks > BESIDE_M) & (ahead > AFAR_M)) if self.sweeps else ()
    if len(far):
      i = np.arange(len(ahead)) - far[0]
      to = clip(-(i + 1) / 3.0, 0.0, 1.0)
      if self.clear[max(0, far[0] - 1):].max() < 0.03:
        edge = max(0, far[0] - 1)                # from what is still seen it leads over to there, without a corner
        left = clip(1.0 - (i + 1) / max(4.0, size[edge] / EASY_M), 0.0, 1.0)[:, None]
        d = np.gradient(self.point, axis=0)
        n = np.stack([-d[:, 1], d[:, 0]], axis=1) / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)[:, None]
        self.way = np.where(i[:, None] >= 0, float(self.way[edge] @ n[edge]) * left * n, self.way)
        self.way_speed = np.where(i[:, None] >= 0, float(self.way_speed[edge] @ n[edge]) * left * n, self.way_speed)
        self.sweeps = False
    else:
      self.sweeps = False
    self.clear = self.clear + clip(to - self.clear, -step, step)

  def _look(self) -> None:
    """Where the stations are now, and which one is beside us."""
    self.q = q = self.now.seen(self.point + self.way)
    d = np.empty_like(q)
    d[1:-1], d[0], d[-1] = q[2:] - q[:-2], q[1] - q[0], q[-1] - q[-2]
    size = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)
    self.n = np.stack([-d[:, 1], d[:, 0]], axis=1) / size[:, None]
    i = int(np.argmin((q * q).sum(axis=1)))
    lo = max(0, i - 2)
    near = q[lo:i + 3, 0]
    self.at = (self.first + lo + float(np.interp(0.0, np.maximum.accumulate(near) + np.arange(len(near)) * 1e-9, np.arange(len(near))))) * STEP_M

  def _grow(self, more: int) -> None:
    """So many stations more ahead of us, and as many less behind; or the other way round where we drive back."""
    n = len(self.point)
    more = max(2 - n, min(n - 2, more))
    base, along = self.base
    keep = clip(np.arange(n) + more, 0, n - 1)
    s = (self.first + more + np.arange(n)) * STEP_M
    new = np.arange(n) + more != keep
    self.point = np.where(new[:, None], np.stack([np.interp(s, along, base[:, 0]), np.interp(s, along, base[:, 1])], axis=1), self.point[keep])
    self.way, self.way_speed, self.clear = self.way[keep], self.way_speed[keep], self.clear[keep]
    self.off, self.speed, self.want, self.sight, self.sight_told = (v[:, keep] for v in (self.off, self.speed, self.want, self.sight, self.sight_told))
    self.first += more

  def _heading(self, ahead: float) -> float:
    if not len(self.q) or self.known <= 0.0:
      return 0.0
    i = min(len(self.n) - 1, max(0, round((self.at + ahead) / STEP_M) - self.first))
    return math.atan2(-self.n[i, 0], self.n[i, 1])

  # --- a message ---
  def _forget_marks(self) -> None:
    """What only the marks' messages tell of; nothing of it is seen any more."""
    self.message = None
    self.paint, self.posts, self.roads, self.going = Paint(), None, {}, set()
    self.gaps, self.ends, self.joined = [], [], 0.0

  def _take(self, message: M.RoadMarksInput, told) -> None:
    before = self.message
    speed = self.motion.speeds.at(message.eof)
    if speed > SCALE_MPS and message.speed > SCALE_MPS * 0.7:
      ratio = min(1.2, max(0.85, speed / message.speed))
      if self.scale is None:
        self.scale = ratio
      elif before is not None:
        self.scale += (ratio - self.scale) * L2.ease(min(1.0, max(0.0, message.eof - before.eof)), SCALE_S)
    self.message = message = stretched(message, self.scale or 1.0)
    pose = self.motion.at(message.eof)
    if message.center is not None:
      self.marks_at = self.motion.last
      own = self._own_lines(message, told.model)
      lines = [(line, (line.place - 0.5) * message.lane_width) for line in (*message.lines, *own)]
      self._lay(RoadTold(message.eof, message.center, lines, message.kerbs, message.lane_width))
    self.paint.tell(message.marks, pose, None if message.center is None or self.leaving else self)
    self._posts(message, pose)
    for side in message.sides:
      if side.id in self.roads:
        self.roads[side.id].tell(side, pose)
      else:
        self.roads[side.id] = Side(side, pose)
    self.going = self.roads.keys() - {side.id for side in message.sides}
    self.gaps = self._open(message, pose, self.gaps, message.open)
    self.ends = self._open(message, pose, self.ends, () if message.end is None or message.center is None else ((message.end, M.FOR_GOOD_M),))

  def _own_lines(self, message: M.RoadMarksInput, model: ModelTold | None) -> list[M.LineTold]:
    """The lines beside us that the message does not have, because the picture did not show them, where the model is sure of one."""
    told = {line.place for line in message.lines}
    for line in message.lines:                 # one that is told may run there before it bends to its place
      aside = line.aside(OWN_AT_M) if line.shaped else None
      if aside is not None:
        told.add(round(line.place + aside / message.lane_width))
    if told >= {0, 1} or model is None or not model.lanes:
      return []
    out = []
    frame, pose = self.motion.at(model.t), self.motion.at(message.eof)
    for place in {0, 1} - told:
      sure = _share(model.probs[1 + place], *PROB)
      if sure <= 0.0:
        continue
      line = pose.seen(frame.world(model.lanes[1 + place]))
      want = float(np.interp(OWN_AT_M, message.center[:, 0], message.center[:, 1])) + (place - 0.5) * message.lane_width
      if abs(float(np.interp(OWN_AT_M, np.maximum.accumulate(line[:, 0]), line[:, 1])) - want) < 1.0:
        out.append(M.LineTold(place, "solid" if place == 0 else "dashed", "white", sure, False))
    return out

  def _model_lane(self, model: ModelTold) -> tuple | None:
    """The model's own lines: how far ahead (x), each one's lateral there, and of our lane the middle, None when it sees neither side of it,
    and the width."""
    if not model.lanes:
      return None
    x = max((line[:, 0] for line in model.lanes), key=lambda x: float(x[-1]))
    x = x[(x <= 130.0) & np.concatenate([[True], x[1:] > np.maximum.accumulate(x)[:-1] + LEAST_STEP_M])]
    if len(x) < 2:
      return None
    ys = [_at(line, x) for line in model.lanes]
    left, right = (_share(model.probs[i], *PROB) for i in (1, 2))
    near = (x > 3.0) & (x < 25.0)
    width = float(np.median((ys[2] - ys[1])[near])) if near.any() else 0.0
    if left > 0.0 and right > 0.0 and LANE_M[0] <= width <= LANE_M[1]:
      return x, ys, (ys[1] + ys[2]) * 0.5, width
    width = min(LANE_M[1], max(LANE_M[0], self.width))
    if max(left, right) > 0.0:
      return x, ys, ys[1] + width * 0.5 if left >= right else ys[2] - width * 0.5, width
    return x, ys, None, width

  def _as_it_lies(self, model: ModelTold, state) -> RoadTold | None:
    """The road that is there already, while we may be changing lanes."""
    lane = self._model_lane(model)
    if lane is None or not len(self.point) or self.known <= 0.0 or self.leaving or not any(line.told is not None for line in self.lines):
      self.changing = Changing()
      return None
    q = self.motion.at(model.t).seen(self.point)          # as it was told: what is drawn may still be on the way there
    ahead = np.maximum.accumulate(q[:, 0])
    own = np.concatenate([[True], np.diff(ahead) > LEAST_STEP_M]) & (ahead > -BACK_M)
    if own.sum() < 8 or ahead[-1] < 25.0:                 # it is behind us, or beside
      self.changing = Changing()
      return None
    here, there, near = (float(v) for v in np.interp((0.0, min(4.0, 0.3 * self.motion.speed), 8.0), ahead, q[:, 1]))
    lean = float(np.diff(np.interp((-STEP_M, STEP_M), ahead, q[:, 1]))[0]) / (2.0 * STEP_M)
    left, right = L2.turn_signals(state)
    change, step, width = self.changing, model.t - self.model_t, self.width
    change.unseen = 0.0 if lane[2] is not None else change.unseen + max(0.0, step)
    if not change.on(step, model.changes, int(right) - int(left), self.motion.speed, here, lean, width):
      return None
    x, ys, middle, seen = lane
    if change.unseen > CHANGE_BLIND_S or (middle is not None and change.quiet(model, np.interp((0.0, 1.5), x, middle), here, self.motion.speed, width)):
      return None
    line = change.line(step, float(np.interp(8.0, x, ys[2 if change.way > 0 else 1])) - near - change.way * width * 0.5, width)
    n = change.over(there + line, width)
    near += line - n * width
    by = 0.0
    if middle is not None:
      by = float(np.interp(8.0, x, middle)) - near
      by -= round(by / width) * width
      by *= change.share(step, by, max(model.probs[1:3]), width)
    by += line
    at = min(len(q) - 1, max(0, round((self.at + OWN_AT_M) / STEP_M) - self.first))
    told = change.width or width             # with the signal on we may drive on for long, and the lane may get another width
    change.width = width = told + ((seen - told) * (1.0 - math.exp(-step)) if min(model.probs[1:3]) > 0.5 and 0.0 < step < 0.5 else 0.0)
    beside = self.want[:, at] * width / told + n * width
    lines = [(replace(line.told, place=line.place + n), float(beside[line.row])) for line in self.lines if line.told is not None]
    for place in (0, 1):                     # one that nobody saw until now, where it belongs, or not as well as now
      off, seen = (place - 0.5) * width, _share(model.probs[1 + place], *PROB)
      if not (seen > 0.0 and abs(float(np.interp(8.0, x, ys[1 + place])) - near - off) < CHANGE_NEW * width):
        continue
      had = next((k for k, (_told, o) in enumerate(lines) if abs(o - off) < SAME_LINE * width), None)
      if had is None:
        lines.append((M.LineTold(place, self._styles(state)[1 + place], "white", seen, False), off))
      elif seen > lines[had][0].alpha:
        lines[had] = (replace(lines[had][0], alpha=seen), lines[had][1])
    if change.crossed:                       # the lane that we just went into has two lines, seen or not
      lines += [(M.LineTold(place, "dashed", "white", 1.0, False), (place - 0.5) * width) for place in (0, 1)
                if not any(abs(off - (place - 0.5) * width) < SAME_LINE * width for _told, off in lines)]
    # it bends as the model has it, and which way it runs beside us is known better from what it did
    beyond = x[x > ahead[-1] + STEP_M]
    at = np.concatenate([ahead[own], beyond])
    lateral = np.interp(at, ahead[own], q[own, 1])
    theirs = _at(np.stack([x, (ys[1] + ys[2]) * 0.5], axis=1), at)
    a, b = BENDS_AT_M
    (la, lb), (sa, sb) = np.interp(BENDS_AT_M, at, lateral), np.interp(BENDS_AT_M, at, theirs)
    bent = la + (at - a) * ((lb - la) - (sb - sa)) / (b - a) + theirs - sa
    ease = np.where(at > ahead[-1], 1.0, (1.0 - math.exp(-3.0 * max(0.0, min(step, 0.5)))) * clip((at - b) / 10.0, 0.0, 1.0))
    lateral = lateral + (bent - lateral) * ease - n * width + by
    kerbs = [np.stack([np.maximum((1.0 if i else -1.0) * (self.want[i] + n * width), 0.0), self.sight_told[i]], axis=1)[own] if self.kerb_told[i] else None
             for i in (0, 1)]
    kerbs = [self._clearer(None if kerb is None else np.concatenate([kerb, np.repeat(kerb[-1:], len(beyond), axis=0)]),
                           self._model_kerb(model, i, at, lateral)[1]) for i, kerb in enumerate(kerbs)]
    return RoadTold(model.t, np.stack([at, lateral], axis=1), lines, (kerbs[0], kerbs[1]), width, False)

  @staticmethod
  def _model_kerb(model: ModelTold, i: int, x: np.ndarray, middle: np.ndarray) -> tuple:
    """How far from the middle the model has the road's edge on that side, a little ahead, and the kerb there, None when it is not sure."""
    if not model.edges:
      return math.inf, None
    edge, seen = model.edges[i], _share(model.sure[i], *EDGE_SURE)
    off = (np.interp(x, edge[:, 0], edge[:, 1]) - middle) / np.hypot(1.0, _slope(middle, x)) * (1.0 if i else -1.0)
    at = float(np.interp(OWN_AT_M, x, off)) if seen > 0.3 else math.inf
    return at, np.stack([np.maximum(off, 0.0), np.full(len(x), seen)], axis=1) if seen > 0.0 and off.min() > -1.0 else None

  @staticmethod
  def _clearer(had: np.ndarray | None, seen: np.ndarray | None) -> np.ndarray | None:
    """The kerb that lies there, as clear as the model has it now; where it was hardly seen before, it is where the model has it."""
    if had is None or seen is None:
      return seen if had is None else had
    return np.stack([np.where((had[:, 1] < 0.5) & (seen[:, 1] > had[:, 1]), seen[:, 0], had[:, 0]), np.maximum(had[:, 1], seen[:, 1])], axis=1)

  @staticmethod
  def _styles(state) -> tuple:
    looks = L2.lane_keys(state.lanes)
    return "solid", looks.get("L1", (None, "solid"))[1], looks.get("R1", (None, "dashed"))[1], "dashed"

  def _model_road(self, model: ModelTold, state) -> RoadTold | None:
    """The model's own lines and edges beside the middle of our lane, or of the way that it drives when it sees none. What the two
    beside us look like the car's own camera tells."""
    lane = self._model_lane(model)
    if lane is None:
      return None
    x, ys, middle, width = lane
    if middle is None:
      far = max(1.0, float(model.path[-1, 0]))
      if far < 20.0:
        return None
      middle = np.interp(x, model.path[:, 0], model.path[:, 1])
      back = model.path[max(0, len(model.path) - 6)]
      slope = float(model.path[-1, 1] - back[1]) / max(1.0, float(model.path[-1, 0] - back[0]))
      middle = middle + np.maximum(0.0, x - far) * slope
    lean = 1.0 / np.hypot(1.0, _slope(middle, x))
    edges, kerbs = zip(*(self._model_kerb(model, i, x, middle) for i in (0, 1)), strict=True)
    lines, styles = [], self._styles(state)
    for i, prob in enumerate(model.probs):
      seen = _share(prob, *(PROB if i in (1, 2) else PROB_FAR))
      off = (ys[i] - middle) * lean
      at = float(np.interp(OWN_AT_M, x, off))
      if seen <= 0.0 or at > edges[1] + 0.3 or (i in (0, 3) and (abs(at) < 1.2 * width or at < -edges[0] - 0.3)):
        continue
      lines.append((M.LineTold(i - 1, styles[i], "white", seen, False), off))
    return RoadTold(model.t, np.stack([x, middle], axis=1), lines, (kerbs[0], kerbs[1]), width, False)

  def _lay(self, road: RoadTold) -> None:
    pose = self.motion.at(road.t)
    x, y = road.curve.T
    slope = clip(_slope(y, x), -4.0, 4.0)
    x, y = np.concatenate([[x[0] - 80.0], x, [x[-1] + 200.0]]), np.concatenate([[y[0] - 80.0 * slope[0]], y, [y[-1] + 200.0 * slope[-1]]])
    fine = np.concatenate([x[:1], np.arange(x[1], x[-2], 1.0), x[-2:]])
    fine = fine[np.concatenate([[True], np.diff(fine) > 1e-3])]
    curve = np.stack([fine, M._curve(x, y, fine)], axis=1)
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(curve, axis=0).T))])
    fresh = not len(self.point) or self.known <= 0.0
    q, lanes = None, 0
    if not fresh:
      q = pose.seen(self.point + self.way)
      ahead = pose.seen(self.now.world(np.array([[OWN_AT_M, 0.0]])))[0, 0]
      near = np.flatnonzero((q[:, 0] > ahead - 9.0) & (q[:, 0] < ahead + 4.0))
      if len(near) < 2:
        fresh = True
      else:
        feet, off = _feet(q[near], curve[:NEAR_ROWS], along[:NEAR_ROWS])
        lanes = _lanes(float(off[-2:].mean()) / road.width)
        if lanes:                       # we are in another lane, whose middle it is
          d = np.gradient(q, axis=0)
          q = q - np.stack([-d[:, 1], d[:, 0]], axis=1) / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)[:, None] * (lanes * road.width)
          feet, off = _feet(q[near], curve[:NEAR_ROWS], along[:NEAR_ROWS])
        start = float(np.mean(feet - near * STEP_M))
        s = start + np.arange(len(q)) * STEP_M
        at = np.stack([np.interp(s, along, curve[:, 0]), np.interp(s, along, curve[:, 1])], axis=1)
        part = (q[:, 0] > 5.0) & (q[:, 0] < ELSEWHERE_AT_M)
        if part.any() and float(np.hypot(*(q - at)[part].T).max()) > ELSEWHERE_M:       # another road: this one goes first
          self.leaving = True
          return
        if lanes:
          self.shifted += lanes
          for line in self.lines:
            line.place += lanes
    if fresh:
      s = float(np.interp(-BACK_M, curve[:, 0], along)) + np.arange(COUNT) * STEP_M
      at = np.stack([np.interp(s, along, curve[:, 0]), np.interp(s, along, curve[:, 1])], axis=1)
      self.lines, self.first, self.width = [], 0, road.width
      self.way, self.way_speed, self.clear = np.zeros((COUNT, 2)), np.zeros((COUNT, 2)), np.ones(COUNT)
      self.off = self.speed = self.want = np.zeros((2, COUNT))
      self.sight = self.sight_told = np.zeros((2, COUNT))
      self.kerb = [0.0, 0.0]
    self.leaving = False
    self.point = pose.world(at)
    if not fresh:
      self.way = pose.world(q) - self.point
    self.base = pose.world(curve), along + (self.first * STEP_M - s[0])
    drawn = self.want + self.off + lanes * road.width
    self._look()
    # how far along the message's own way its points are, for the stations
    self._pair(road, np.interp(s, along, curve[:, 0]), drawn, fresh)

  def _pair(self, road: RoadTold, x: np.ndarray, drawn: np.ndarray, fresh: bool) -> None:
    """The kerbs and lines beside the stations, which are x ahead in the message: each that it tells of with the one that it is."""
    n = len(x)
    own = road.curve[:, 0]
    nothing = np.zeros(n)
    want, way, speed = [nothing, nothing], [nothing, nothing], [nothing, nothing]
    self.sight_told = np.zeros((2, n))
    for i, kerb in enumerate(road.kerbs):
      if kerb is None:
        if self.kerb[i] > 0.0:
          want[i], self.sight_told[i] = drawn[i], self.sight[i]
        self.kerb_told[i] = False
        continue
      want[i] = (1.0 if i else -1.0) * np.interp(x, own, kerb[:, 0])
      self.sight_told[i] = _along(np.interp(x, own, kerb[:, 1]))
      if self.kerb[i] > 0.0:
        way[i], speed[i] = drawn[i] - want[i], self.speed[i]
      else:
        self.sight[i] = self.sight_told[i]
      self.kerb_told[i] = True
    at = min(n - 1, max(0, round((self.at + OWN_AT_M) / STEP_M) - self.first))
    sides = [np.full(n, side) if isinstance(side, float) else np.interp(x, own, side) for _line, side in road.lines]
    pairs = sorted((abs(drawn[line.row, at] - side[at]), i, k) for i, line in enumerate(self.lines) for k, side in enumerate(sides)
                   if road.sure or line.course is None or road.lines[k][0].shaped)       # (the model has no line's place, but where it runs)
    along = (self.first + np.arange(n)) * STEP_M

    def stations(ahead: np.ndarray) -> np.ndarray:
      return np.interp(ahead, x, along) + np.minimum(0.0, ahead - x[0]) + np.maximum(0.0, ahead - x[-1])
    whose: dict[int, RoadLine] = {}
    taken = set()
    for away, i, k in pairs:
      if away < SAME_LINE * road.width and i not in taken and k not in whose:
        whose[k] = self.lines[i]
        taken.add(i)
    lines = []
    for k, ((told, _side), side) in enumerate(zip(road.lines, sides, strict=True)):
      line, row = whose.get(k), len(way)
      course = M.Course(told, stations) if road.sure and told.shaped else None
      want.append(side)
      if line is None:
        self.uid += 1
        line = RoadLine(told, self.uid, row, 0.0, course)
        way.append(nothing)
        speed.append(nothing)
      else:
        way.append(drawn[line.row] - side)
        speed.append(self.speed[line.row])
        if not road.sure and self.motion.last - self.marks_at < LOOKS_S:       # what it looks like is still known better than from there
          told = replace(told, style=max(line.styles, key=line.styles.get), color=max(line.colors, key=line.colors.get))
        if road.sure:
          line.tell(told, course)
      line.told, line.place = told, told.place
      lines.append((line, row))
    for i, line in enumerate(self.lines):
      if i not in taken and line.seen > 0.0:
        lines.append((line, len(way)))
        want.append(drawn[line.row])
        way.append(nothing)
        speed.append(nothing)
        line.told = None
    for line, row in lines:
      line.row = row
    self.lines = [line for line, _row in lines]
    self.want, self.off, self.speed = np.stack(want), np.stack(way), np.stack(speed)
    self.width = road.width if fresh else self.width + (road.width - self.width) * 0.3

  def _feet(self, p: np.ndarray, way: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """By which station of that way each of these places (n x 2) is, and how far to the right of it."""
    d = np.gradient(way, axis=0)
    n = np.stack([-d[:, 1], d[:, 0]], axis=1) / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)[:, None]
    off, rows = p[:, None] - way, np.arange(len(way))
    u = np.argmin((off * off).sum(axis=2), axis=1).astype(float)
    for _ in range(3):                    # to the one that they are right beside
      at, right = (np.stack([np.interp(u, rows, v[:, k]) for k in (0, 1)], axis=1) for v in (way, n))
      u = clip(u + ((p - at)[:, 0] * right[:, 1] - (p - at)[:, 1] * right[:, 0]) / STEP_M, 0.0, len(rows) - 1.001)
    return (self.first + u) * STEP_M, ((p - at) * right).sum(axis=1)

  def hold(self, corners: np.ndarray) -> Held:
    """Hatched ground (m x 4 x 2, in the world) as it was told just now, with the line that it begins at."""
    s, aside = (v.reshape(-1, 4) for v in self._feet(corners.reshape(-1, 2), self.point))
    held = Held(s, aside, np.full(len(s), -1))
    m, inner, middle = np.arange(len(s)), np.abs(aside).argmin(axis=1), aside.mean(axis=1)
    stripe = np.ptp(aside, axis=1) > 0.6
    for mine in (middle < 0.0, middle >= 0.0):
      use = mine & stripe
      if not use.any():
        continue
      at, near = s[m, inner][use], aside[m, inner][use]
      away, _uid, line = min(((float(np.median(np.abs(near - self._line_at(line, at, self.want, True)))), line.uid, line) for line in self.lines
                              if line.told is not None), default=(9.0, 0, None))
      if away < LINE_NEAR_M:
        held.line[mine] = line.uid
        held.aside[mine] -= self._line_at(line, s[mine], self.want, True)
    return held

  def beside_it(self, corners: np.ndarray) -> Held:
    """Corners (m x 4 x 2, in the world) that lie there, beside the road as it is drawn."""
    return Held(*(v.reshape(-1, 4) for v in self._feet(corners.reshape(-1, 2), self.point + self.way)), np.full(len(corners), -1))

  def go_over(self, new: Held, rows: np.ndarray, old: Held, were: np.ndarray, corners: np.ndarray) -> None:
    """These rows of new are what these of old were, whose corners are drawn there; the others came with them."""
    s, aside = old.s[were] + old.gap[were, :, 0], old.aside[were] + old.gap[were, :, 1]
    other = (old.line[were] != new.line[rows]) | (new.line[rows] < 0)
    if other.any():
      at, off = (v.reshape(-1, 4) for v in self._feet(corners[other].reshape(-1, 2), self.point + self.way))
      s[other], aside[other] = at, off - self._beside(new.line[rows][other], at)
    new.over(rows, np.stack([s - new.s[rows], aside - new.aside[rows]], axis=2), old.pace[were])

  def _line_at(self, line: RoadLine, s: np.ndarray, beside: np.ndarray, told: bool = False) -> np.ndarray:
    """How far to the right of the middle a line is at those stations, as it was told or as it is drawn."""
    out = np.interp(s, (self.first + np.arange(beside.shape[1])) * STEP_M, beside[line.row])
    if line.course is None:
      return out
    course = copy(line.course)
    if told:
      course.off = np.zeros(len(course.told))
    return out + M.courses([course], s, np.zeros(1))[0][0]

  def _beside(self, uids: np.ndarray, s: np.ndarray) -> np.ndarray:
    """How far to the right of the middle these lines are drawn, each at its stations (m x 4)."""
    out, beside = np.zeros(s.shape), self.beside_now()
    for line in self.lines:
      mine = uids == line.uid
      if mine.any():
        out[mine] = self._line_at(line, s[mine], beside)
    return out

  def beside_line(self, held: Held, before: np.ndarray | None = None) -> np.ndarray:
    """Where these corners are in the world, beside their lines as those are drawn now. before: where they were in the last frame."""
    lost = ~np.isin(held.line, [-1, *(line.uid for line in self.lines)])
    if lost.any():                        # that line is no more
      if before is not None:
        s, aside = (v.reshape(-1, 4) for v in self._feet(before[lost].reshape(-1, 2), self.point + self.way))
        held.s[lost], held.aside[lost] = s - held.gap[lost, :, 0], aside - held.gap[lost, :, 1]
      held.line[lost] = -1
    s = held.s + held.gap[..., 0]
    at = self.sample(s)
    p = at.p + at.n * (held.aside + held.gap[..., 1] + self._beside(held.line, s))[..., None]
    return self.now.world(p.reshape(-1, 2)).reshape(-1, 4, 2)

  def _station(self, p: np.ndarray) -> np.ndarray:
    """Which stations those places (n x 2) are beside."""
    way = p[:, None] - self.q
    i = np.argmin((way * way).sum(axis=2), axis=1)
    n = self.n[i]
    return (self.first + i) * STEP_M + way[np.arange(len(p)), i, 0] * n[:, 1] - way[np.arange(len(p)), i, 1] * n[:, 0]

  def _station_ahead(self, x: np.ndarray, pose: M.Pose) -> np.ndarray:
    """Which station is that far ahead of where the car was."""
    q = pose.seen(self.point + self.way)[:, 0]
    q = np.maximum.accumulate(q) + np.arange(len(q)) * 1e-6
    s = (self.first + np.arange(len(q))) * STEP_M
    return np.interp(x, q, s) + np.minimum(0.0, x - q[0]) + np.maximum(0.0, x - q[-1])

  def _open(self, message: M.RoadMarksInput, pose: M.Pose, old: list[Span], told) -> list[Span]:
    if not told or not len(self.point):
      for span in old:
        span.told = None
      return old
    out, old = [], list(old)
    for a, b in self._station_ahead(np.array(told, float).reshape(-1), pose).reshape(-1, 2).tolist():
      same = min(old, key=lambda span, a=a, b=b: abs(span.a.value + span.b.value - a - b), default=None)
      if same is not None and abs(same.a.value + same.b.value - a - b) < 2.0 * M.OPEN_SAME_M:
        old.remove(same)
        same.told = a, b
      else:
        same = Span(Glide(a), Glide(b), (a, b))
      out.append(same)
    for span in old:
      span.told = None
      out.append(span)
    return out

  def _posts(self, message: M.RoadMarksInput, pose: M.Pose) -> None:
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
    n, m = len(now), len(ids)
    out = Posts(ids, np.zeros((m, 2)), np.ones(m), np.zeros(m, bool), np.zeros(m), np.zeros(m), np.zeros((m, 2)), np.zeros((m, 2)))
    if now:
      out.world[:n] = pose.world(np.array([(post.x, post.y) for post in now.values()]))
    for i, post in enumerate(now.values()):
      out.height[i], out.striped[i], out.told[i] = post.height, post.striped, post.alpha
      k = row.get(post.id)
      if k is not None:
        off = old.world[k] + old.off[k] - out.world[i]
        out.height[i] = old.height[k] + 0.3 * (post.height - old.height[k])
        if math.hypot(*off) <= M.GLIDE_MAX_M:
          out.shown[i], out.off[i], out.speed[i] = old.shown[k], off, old.speed[k]
    for i, k in enumerate(gone, n):
      out.world[i], out.off[i], out.speed[i], out.height[i] = old.world[k], old.off[k], old.speed[k], old.height[k]
      out.striped[i], out.shown[i] = old.striped[k], old.shown[k]
    self.posts = out

  def _run_over(self, dt: float) -> None:
    """The arrow that our car drives over goes before its tail looks out from behind the car."""
    paint = self.paint
    for i, kind in enumerate(paint.kinds):
      if kind != "arrow":
        continue
      if not paint.under[i]:
        p = self.now.seen(paint.rings[i] + paint.off[i])
        x, y = float(p[:, 0].min()), float(p[:, 1].mean())
        middle = float(self.middle_at(x)) if len(self.q) else 0.0
        paint.under[i] = x < BUMPER_M + UNDER_M and abs(y - middle) < UNDER_HALF_M
      if paint.under[i]:
        paint.left[i] = L2.approach(paint.left[i], 0.0, dt, FADE_S)

  # --- what it looks like now ---
  def middle_at(self, x):
    """Our lane's lateral that far ahead."""
    return np.interp(x, np.maximum.accumulate(self.q[:, 0]), self.q[:, 1])

  def road_at(self, x: float, y: float) -> tuple[float, float, np.ndarray] | None:
    """Of a place ahead of the camera and to the right: how far to the right of the middle of our lane it is, which way the road runs
    there, to the right of where we look, and which way is right. None: beyond what we know."""
    d = self.q - (x, y)
    i = int(np.argmin((d * d).sum(axis=1)))
    if not 0 < i < len(self.q) - 1 or self.clear[i] < 0.5 or float(np.hypot(*d[i])) > 25.0:
      return None
    n = self.n[i]
    s = (d[i, 0] * n[1] - d[i, 1] * n[0]) / -STEP_M       # so far beyond the station
    k = min(1.0, abs(s))
    n = n + (self.n[i + (1 if s > 0.0 else -1)] - n) * k
    n = n / math.hypot(*n)
    return float(-(d[i] @ n)), math.atan2(-n[0], n[1]), n

  def courses(self) -> list[M.Course | None]:
    """Of each line that does not just run in its place, or did not a moment ago; empty: there is none."""
    return [look.course for line in self.lines if line.course is not None or line.past for look in (line, *line.past)]

  def has_lane(self, lane: int, x: float) -> bool:
    """0: ours. Whether there is a line on either side of it, so far ahead: a lane may begin or end on the way."""
    for line in self.lines:
      if line.place in (lane, lane + 1) and line.seen > 0.3:
        aside = 0.0 if line.course is None else line.course.aside(self.at + x)
        if aside is not None and abs(aside) < IN_PLACE * self.width:
          return True
    return False

  def sample(self, s: np.ndarray) -> Sample:
    """The places s along the road, by its stations."""
    u = clip(s / STEP_M - self.first, 0.0, len(self.q) - 1.0001)
    i = u.astype(int)
    t = (u - i)[..., None]
    q = self.q
    a, b = q[i], q[i + 1]
    before, after = q[np.maximum(i - 1, 0)], q[np.minimum(i + 2, len(q) - 1)]
    m0, m1 = (b - before) * 0.5, (after - a) * 0.5
    t2, t3 = t * t, t * t * t
    p = a + m0 * t + (3.0 * (b - a) - 2.0 * m0 - m1) * t2 + (2.0 * (a - b) + m0 + m1) * t3
    d = m0 + (6.0 * (b - a) - 4.0 * m0 - 2.0 * m1) * t + (6.0 * (a - b) + 3.0 * (m0 + m1)) * t2
    n = np.stack([-d[..., 1], d[..., 0]], axis=-1) / np.maximum(np.hypot(d[..., 0], d[..., 1]), 1e-6)[..., None]
    n0, n1 = self.n[i], self.n[i + 1]
    bend = (n1[..., 0] * n0[..., 1] - n1[..., 1] * n0[..., 0]) / STEP_M        # to the right, 1/m
    clear = self.clear[i] + (self.clear[i + 1] - self.clear[i]) * t[..., 0]
    return Sample(i, t[..., 0], p, n, -bend, clear)

  def beside_now(self) -> np.ndarray:
    """How far to the right of the stations the kerbs (two rows) and then the lines are, by RoadLine.row."""
    return self.want + self.off

  def kerb_now(self, side: int) -> np.ndarray:
    """How much is seen of a kerb beside the stations: where it ends it goes over some metres."""
    v = self.sight[side]
    v = np.concatenate([v[:1], v[:1], v, v[-1:], v[-1:]])
    return self.kerb[side] * self.known * np.convolve(v, (0.0625, 0.25, 0.375, 0.25, 0.0625), "valid")

  def open_now(self) -> list[tuple[float, float, float, float]]:
    """Where no line is: [(from, to, how far it has opened, over which length its ends go at least)] by the stations. Where our road
    ends there is nothing more."""
    return [(span.a.value, span.b.value, span.opened * self.amount, max(OPEN_SOFT_M, span.fast * OPEN_SOFT_S)) for span in (*self.gaps, *self.ends)]

  def mouths_now(self, right: int) -> list[tuple[float, float, float, float]]:
    """The same for our kerb on that side: it ends where the corners of the roads that go off there begin, as they are drawn now,
    and opens from the middle as they come."""
    out = [(span.a.value, span.b.value, span.opened * self.amount, OPEN_SOFT_M) for span in self.ends]
    for name, side in self.roads.items():
      if name % 2 == right or side.shown * self.amount <= 0.004:             # an odd one goes off to the left
        continue
      near, far, _inner = side.seen(self.now)
      a, b = sorted(self._station(np.stack([near[0], far[0]])).tolist())
      middle, half = (a + b) * 0.5, (b - a) * 0.5 * side.shown * self.amount
      out.append((middle - half, middle + half, 1.0, OPEN_SOFT_M))
    return out

  def end_now(self) -> tuple[float, float] | None:
    span = max(self.ends, key=lambda span: span.opened, default=None)
    return None if span is None else (span.a.value, span.opened * self.amount)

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

  def stop_line(self) -> tuple[float, float] | None:
    """(x, y) of the nearest stop line across our way."""
    best, paint = None, self.paint
    for i, kind in enumerate(paint.kinds):
      if kind != "stopLine" or paint.told[i] <= 0.0:
        continue
      p = self.now.seen(paint.rings[i] + paint.off[i])
      x = float(p[:, 0].mean())
      middle = float(self.route.beside(max(BUMPER_M, x)))
      if M.SIGNAL_PASSED_M - 1.0 < x < M.SIGNAL_FAR_M and p[:, 1].min() < middle + 0.8 and p[:, 1].max() > middle - 0.8 and (best is None or x < best[0]):
        best = x, min(max(middle, float(p[:, 1].min())), float(p[:, 1].max()))
    return best

  def light(self, state, now: float, dt: float) -> M.SignalView | None:
    """The traffic light, with a message or without: the planner and the navigation tell of it."""
    navigation, metres = M.navigation_light(state, now)
    way = state.model_path
    return self.signal.update(now, dt, self.motion.speed, M.plan_light(state), navigation, self.stop_line(), way[-1].forward_m + M.BUMPER_M if way else None,
                              metres, self.route.beside)


@dataclass(slots=True)
class Sample:
  """Places along the middle of our lane."""
  i: np.ndarray          # the station before each
  t: np.ndarray          # and how far on to the next one it is
  p: np.ndarray          # ... x 2, ahead and to the right
  n: np.ndarray          # which way is right there
  bend: np.ndarray
  clear: np.ndarray      # and how much of the road is seen there

  def along(self, rows: np.ndarray) -> np.ndarray:
    """What there is one of for each station (L x N) -> L x ..."""
    a = rows[..., self.i]
    return a + (rows[..., self.i + 1] - a) * self.t

  def beside(self, off: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The places off to the right of these, ... x 2, and how much is seen of them: inside a bend that is tighter there is nothing."""
    k = clip((1.0 - self.bend * off - 0.05) / 0.25, 0.0, 1.0)
    return self.p + self.n * off[..., None], k * k * (3.0 - 2.0 * k) * self.clear


class Light(M.Signal):
  """Where the traffic light stands, without a jerk: what stands on the road comes nearer as we drive, and one word of where it is
  goes over to the next."""

  def __init__(self, rule: M.SignalRule | None = None) -> None:
    super().__init__(rule)
    self.ahead: Glide | None = None
    self.aside = Spring()

  def update(self, now: float, dt: float, speed: float, plan, navigation, line, stop, told_m, side) -> M.SignalView | None:
    lamp = self.rule.lamp(plan[0], plan[1], navigation, now, plan[2])
    if lamp is None or lamp != self.passed:
      self.passed = None
    place = line[0] if line else stop if plan[0] == 1 and stop is not None else told_m
    way = speed * dt
    if self.alpha <= 0.0 or self.ahead is None:
      self.ahead, self.fixed = Glide(M.SIGNAL_M if place is None else place), line is not None
    elif lamp is not None and (line is not None or not self.fixed):
      if place is None:
        place = M.SIGNAL_M
        way = 0.0
      self.fixed = line is not None
      self.ahead.to(place, 2.5, dt, -way)
    elif self.fixed:
      self.ahead.to(self.ahead.told - way, 2.5, dt, -way)
    else:
      self.ahead.to(self.ahead.told, 2.5, dt)
    self.forward = self.ahead.value
    if self.fixed and self.forward < M.SIGNAL_PASSED_M and lamp is not None:
      self.passed = lamp
    if self.passed is not None:
      lamp = None
    self.alpha = L2.approach(self.alpha, 0.0 if lamp is None else 1.0, dt, FADE_S)
    if lamp is not None:
      for i in range(3):
        self.lamps[i] = L2.approach(self.lamps[i], float(i == lamp), dt, FADE_S)
    if self.alpha <= 0.0:
      self.lamps, self.fixed, self.ahead = [0.0, 0.0, 0.0], False, None
      return None
    at = _within(self.forward, M.SIGNAL_NEAR_M, M.SIGNAL_FAR_M, 6.0)
    want = line[1] if line else float(side(at))
    if self.alpha < 0.1:
      self.aside = Spring(want)
    self.lateral = self.aside.to(want, 3.0, dt)
    return M.SignalView(at, self.lateral, self.alpha, (self.lamps[0], self.lamps[1], self.lamps[2]), self.rule.seconds(lamp, navigation))


# --- small things ----------------------------------------------------------------------------------------------------
def _share(v: float, lo: float, hi: float) -> float:
  """0 up to lo, 1 from hi on, and softly from the one to the other."""
  t = min(1.0, max(0.0, (v - lo) / (hi - lo)))
  return t * t * (3.0 - 2.0 * t)


def _slope(y: np.ndarray, x: np.ndarray) -> np.ndarray:
  """np.gradient, in a third of the time."""
  h = x[1:] - x[:-1]
  k = (y[1:] - y[:-1]) / h
  out = np.empty(len(y))
  out[1:-1], out[0], out[-1] = (k[:-1] * h[1:] + k[1:] * h[:-1]) / (h[1:] + h[:-1]), k[0], k[-1]
  return out


def _within(v: float, lo: float, hi: float, soft: float) -> float:
  """Between the two, getting there bit by bit over soft."""
  if v < lo + soft:
    v = lo + soft * math.exp((v - lo - soft) / soft)
  if v > hi - soft:
    v = hi - soft * math.exp((hi - soft - v) / soft)
  return v


def _lanes(over: float) -> int:
  """As many lanes as our middle is beside the new one, when it is not just off."""
  return round(over) if abs(over) > 0.6 else 0


def _unhurried(was: np.ndarray, off: np.ndarray, speed: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
  """The way over, not faster than UNHURRIED_MPS while it is short: what is painted on the road is not seen to slide on it."""
  size = np.sqrt((was * was).sum(axis=-1, keepdims=True))
  most = UNHURRIED_MPS + HURRY * np.maximum(0.0, size - UNHURRIED_M)
  step = off - was
  k = np.minimum(1.0, most * dt / np.maximum(np.sqrt((step * step).sum(axis=-1, keepdims=True)), 1e-9))
  return was + step * k, speed * np.minimum(1.0, most / np.maximum(np.sqrt((speed * speed).sum(axis=-1, keepdims=True)), 1e-9))


def _along(v: np.ndarray) -> np.ndarray:
  """The same with softer steps from one station to the next."""
  v = np.concatenate([v[:1], v[:1], v, v[-1:], v[-1:]])
  return (v[:-4] + 4.0 * v[1:-3] + 6.0 * v[2:-2] + 4.0 * v[3:-1] + v[4:]) / 16.0


def _at(line: np.ndarray, x: np.ndarray) -> np.ndarray:
  """How far to the right a line (n x 2) is there; behind its end it goes straight on."""
  y = np.interp(x, line[:, 0], line[:, 1])
  after = np.maximum(0.0, x - line[-1, 0])
  return y + after * (line[-1, 1] - line[-3, 1]) / max(1e-3, line[-1, 0] - line[-3, 0]) if after.any() else y


def _feet(q: np.ndarray, curve: np.ndarray, along: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """Of a few places the points of the curve that are nearest to them: how far along it, and how far to the right of it they are."""
  d = np.diff(curve, axis=0)
  size = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)
  away = q[:, None] - curve[None, :-1]
  k = clip((away * d).sum(axis=-1) / size ** 2, 0.0, 1.0)
  gap = away - d * k[..., None]
  i = np.argmin((gap * gap).sum(axis=-1), axis=1)
  n = np.arange(len(q))
  return along[i] + k[n, i] * size[i], (away[n, i, 1] * d[i, 0] - away[n, i, 0] * d[i, 1]) / size[i]


def stretched(message: M.RoadMarksInput, k: float) -> M.RoadMarksInput:
  """The message with its metres along the road k times as long."""
  if abs(k - 1.0) < 1e-4:
    return message
  by = np.array([k, 1.0])

  def spans(told):
    return tuple((a * k, b if b >= M.FOR_GOOD_M else b * k) for a, b in told)

  def line(told):
    begin, end = (v if abs(v) >= M.FOR_GOOD_M else v * k for v in (told.begin, told.end))
    return replace(told, begin=begin, end=end, bends=tuple((x0 * k, x1 * k, y0, y1) for x0, x1, y0, y1 in told.bends)) if told.shaped else told
  return replace(message, lines=tuple(map(line, message.lines)), marks=tuple(replace(m, xy=m.xy * by, cx=m.cx * k) for m in message.marks),
                 center=None if message.center is None else message.center * by, open=spans(message.open),
                 posts=tuple(replace(p, x=p.x * k) for p in message.posts),
                 sides=tuple(replace(s, near=s.near * by, far=s.far * by, inner=s.inner * by) for s in message.sides),
                 mouths=(spans(message.mouths[0]), spans(message.mouths[1])), end=None if message.end is None else message.end * k)
