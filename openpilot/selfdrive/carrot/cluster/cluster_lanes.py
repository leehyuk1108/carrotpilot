"""The lanes at the navigation's next lane guidance point, for HUD layout 3: their arrows, which of them the route takes and
where our car is among them. Pure logic; cluster_layout3_draw.py draws the row of arrows over the road's far end, cluster_road_draw.py
and cluster_ffsd_scene.py the light on the lanes to be in (user, 2026-12-29: one goes where the color is).

They come in carrotMan.laneEstimate.navi as the app sent them, and the two apps mean different things by the same fields:
- Naver Map (provider "naver"): turnInfo = the arrows on the lane | those the route can take << 8, in Naver's own direction bits
  (used here for both); available 1 = recommended; etcInfo = lane type | pocket << 12 | color of its guide line << 16.
- TMAP (no provider): turnInfo = the arrows, available = those the route can take, both in TMAP's bits; etcInfo 1 / 2 = a left /
  right pocket, 128 = suggested (com.skt.tmap ObservableLaneData, SDKConstant.LaneInfo).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import NamedTuple

try:
  from cluster_layout2 import approach, ease
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_layout2 import approach, ease

FORWARD, RIGHT_FORWARD, RIGHT, RIGHT_BACK, U_TURN, LEFT_BACK, LEFT, LEFT_FORWARD = (1 << i for i in range(8))
# how much of its size an arrow that only turns is moved, for it to look to be in the middle of its lane
LEANS = {LEFT: 0.13, LEFT_BACK: 0.13, U_TURN: 0.13, LEFT_FORWARD: 0.09, RIGHT: -0.13, RIGHT_BACK: -0.13, RIGHT_FORWARD: -0.09}
TMAP_ARROWS = {1: U_TURN, 2: LEFT, 4: LEFT_FORWARD, 8: FORWARD, 16: RIGHT_FORWARD, 32: RIGHT}
TMAP_LEFT_POCKET, TMAP_RIGHT_POCKET, TMAP_SUGGESTED = 1, 2, 128
NAVER_POCKET_SHIFT, NAVER_LEFT_POCKET, NAVER_RIGHT_POCKET = 12, 1, 2
NAVER_COLOR_SHIFT = 16
COLORS = {1: "pink", 2: "green"}      # Naver's bits, TMAP's numbers
MAX_LANES = 16
MAX_DISTANCE_M = 1000                 # TMAP shows its own from here on at most

BLUE = (20, 112, 255)                 # deeper than our own way (cluster_road.WAYS): where to go
TINTS = {"pink": (236, 72, 140), "green": (22, 160, 92)}      # as they are painted on the road
FADE_S = 0.35
PLACE_S = 0.12                        # time constant: the row goes over when we get into the next lane
HOLD_S = 1.0                          # so long the light stays where it lies on the road while our lane is not known


class Lane(NamedTuple):
  arrows: int          # what is painted on it
  go: int = 0          # those of them that the route takes
  best: bool = False   # the app recommends it
  pocket: int = 0      # -1, 1: a pocket that opens on the left, on the right


@dataclass(frozen=True, slots=True)
class NaviLanes:
  lanes: tuple[Lane, ...]      # from the left
  distance_m: int = 0
  color: str = ""              # of the guide line painted along the route's lanes ("pink", "green")

  @property
  def take(self) -> tuple[bool, ...]:
    """The lanes to be in: the recommended ones, and where none is, all that lead on."""
    best = any(lane.best for lane in self.lanes)
    return tuple(lane.best if best else lane.go > 0 for lane in self.lanes)

  @property
  def tint(self) -> tuple[int, int, int]:
    return TINTS.get(self.color, BLUE)


def _ints(value, count: int) -> list[int]:
  try:
    values = [int(v) for v in value]
  except (TypeError, ValueError):
    return []
  return values if len(values) == count else []


def _tmap_arrows(bits: int) -> int:
  return sum(arrow for bit, arrow in TMAP_ARROWS.items() if bits & bit)


def _naver(turns, available, etc) -> tuple[list[Lane], str]:
  pockets = {NAVER_LEFT_POCKET: -1, NAVER_RIGHT_POCKET: 1}
  lanes = [Lane((t | t >> 8) & 0xff, t >> 8 & 0xff, a > 0, pockets.get(e >> NAVER_POCKET_SHIFT & 7, 0))
           for t, a, e in zip(turns, available, etc, strict=True)]
  ours = others = 0
  for lane, e in zip(lanes, etc, strict=True):
    if lane.go:
      ours |= e >> NAVER_COLOR_SHIFT
    else:
      others |= e >> NAVER_COLOR_SHIFT
  colors = [name for bit, name in COLORS.items() if ours & ~others & bit]
  return lanes, colors[0] if len(colors) == 1 else ""


def _tmap(turns, available, etc, color: int) -> tuple[list[Lane], str]:
  lanes = [Lane(_tmap_arrows(t), _tmap_arrows(t & a), bool(e & TMAP_SUGGESTED),
                -1 if e & TMAP_LEFT_POCKET else 1 if e & TMAP_RIGHT_POCKET else 0) for t, a, e in zip(turns, available, etc, strict=True)]
  return lanes, COLORS.get(color, "")


def navi_lanes(carrot_man) -> NaviLanes | None:
  """None: no lanes are told of, or all of them are as good (then there is nothing to choose)."""
  try:
    estimate = carrot_man.laneEstimate
    if not estimate.naviPresent:
      return None
    told = estimate.navi
    count, distance = int(told.count), int(told.distanceM)
    if not told.visible or not 2 <= count <= MAX_LANES or not 0 <= distance <= MAX_DISTANCE_M:
      return None
    turns, available, etc = (_ints(v, count) for v in (told.turnInfo, told.available, told.etcInfo))
    provider = str(told.provider)
  except (AttributeError, TypeError, ValueError):
    return None
  if not turns:
    return None
  available, etc = available or [0] * count, etc or [0] * count
  if provider == "naver":
    lanes, color = _naver(turns, available, etc)
  elif not provider:
    lanes, color = _tmap(turns, available, etc, int(getattr(told, "guideColor", 0) or 0))
  else:
    return None
  known = NaviLanes(tuple(lanes), distance, color)
  return known if any(known.take) and not all(known.take) else None


def our_lane(known: NaviLanes, index: int, count: int) -> int:
  """The number there of the lane that is index from the left now, of count (0: not known); 0: cannot be told. The pockets have not
  opened yet while the car's road has fewer lanes than the point."""
  lanes = known.lanes
  left = next((i for i, lane in enumerate(lanes) if lane.pocket >= 0), len(lanes))
  right = next((i for i, lane in enumerate(reversed(lanes[left:])) if lane.pocket <= 0), len(lanes) - left)
  through = len(lanes) - left - right
  if index <= 0 or count > len(lanes) or 0 < count < through:   # (others join before the point, on either side)
    return 0
  if not left or count == len(lanes):
    return index if index <= len(lanes) else 0
  return left + index if count == through else 0


def lit_lanes(known: NaviLanes | None, index: int, count: int) -> tuple[int, ...]:
  """Which lanes of the road here are those to be in, counted to the right of ours (0: ours). Empty: it cannot be told. For a pocket
  that has not opened yet it is the lane beside it."""
  own = our_lane(known, index, count) if known is not None and count > 0 else 0
  if own == 0:
    return ()
  first, last = 1, len(known.lanes)
  if count < last:
    first += next(i for i, lane in enumerate(known.lanes) if lane.pocket >= 0)
    last = first + count - 1
  return tuple(sorted({min(last, max(first, i)) - own for i, take in enumerate(known.take, 1) if take}))


class LaneRow:
  """The row of arrows from frame to frame: other lanes come when those before them are gone."""

  def __init__(self) -> None:
    self.known: NaviLanes | None = None
    self.alpha = self.unknown = 0.0
    self.place = self.sure = 0.0          # which lane our car is in, 0 the leftmost, and how much that is known

  def update(self, known: NaviLanes | None, index: int, count: int, dt: float) -> bool:
    same = known is not None and self.known is not None and (known.lanes, known.color) == (self.known.lanes, self.known.color)
    self.alpha = approach(self.alpha, float(same), dt, FADE_S)
    if self.alpha <= 0.0 and not same:
      self.known, self.sure = known, 0.0
    own = our_lane(self.known, index, count) if self.known is not None and count > 0 else 0
    if own:
      self.unknown = 0.0
      self.place = own - 1.0 if self.sure <= 0.0 else self.place + (own - 1.0 - self.place) * ease(dt, PLACE_S)
      if self.alpha <= 0.0:
        self.sure = 1.0                   # it comes where it belongs
    else:
      self.unknown += dt
    self.sure = approach(self.sure, float(self.unknown <= HOLD_S and self.sure > 0.0 or own > 0), dt, FADE_S)
    return self.known is not None and self.alpha > 0.0


class LaneLight:
  """The light on the lanes to be in, each where it lies on the road whatever lane we are in."""

  def __init__(self) -> None:
    self.lanes: dict[int, float] = {}     # how much of it there is on each, by its number to the right of where our lane was at first
    self.shifted = 0
    self.color: tuple[float, ...] = BLUE
    self.unknown = 0.0

  def update(self, known: NaviLanes | None, index: int, count: int, shifted: int, dt: float) -> None:
    """shifted: as many lanes to the left as our lane is now of where it was at first."""
    self.shifted = shifted
    lit = {lane - shifted for lane in lit_lanes(known, index, count)}
    self.unknown = 0.0 if lit or known is None else self.unknown + dt
    if known is not None and not lit and self.unknown <= HOLD_S:
      lit = {lane for lane, alpha in self.lanes.items() if alpha > 0.5}
    if known is not None and lit:
      self.color = known.tint if not self.lanes else tuple(a + (b - a) * ease(dt, FADE_S * 0.5) for a, b in zip(self.color, known.tint, strict=True))
    lanes = {lane: approach(self.lanes.get(lane, 0.0), float(lane in lit), dt, FADE_S) for lane in lit | self.lanes.keys()}
    self.lanes = {lane: alpha for lane, alpha in lanes.items() if alpha > 0.0}

  def now(self) -> list[tuple[int, float]]:
    """(how many lanes to the right of ours, how much of it) for each."""
    return [(lane + self.shifted, alpha) for lane, alpha in sorted(self.lanes.items())]
