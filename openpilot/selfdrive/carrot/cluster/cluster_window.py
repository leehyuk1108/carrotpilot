"""The window beside the driver on the side of the turn signal, on the external HUD (ClusterHudBlinkerWindow): where in the comma's driver
camera picture each front window is (ClusterHudWindowArea, set in the web), and where and when its picture stands on the panel.

A window is four corners in the camera's picture, 0..1 of its width and height, in the order top left, top right, bottom right, bottom left.
What is shown is the glass between them, without the wide lens's bending and stretching: as a level camera turned to that side sees it (Sight).
The comma's looks back, so the car's left is on the right of its picture; what one sees is not mirrored: as if one turned the head there. Drawing
only: nothing here says that the lane beside is free.

The web's server reads this too: nothing but the standard library.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import NamedTuple

ON_PARAM, AREA_PARAM = "ClusterHudBlinkerWindow", "ClusterHudWindowArea"
MODES = range(1, 7)                      # ClusterHudDisplayMode: all but off
SIDES = ("left", "right")
# where the front doors' windows are for a comma in the middle of the windshield, by the size of the camera's picture (comma 4, comma 3X)
DEFAULT_AREA = {
  (1344, 760): {"left": ((0.753, 0.321), (0.920, 0.345), (0.964, 0.711), (0.771, 0.542)),
                "right": ((0.100, 0.338), (0.318, 0.297), (0.292, 0.516), (0.100, 0.660))},
  (1928, 1208): {"left": ((0.727, 0.287), (0.918, 0.312), (0.941, 0.617), (0.747, 0.478)),
                 "right": ((0.100, 0.312), (0.329, 0.287), (0.296, 0.461), (0.102, 0.617))},
}
SMALLEST = 0.03                          # of the picture's width and height: less is no window
LEAST_FILLED = 0.2                      # so much of what is between its outermost points is window: 0.6 of it is in ours
MARGIN = 6                               # px around it that are read too
WIDE_TAN = 1.5                           # the most it takes in to a side, 56 degrees
ASPECT = 660.0 / 372.0                   # its width to its height, whatever window was set
# A window's sides lean: how far from its outer corner to its inner one the card's edge is, at the rear, at the front, and at its top and bottom
REAR, FRONT, CLOSER = 0.45, 0.8, 0.4
TALLEST = 0.8                            # so much of a tall window's height is seen at least, with more beside it
# To where the car beside us is as long as it is, and level: 90 degrees would be straight aside, with the rear of the window far out of the
# middle. The driver's camera looks down, so what is level outside leans the more the farther one turns: by eye, from the doors and the roofs of
# cars beside a Traverse with a comma 4 (user, 2026-12-28) and a Trailblazer with a comma 3X.
TURN, LEANS = math.radians(75.0), {(1344, 760): math.radians(15.0), (1928, 1208): math.radians(17.0)}
# The comma's wide lens is a fisheye: a point at an angle a from its axis (rad) is focal * a * (1 - bend * a^2) px from the middle. Measured on
# the comma 4 from two drives of the Traverse, by how what is outside moves while the car turns at the gyro's rate: 451 px, half the error of the
# 425 px pinhole in common/transformations/camera.py. The driver's camera has the same circle of light. The comma 3X's by that circle's size.
LENSES = {(1344, 760): (451.0, 0.028), (1928, 1208): (590.0, 0.028)}

# On the panel, 1920 x 480: px from its edge and from its top, and the width. The same in every display mode: over the speed, which is then small
# above it, or over the music, up to the car that is drawn beside ours (user, 2026-12-29).
OUTER, TOP, WIDE = 20.0, 90.0, 660.0
RADIUS = 16.0
IN_S, OUT_S, LOST_S = 0.35, 0.45, 0.2     # it fades in and out (user, 2026-12-29); sooner if what it shows is old or the other side is wanted
HOLD_S = 0.6                             # it stays so long after the signal, which may only be between two flashes
STALE_S = 0.5                            # a picture this old is not shown

open_video = None                        # tools/jetlink/hud_window.py puts its receiver here: only a Jetson decodes the camera's recording


# --- where the windows are ---------------------------------------------------------------------------------------------
def valid_corners(corners) -> bool:
  """Four corners in the picture, in their order round a window: not all in one place, nor on a line, nor crosswise"""
  try:
    points = [(float(x), float(y)) for x, y in corners]
  except (TypeError, ValueError):
    return False
  if len(points) != 4 or not all(math.isfinite(v) and 0.0 <= v <= 1.0 for p in points for v in p):
    return False
  xs, ys = zip(*points, strict=True)
  wide, high = max(xs) - min(xs), max(ys) - min(ys)
  area = abs(sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1], strict=True))) * 0.5
  return wide >= SMALLEST and high >= SMALLEST and area >= wide * high * LEAST_FILLED


def read_area(text) -> dict | None:
  """The saved ones, or None: none are saved, or they are no windows. Only the sides that were set are there."""
  if isinstance(text, bytes):
    text = text.decode("utf-8", "ignore")
  if isinstance(text, str):
    try:
      text = json.loads(text) if text.strip() else None
    except ValueError:
      return None
  if not isinstance(text, dict):
    return None
  sides = {side: tuple((round(float(x), 4), round(float(y), 4)) for x, y in text[side]) for side in SIDES
           if side in text and valid_corners(text[side])}
  return sides or None


def write_area(area: dict) -> str:
  return json.dumps({side: [list(p) for p in area[side]] for side in SIDES if side in area}, separators=(",", ":"))


def corners_of(area: dict | None, side: str, size: tuple[int, int]):
  """The saved window, else the usual one for this camera; None: no such camera is known."""
  if area is not None and side in area:
    return area[side]
  usual = DEFAULT_AREA.get(tuple(size))
  return None if usual is None else usual[side]


def lens_of(size) -> tuple[float, float]:
  return LENSES.get(tuple(size), (size[0] * 0.32, 0.028))


def ray(x: float, y: float, size) -> tuple[float, float, float]:
  """Right, down and ahead of the camera: where a point of its picture (0..1) lies"""
  focal, bend = lens_of(size)
  x, y = (x - 0.5) * size[0] / focal, (y - 0.5) * size[1] / focal
  out = angle = math.hypot(x, y)
  for _ in range(6):
    angle -= (angle * (1.0 - bend * angle * angle) - out) / (1.0 - 3.0 * bend * angle * angle)
  side = math.sin(angle) / max(out, 1e-9)
  return x * side, y * side, math.cos(angle)


class Sight(NamedTuple):
  """A camera with an ordinary lens, turned about the upright from the comma's to the side and then leaned, so that the ground is level: what is
  straight stays so, and nothing is wider than it is. What it takes in, as tangents: right of and below its middle."""
  turn: float
  lean: float
  left: float
  top: float
  wide: float
  high: float

  def at(self, across: float, down: float, size) -> tuple[float, float]:
    """The pixel of the camera's picture for a point of this one (0..1). The panel's shader does the same (cluster_window_draw.py)."""
    focal, bend = lens_of(size)
    x, y, sin, cos = self.left + across * self.wide, self.top + down * self.high, math.sin(self.lean), math.cos(self.lean)
    x, y = x * cos - y * sin, x * sin + y * cos
    sin, cos = math.sin(self.turn), math.cos(self.turn)
    right, ahead = x * cos + sin, cos - x * sin
    out = max(math.hypot(right, y), 1e-9)
    angle = math.atan2(out, ahead)
    scale = focal * angle * (1.0 - bend * angle * angle) / out
    return size[0] * 0.5 + right * scale, size[1] * 0.5 + y * scale

  def place(self, ray) -> tuple[float, float]:
    """Where it sees what lies there: tangents right of and below its middle"""
    right, down, ahead = ray
    sin, cos = math.sin(self.turn), math.cos(self.turn)
    far = max(0.05, ahead * cos + right * sin)
    x, y, sin, cos = (right * cos - ahead * sin) / far, down / far, math.sin(self.lean), math.cos(self.lean)
    return x * cos + y * sin, y * cos - x * sin


def sight(corners, size) -> Sight:
  """The camera that takes in what is between the four corners, and more only as the card's shape asks for it"""
  rays = [ray(x, y, size) for x, y in corners]
  sides = [math.atan2(x, z) for x, _, z in rays]
  hand = 1.0 if min(sides) + max(sides) >= 0.0 else -1.0             # the car's left is on the right of the picture
  seen = Sight(hand * TURN, hand * LEANS.get(tuple(size), LEANS[(1344, 760)]), 0.0, 0.0, 1.0, 1.0)
  xs, ys = (sorted(max(-WIDE_TAN, min(WIDE_TAN, v)) for v in values) for values in zip(*(seen.place(one) for one in rays), strict=True))
  first, last = (REAR, FRONT) if hand > 0.0 else (FRONT, REAR)       # what is behind is outward on the panel, on either side
  left, right = xs[0] + (xs[1] - xs[0]) * first, xs[3] + (xs[2] - xs[3]) * last
  top, bottom = ys[0] + (ys[1] - ys[0]) * CLOSER, ys[3] + (ys[2] - ys[3]) * CLOSER
  high = max(0.04, (right - left) / ASPECT, (bottom - top) * TALLEST)
  wide = high * ASPECT
  return seen._replace(left=(left + right - wide) * 0.5, top=(top + bottom - high) * 0.5, wide=wide, high=high)


NO_SIDE = 0.0025                          # of the card's width: the same whatever that is, for the editor's preview is of another one


def glass(corners, size, seen: Sight, width: float, height: float) -> list[tuple[float, float, float]]:
  """The four sides of the glass on a card that shows this: (x, y) px from its corner is a * x + b * y + c px within each"""
  points, sides = [], []
  for x, y in (seen.place(ray(*corner, size)) for corner in corners):
    points.append(((x - seen.left) / seen.wide * width, (y - seen.top) / seen.high * height))
  middle, near = [sum(values) * 0.25 for values in zip(*points, strict=True)], width * NO_SIDE
  for (x0, y0), (x1, y1) in zip(points, points[1:] + points[:1], strict=True):
    a, b = y0 - y1, x1 - x0
    c, long = -(a * x0 + b * y0), math.hypot(a, b)
    inside = a * middle[0] + b * middle[1] + c
    if long < near or abs(inside) < near * long:  # two corners in one place, or it goes through the middle: no side
      sides.append((0.0, 0.0, 1e4))
      continue
    long = math.copysign(long, inside)
    sides.append((a / long, b / long, c / long))
  return sides


def crop(corners, size) -> tuple[int, int, int, int]:
  """x, y, width, height of what has to be read of the picture: on 16s, as half as many go into the colours' planes and 8 to a row."""
  seen = sight(corners, size)
  edge = [seen.at(a, b, size) for n in range(9) for a, b in ((n / 8, 0.0), (n / 8, 1.0), (0.0, n / 8), (1.0, n / 8))]
  xs, ys = zip(*edge, strict=True)
  x0 = min(size[0] // 16 * 16 - 16, max(0, int(min(xs) - MARGIN) // 16 * 16))
  y0 = min(size[1] // 2 * 2 - 2, max(0, int(min(ys) - MARGIN) // 2 * 2))
  x1 = min(size[0] // 16 * 16, -(-int(max(xs) + MARGIN) // 16) * 16)
  y1 = min(size[1] // 2 * 2, -(-int(max(ys) + MARGIN) // 2) * 2)
  return x0, y0, max(16, x1 - x0), max(2, y1 - y0)


def place(side: str) -> tuple[float, float, float, float]:
  """x, y, width, height on the panel: the left window on its left, the right one as far from its right"""
  return OUTER if side == "left" else 1920.0 - OUTER - WIDE, TOP, WIDE, WIDE / ASPECT


# --- when it is there ---------------------------------------------------------------------------------------------------
@dataclass
class WindowView:
  """What stays from frame to frame."""
  side: str | None = None                # whose picture is there, or fades
  shown: float = 0.0
  until: float = -math.inf
  last: float | None = None

  def update(self, now: float, wanted: str | None, ready: bool, ends: bool = False) -> None:
    """wanted: the side the car goes to; ready: a new picture of self.side is there; ends: it goes without waiting for another flash"""
    dt = 0.0 if self.last is None else max(0.0, min(0.2, now - self.last))
    self.last = now
    if self.leaves(wanted):              # the other side's goes first: it must not be taken for this one's
      wanted, ready, self.until = None, False, -math.inf
    elif wanted is not None:
      if self.side != wanted:
        self.side, ready = wanted, False
      self.until = now + HOLD_S
    elif ends:
      self.until = -math.inf
    if ready and self.side is not None and now < self.until and (wanted is not None or self.shown > 0.0):   # none comes in after the signal
      self.shown = min(1.0, self.shown + dt / IN_S)
    else:                                # one that stands still goes soon: it must not be taken for what is there now
      self.shown = max(0.0, self.shown - dt / (OUT_S if ready else LOST_S))
    if self.shown <= 0.0 and now >= self.until:
      self.side = None

  def leaves(self, wanted: str | None) -> bool:
    """Whether the other side's is still there"""
    return wanted is not None and self.side not in (None, wanted) and self.shown > 0.0

  @property
  def looks(self) -> bool:
    """Whether pictures are needed"""
    return self.side is not None
