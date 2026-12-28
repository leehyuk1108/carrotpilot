"""The window beside the driver on the side of the turn signal, on the external HUD (ClusterHudBlinkerWindow): where in the comma's driver
camera picture each front window is (ClusterHudWindowArea, set in the web), and where and when its picture stands on the panel.

A window is four corners in the camera's picture, 0..1 of its width and height, in the order top left, top right, bottom right, bottom left.
What is shown takes in all four, without the wide lens's bending and stretching: as a camera turned to that window sees it (Sight). The
comma's looks back, so the car's left is on the right of its picture; what one sees is not mirrored: as if one turned the head there. Drawing
only: nothing here says that the lane beside is free.

The web's server reads this too: nothing but the standard library.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from typing import NamedTuple

ON_PARAM, AREA_PARAM = "ClusterHudBlinkerWindow", "ClusterHudWindowArea"
MODES = (2, 3, 4, 5)                     # ClusterHudDisplayMode with a place for it
SIDES = ("left", "right")
# where the front doors' windows are for a comma in the middle of the windshield, by the size of the camera's picture (comma 4, comma 3X)
DEFAULT_AREA = {
  (1344, 760): {"left": ((0.753, 0.321), (0.920, 0.345), (0.964, 0.711), (0.771, 0.542)),
                "right": ((0.089, 0.345), (0.318, 0.297), (0.292, 0.516), (0.074, 0.684))},
  (1928, 1208): {"left": ((0.727, 0.287), (0.918, 0.312), (0.941, 0.617), (0.747, 0.478)),
                 "right": ((0.100, 0.312), (0.329, 0.287), (0.296, 0.461), (0.102, 0.617))},
}
SMALLEST = 0.03                          # of the picture's width and height: less is no window
MARGIN = 6                               # px around it that are read too
WIDE_TAN, SHAPES = 1.2, (0.7, 2.2)       # the most it takes in to a side, 50 degrees; its least and greatest width to its height
# The comma's wide lens is a fisheye: a point at an angle a from its axis (rad) is focal * a * (1 - bend * a^2) px from the middle. Measured on
# the comma 4 from two drives of the Traverse, by how what is outside moves while the car turns at the gyro's rate: 451 px, half the error of the
# 425 px pinhole in common/transformations/camera.py. The driver's camera has the same circle of light. The comma 3X's by that circle's size.
LENSES = {(1344, 760): (451.0, 0.028), (1928, 1208): (590.0, 0.028)}

# On the panel, 1920 x 480. Between the speed and the car, where only the road is drawn; the limit sign needs its place there.
TOP, BOTTOM = 84.0, 464.0
PLACES = {2: (512.0, 365.0), 3: (470.0, 430.0)}   # by layout: px from the panel's edge, and its greatest width
BESIDE_SIGN = 640.0
RADIUS = 26.0
FADE_S, HOLD_S, SLIDE = 0.2, 0.6, 24.0   # it stays so long after the signal, which may only be between two flashes; px it comes in from
STALE_S = 0.5                            # a picture this old is not shown
MOVE_TAU_S = 0.12

open_video = None                        # tools/jetlink/hud_window.py puts its receiver here: only a Jetson decodes the camera's recording


# --- where the windows are ---------------------------------------------------------------------------------------------
def valid_corners(corners) -> bool:
  """Four corners in the picture that are not all in one place"""
  try:
    points = [(float(x), float(y)) for x, y in corners]
  except (TypeError, ValueError):
    return False
  if len(points) != 4 or not all(math.isfinite(v) and 0.0 <= v <= 1.0 for p in points for v in p):
    return False
  xs, ys = zip(*points, strict=True)
  return max(xs) - min(xs) >= SMALLEST and max(ys) - min(ys) >= SMALLEST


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
  """A camera with an ordinary lens, turned about the upright from the comma's to the window: straight lines are straight, upright ones
  stand, and nothing is wider than it is. What it takes in, as tangents: right of and below its middle."""
  turn: float
  left: float
  top: float
  wide: float
  high: float

  @property
  def aspect(self) -> float:
    return self.wide / self.high

  def at(self, across: float, down: float, size) -> tuple[float, float]:
    """The pixel of the camera's picture for a point of this one (0..1). The panel's shader does the same (cluster_window_draw.py)."""
    focal, bend = lens_of(size)
    x, y, sin, cos = self.left + across * self.wide, self.top + down * self.high, math.sin(self.turn), math.cos(self.turn)
    right, ahead = x * cos + sin, cos - x * sin
    out = max(math.hypot(right, y), 1e-9)
    angle = math.atan2(out, ahead)
    scale = focal * angle * (1.0 - bend * angle * angle) / out
    return size[0] * 0.5 + right * scale, size[1] * 0.5 + y * scale


def sight(corners, size) -> Sight:
  """The camera that takes in all of the four corners, and no more than its picture's shape asks for"""
  rays = [ray(x, y, size) for x, y in corners]
  sides = [math.atan2(x, z) for x, _, z in rays]
  turn = (min(sides) + max(sides)) * 0.5
  across = max(0.02, min(WIDE_TAN, max(math.tan(min(1.5, abs(side - turn))) for side in sides)))
  downs = [max(-WIDE_TAN, min(WIDE_TAN, y / max(0.05, z * math.cos(turn) + x * math.sin(turn)))) for x, y, z in rays]
  top, bottom = min(downs), max(downs)
  wide, high = across * 2.0, max(0.04, bottom - top)
  if wide < high * SHAPES[0]:
    wide = high * SHAPES[0]
  elif wide > high * SHAPES[1]:
    high = wide / SHAPES[1]
  return Sight(turn, -wide * 0.5, (top + bottom - high) * 0.5, wide, high)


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


def place(side: str, aspect: float, layout: int, sign: float = 0.0) -> tuple[float, float, float, float]:
  """x, y, width, height on the panel: the left window on its left, the right one as far from its right. sign: 0..1, the limit sign is there"""
  outer, widest = PLACES[layout]
  high = min(BOTTOM - TOP, widest / aspect)
  wide = high * aspect
  if side == "left" and layout != 2:
    outer += (BESIDE_SIGN - outer) * sign
  return outer if side == "left" else 1920.0 - outer - wide, (TOP + BOTTOM - high) * 0.5, wide, high


# --- when it is there ---------------------------------------------------------------------------------------------------
@dataclass
class WindowView:
  """What stays from frame to frame."""
  side: str | None = None                # whose picture is there, or fades
  shown: float = 0.0
  sign: float = 0.0
  danger: float = 0.0                    # somebody is in the blind spot there
  until: float = -math.inf
  last: float | None = None

  def update(self, now: float, wanted: str | None, ready: bool, sign: bool = False, danger: bool = False, ends: bool = False) -> None:
    """wanted: the side the car goes to; ready: a new picture of self.side is there; ends: it goes without waiting for another flash"""
    dt = 0.0 if self.last is None else max(0.0, min(0.2, now - self.last))
    self.last = now
    if wanted is not None:
      if self.side != wanted:            # the other side's goes at once: it must not be taken for this one's
        self.side, self.shown, self.danger = wanted, 0.0, 0.0
        self.sign = float(sign)
        ready = False
      self.until = now + HOLD_S
    elif ends:
      self.until = -math.inf
    if not ready:                        # one that stands still must not be taken for what is there now
      self.shown = 0.0
    elif self.side is not None and now < self.until and (wanted is not None or self.shown > 0.0):   # none comes in after the signal
      self.shown = min(1.0, self.shown + dt / FADE_S)
    else:
      self.shown = max(0.0, self.shown - dt / FADE_S)
    self.danger = max(0.0, min(1.0, self.danger + (dt if danger else -dt) / FADE_S))
    self.sign += (float(sign) - self.sign) * (1.0 - math.exp(-dt / MOVE_TAU_S))
    if self.shown <= 0.0 and now >= self.until:
      self.side = None

  @property
  def looks(self) -> bool:
    """Whether pictures are needed"""
    return self.side is not None
