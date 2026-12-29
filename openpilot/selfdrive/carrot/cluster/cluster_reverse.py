"""HUD layout 3 while reversing: the car from above with what parking needs around it, pure logic.

In R the driving layout (road scene, set speed, speed bar, follow distance, navigation, music) gives way to this screen
and comes back when the car leaves R; the speed, the status row, turn signals, blind spots, auto hold and alerts stay.
In the middle the car from above, front up, with the way its rear will go at the steering wheel's angle and, when the
rear parking sensors are heard (cluster_rear_park), one line around its rear: faint and wide where nothing is near,
bent in towards the bumper where an object is, its colour running along it with the distance (asked for 12-23: like a
Tesla with ultrasonic sensors, not separate bars). The nearest object's distance is under it. On the left under the
speed the gear and, only when they are on, an open door and the parking brake; on the right the steering wheel.

Everything here is free of raylib so it can be tested on a Mac; cluster_reverse_draw.py does the drawing. The pictures:
ego_top_traverse.png is the user's car from the My Traverse Next app, ego_top_car.png the top view of
tools/vehicle_sheets/car_truck.webp, steeringwheel.png an SF Symbol (tools/export_sf_symbol.swift).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

try:
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  from cluster_models import ClusterUiState, HudRearPark
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster.cluster_models import ClusterUiState, HudRearPark

Color = tuple[int, int, int, int]
Point = tuple[float, float]
Strip = tuple[list[Point], list[Point], list[Color], list[Color]]   # two edges and their colours


@dataclass(frozen=True)
class TopCar:
  picture: str
  length_m: float
  half_width_m: float       # without the mirrors
  wheelbase_m: float
  rear_overhang_m: float    # rear axle to bumper
  steer_ratio: float


TRAVERSE = TopCar("ego_top_traverse.png", 5.23, 1.00, 3.07, 1.18, 17.9)
CAR = TopCar("ego_top_car.png", 4.70, 0.92, 2.75, 1.05, 15.0)

REVERSE_AFTER_S = 0.25      # in R this long: from P to D the lever only passes through it
REVERSE_S = 0.4
MOVE_S = 1.1                # the same where the road stays (display mode 5): its camera goes up over the car meanwhile
MOVE_X, MOVE_Y = 44.0, 26.0 # what is beside the road goes out to the right, or down, by so much, and what takes its place comes in from there
DRIVING_OUT, REVERSE_IN = 0.55, 0.35   # of it: the driving layout is out by the first, this screen comes in from the second
# the car, front up (px)
CAR_CX, CAR_TOP, CAR_LEN = L3.DESIGN_W * 0.5, 16.0, 256.0
BUMPER_Y = CAR_TOP + CAR_LEN
CAR_TINT: Color = (232, 236, 244, 255)      # a studio-white picture, a little dimmer and cooler for the dark screen
# the ground around it, lit softly, so the car does not float on black
GROUND_CY, GROUND_RX, GROUND_RY = 236.0, 430.0, 300.0
GROUND_STOPS = ((0.0, (58, 72, 96, 200)), (0.45, (40, 50, 68, 130)), (1.0, (20, 26, 38, 0)))

# a car in a blind spot: the light beside the rear half of the car, as strong as the driving layout's wash (view.bsd_*)
SIDE_CY, SIDE_X, SIDE_RX, SIDE_RY = 186.0, 50.0, 150.0, 118.0
SIDE_STOPS = ((0.0, (255, 152, 0, 190)), (0.4, (255, 122, 0, 84)), (1.0, (255, 110, 0, 0)))

# where the rear goes: the paths of the rear bumper's corners
GUIDE_M, GUIDE_POINTS = 2.6, 13
GUIDE_COLOR: Color = (140, 184, 255, 255)
GUIDE_ALPHA, GUIDE_FILL_ALPHA = 0.75, 0.13
GUIDE_W = 3.0
STEER_MAX_DEG = 620.0
STEER_FOLLOW_S = 0.06
STRAIGHT_DEG = 5.0          # the wheel this close to its middle reads "straight"

# the rear parking sensors' line. The message and the Traverse's own cluster have four zones side by side, counted from
# the right, but in the 237 readings with something near (12-22 to 12-24) 4 was never lit, not even against a wall
# with 1 to 3 all at one level. Drawn as four the left end was always empty, so the owner chose three for now
# (2026-12-26): 1 the right, 2 the centre, 3 and 4 the left. If 4 turns out to be sent (b1_remote logs the zones after
# each reverse), four is the truer picture. The car sends the nearest object's distance and each zone's level, which
# changes at 30, 60 and 100 cm; nothing came beyond 200 cm.
ZONES_LEFT_TO_RIGHT = ((3, 2), (1,), (0,))  # indices into HudRearPark.zones
LEVEL_CM = (22.0, 45.0, 80.0, 130.0)        # where a zone other than the nearest is drawn, by its level 1..4
CLEAR_CM = 200.0                            # where the line lies with nothing in a zone
LINE_CY = BUMPER_Y - 44.0                   # the ellipses' centre, inside the car's rear
LINE_NEAR, LINE_FAR = (68.0, 58.0), (178.0, 160.0)   # their x and y radius at 0 cm and at CLEAR_CM
REACH_POWER = 0.7                           # < 1: the last half metre gets more of the room
LINE_FROM, LINE_TO = 176.0, 4.0             # degrees, 90 straight behind
ZONE_DEG = 57.0                             # from one zone's middle to the next
ZONE_HOLD = 0.15                            # of it, on each side of a middle, at the zone's own reach
END_DEG = 22.0                              # the line fades out over this much at both ends
LINE_POINTS = 44
LINE_SMOOTH = 3                             # points to each side its reach is averaged over, twice: no corners
LINE_W = 7.0
GLOW, GLOW_PX = 0.36, 38.0                  # the light beyond the line, where the object is
LINE_FADE_S = 0.2
LINE_FOLLOW_S = 0.08                        # the line follows the readings (about 10 a second) with this time constant
LINE_COLORS: tuple[tuple[float, Color], ...] = ((30.0, L3.DANGER), (45.0, L3.SHIFT_ORANGE), (80.0, L3.CAUTION_FILL),
                                                (125.0, L3.WHITE), (180.0, L3.WHITE), (CLEAR_CM, (255, 255, 255, 60)))
VALUE_CY, VALUE_SIZE, UNIT_SIZE, UNIT_GAP = 435.0, 78.0, 34.0, 8.0

# left, under the speed: the gear, then the warnings
GEARS = "PRND"
GEAR_CY, GEAR_STEP, GEAR_SIZE = 292.0, 66.0, 34.0
GEAR_PILL_W, GEAR_PILL_H, GEAR_PILL_R = 54.0, 48.0, 14.0
GEAR_INK: Color = (10, 14, 22, 255)
WARN_CY, WARN_STEP, WARN_H, WARN_SIZE, WARN_PAD, WARN_DOT = 362.0, 54.0, 44.0, 25.0, 20.0, 10.0
# right: the steering wheel, where the music is while driving
WHEEL_CX, WHEEL_CY, WHEEL_D = L3.MUSIC_CX, 224.0, 168.0
STRAIGHT, LEFT, RIGHT, DOOR, BRAKE = "핸들 똑바로", "왼쪽", "오른쪽", "문 열림", "주차 브레이크"
CODEPOINTS = frozenset(map(ord, STRAIGHT + LEFT + RIGHT + DOOR + BRAKE + "°"))   # in the fonts from the start: adding
#                                                                                 a glyph rebuilds the font, a hitch
WHEEL_SIDE_SIZE, WHEEL_DEG_SIZE, WHEEL_TEXT_CY, WHEEL_TEXT_GAP = 30.0, 44.0, 358.0, 12.0


@dataclass(frozen=True)
class ReverseView:
  progress: float = 0.0                  # 0 the driving layout, 1 this screen
  rear: HudRearPark | None = None        # the last reading while it fades out
  rear_alpha: float = 0.0
  zones: tuple[float, ...] = ()          # left to right: how far out the line is, 0..1 (reach)
  steer_deg: float | None = None
  shown: bool = False                    # whether it is on its way to this screen, or there

  @property
  def driving(self) -> float:
    return driving_share(self.progress)

  @property
  def alpha(self) -> float:
    return screen_share(self.progress)


class ReverseAnimator:
  def __init__(self) -> None:
    self._last: float | None = None
    self._progress = 0.0
    self._r_since: float | None = None
    self._rear: HudRearPark | None = None
    self._rear_alpha = 0.0
    self._zones = CLEAR
    self._steer: float | None = None

  def update(self, state: ClusterUiState, now: float, seconds: float = REVERSE_S) -> ReverseView:
    dt = 0.0 if self._last is None else min(L3.MAX_DT_S, max(0.0, now - self._last))
    self._last = now
    if not reversing(state):
      self._r_since = None
    elif self._r_since is None:
      self._r_since = now
    shown = self._r_since is not None and now - self._r_since >= REVERSE_AFTER_S
    step = min(dt, now - self._r_since - REVERSE_AFTER_S) if shown else dt   # the wait is not part of the change
    self._progress = L2.approach(self._progress, 1.0 if shown else 0.0, step, seconds)
    if state.rear_park is not None:
      self._rear = state.rear_park
    self._rear_alpha = L2.approach(self._rear_alpha, 1.0 if state.rear_park is not None else 0.0, dt, LINE_FADE_S)
    if self._rear_alpha <= 0.0:
      self._rear = None
    self._zones = tuple(follow(at, to, dt, LINE_FOLLOW_S, 0.002) for at, to in
                        zip(self._zones, zone_reach(self._rear), strict=True))
    angle = state.steering_angle_deg
    if angle is None or not math.isfinite(angle):
      self._steer = None
    else:
      angle = max(-STEER_MAX_DEG, min(STEER_MAX_DEG, float(angle)))
      self._steer = angle if self._steer is None else follow(self._steer, angle, dt, STEER_FOLLOW_S, 0.2)
    return ReverseView(self._progress, self._rear, self._rear_alpha, self._zones, self._steer, shown)


def reversing(state: ClusterUiState) -> bool:
  return state.rear_park is not None or L2.gear_letter(state.gear_text) == "R"


def gear_slot(state: ClusterUiState) -> str:
  """The gear to light in GEARS: the car's own, also while this screen fades out after R; none while it is unknown."""
  letter = L2.gear_letter(state.gear_text)
  if letter in ("", "U"):
    return ""
  return letter if letter in ("P", "R", "N") else "D"   # D, S, L, M, B, E or the step (1 to 8)


def top_car(state: ClusterUiState) -> TopCar:
  return TRAVERSE if state.ego_model == "traverse" else CAR


def smoothstep(t: float) -> float:
  return t * t * (3.0 - 2.0 * t)


def driving_share(progress: float) -> float:
  """The driving layout's opacity while a screen (this one, or cluster_sport's) takes its place."""
  return 1.0 - smoothstep(min(1.0, progress / DRIVING_OUT))


def screen_share(progress: float) -> float:
  """And that screen's."""
  return smoothstep(max(0.0, (progress - REVERSE_IN) / (1.0 - REVERSE_IN)))


def follow(at: float, to: float, dt: float, seconds: float, snap: float) -> float:
  at += (to - at) * (1.0 - math.exp(-dt / seconds))
  return to if abs(to - at) < snap else at


# --- the sensors' line -------------------------------------------------------------------------------------------------
def reach(cm: float) -> float:
  """How far out from the bumper a distance is drawn, 0..1."""
  return max(0.0, min(1.0, cm / CLEAR_CM)) ** REACH_POWER


CLEAR = (1.0,) * len(ZONES_LEFT_TO_RIGHT)   # nothing in any zone


def zone_reach(rear: HudRearPark | None) -> tuple[float, ...]:
  """Each zone's reach, left to right on the screen. The distance the car sends is the nearest object's, so the zones
  at the nearest level are drawn at it and the others at the middle of their own level."""
  if rear is None:
    return CLEAR
  levels = [min((rear.zones[i] for i in places if rear.zones[i]), default=0) for places in ZONES_LEFT_TO_RIGHT]
  nearest = min((z for z in levels if z), default=0)
  cm = [LEVEL_CM[z - 1] if z else CLEAR_CM for z in levels]
  if rear.distance_m is not None:
    cm = [rear.distance_m * 100.0 if z and z == nearest else c for z, c in zip(levels, cm, strict=True)]
  return tuple(reach(c) for c in cm)


def line_color(at: float) -> Color:
  if at <= reach(LINE_COLORS[0][0]):
    return LINE_COLORS[0][1]
  for (cm0, c0), (cm1, c1) in zip(LINE_COLORS, LINE_COLORS[1:], strict=False):
    r0, r1 = reach(cm0), reach(cm1)
    if at <= r1:
      t = (at - r0) / (r1 - r0)
      return tuple(round(p + (q - p) * t) for p, q in zip(c0, c1, strict=True))
  return LINE_COLORS[-1][1]


def normals(points: list[Point]) -> list[Point]:
  """The unit normal at each point of a line, to its right walking along it."""
  last = len(points) - 1
  out = []
  for i in range(last + 1):
    (x0, y0), (x1, y1) = points[max(0, i - 1)], points[min(last, i + 1)]
    length = math.hypot(x1 - x0, y1 - y0) or 1.0
    out.append(((y0 - y1) / length, (x1 - x0) / length))
  return out


def stroke(points: list[Point], ways: list[Point], colors: list[Color], bands) -> list[Strip]:
  """Bands along a line: bands are its edges (px along the ways, share of the line's opacity)."""
  edges = [([(x + wx * off, y + wy * off) for (x, y), (wx, wy) in zip(points, ways, strict=True)],
            [L3.with_alpha(c, share) for c in colors]) for off, share in bands]
  return [(p0, p1, c0, c1) for (p0, c0), (p1, c1) in zip(edges, edges[1:], strict=False)]


def soft_edges(width: float):
  half, soft = width * 0.5, L3.AA_PX * 0.5
  return (-half - soft, 0.0), (-half + soft, 1.0), (half - soft, 1.0), (half + soft, 0.0)


def _averaged(values: list[float], reach_n: int) -> list[float]:
  last = len(values) - 1
  return [sum(values[max(0, min(last, k))] for k in range(i - reach_n, i + reach_n + 1)) / (2 * reach_n + 1)
          for i in range(last + 1)]


@lru_cache(maxsize=8)
def sensor_line(zones: tuple[float, ...]) -> tuple[list[Point], list[Point], list[Point], list[Color]]:
  """The line around the car's rear from left to right: its points, their normals, the ways straight out from the car
  and the colours. Each zone's reach holds around its middle and eases into the next one's, so it is one smooth curve;
  past the outer zones' middles it keeps theirs and fades out. Smoothing the curve pulls a lone near zone outwards; its
  colour stays that of the zone's own distance, the same as the number's."""
  first = 90.0 + ZONE_DEG * (len(zones) - 1) * 0.5
  turns = [LINE_FROM + (LINE_TO - LINE_FROM) * i / LINE_POINTS for i in range(LINE_POINTS + 1)]
  outs = []
  for turn in turns:
    at = max(0.0, min(len(zones) - 1.0, (first - turn) / ZONE_DEG))
    left = min(int(at), len(zones) - 2)
    step = max(0.0, min(1.0, (at - left - ZONE_HOLD) / (1.0 - 2.0 * ZONE_HOLD)))
    outs.append(zones[left] + (zones[left + 1] - zones[left]) * smoothstep(step))
  smooth = _averaged(_averaged(outs, LINE_SMOOTH), LINE_SMOOTH)
  points, away, colors = [], [], []
  for turn, own, out in zip(turns, outs, smooth, strict=True):
    rx, ry = (n + (f - n) * out for n, f in zip(LINE_NEAR, LINE_FAR, strict=True))
    c, d = math.cos(math.radians(turn)), math.sin(math.radians(turn))
    points.append((CAR_CX + rx * c, LINE_CY + ry * d))
    away.append((c, d))
    end = max(0.0, min(1.0, (LINE_FROM - turn) / END_DEG, (turn - LINE_TO) / END_DEG))
    colors.append(L3.with_alpha(line_color(min(own, out)), smoothstep(end)))
  return points, normals(points), away, colors


@lru_cache(maxsize=8)
def sensor_strips(zones: tuple[float, ...], alpha: float) -> list[Strip]:
  points, across, away, colors = sensor_line(zones)
  colors = [L3.with_alpha(c, alpha) for c in colors]
  return (stroke(points, away, colors, ((0.0, GLOW), (GLOW_PX * 0.4, GLOW * 0.36), (GLOW_PX, 0.0)))
          + stroke(points, across, colors, soft_edges(LINE_W)))


def distance_text(rear: HudRearPark, is_metric: bool = True) -> tuple[str, str] | None:
  if rear.distance_m is None:
    return None
  if is_metric:
    return str(L3.round_half_up(rear.distance_m * 100.0)), "cm"
  return str(L3.round_half_up(rear.distance_m / 0.0254)), "in"


def distance_color(rear: HudRearPark) -> Color:
  return L3.WHITE if rear.distance_m is None else (*line_color(reach(min(180.0, rear.distance_m * 100.0)))[:3], 255)


# --- the steering ------------------------------------------------------------------------------------------------------
@lru_cache(maxsize=8)
def guide_lines(steer_deg: float, car: TopCar) -> tuple[list[Point], list[Point]]:
  """The left and right rear corners' paths over the next GUIDE_M metres backwards with the wheel held at steer_deg
  (left +), in px: the car turns about a point on its rear axle's line."""
  scale = CAR_LEN / car.length_m
  axle_y = BUMPER_Y - car.rear_overhang_m * scale
  curvature = math.tan(math.radians(steer_deg / car.steer_ratio)) / car.wheelbase_m
  sides = []
  for side in (1.0, -1.0):
    line = []
    for i in range(GUIDE_POINTS + 1):
      s = GUIDE_M * i / GUIDE_POINTS
      yaw = -curvature * s     # backwards with the wheel to the left the nose swings right
      # the rear axle's middle goes back along the arc, the corner around it (x forward, y left, metres)
      back = s if abs(curvature) < 1e-5 else -math.sin(yaw) / curvature
      left = 0.0 if abs(curvature) < 1e-5 else (1.0 - math.cos(yaw)) / curvature
      px, py = -car.rear_overhang_m, side * car.half_width_m
      x = -back + px * math.cos(yaw) - py * math.sin(yaw)
      y = left + px * math.sin(yaw) + py * math.cos(yaw)
      line.append((CAR_CX - y * scale, axle_y - x * scale))
    sides.append(line)
  return sides[0], sides[1]


@lru_cache(maxsize=8)
def guide_strips(steer_deg: float, car: TopCar, alpha: float) -> list[Strip]:
  left, right = guide_lines(steer_deg, car)
  fades = [alpha * (1.0 - smoothstep(i / GUIDE_POINTS)) for i in range(GUIDE_POINTS + 1)]
  fill, colors = ([L3.with_alpha(GUIDE_COLOR, share * f) for f in fades] for share in (GUIDE_FILL_ALPHA, GUIDE_ALPHA))
  return [(left, right, fill, fill), *(strip for line in (left, right)
                                       for strip in stroke(line, normals(line), colors, soft_edges(GUIDE_W)))]


def on_road(px, car_length_m: float) -> tuple[np.ndarray, np.ndarray]:
  """How far ahead of the car's rear end, and to its right, places on this screen (... x 2 px) are, for a car that long."""
  px = np.asarray(px, float)
  metre = car_length_m / CAR_LEN
  return (BUMPER_Y - px[..., 1]) * metre, (px[..., 0] - CAR_CX) * metre


def steering_text(steer_deg: float) -> tuple[str, str]:
  """(which way, how far) the steering wheel is turned."""
  if abs(steer_deg) < STRAIGHT_DEG:
    return STRAIGHT, ""
  return (LEFT if steer_deg > 0.0 else RIGHT), f"{L3.round_half_up(abs(steer_deg))}°"


def warnings(state: ClusterUiState) -> list[str]:
  return [text for on, text in ((state.door_open, DOOR), (state.parking_brake, BRAKE)) if on]
