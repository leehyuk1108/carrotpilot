"""The custom cluster's drawn road (ClusterHudDisplayMode 3 and 5): where everything stands and in which colours. No raylib
here; cluster_road_draw.py draws it.

Seen from high behind the car, in true perspective: the horizon a quarter down the panel, the car small near the bottom,
several lanes beside it, and next to nothing but the lines on a black road: the rest of this cluster is always dark. That is
Eye, mode 3's, which never moves; Sight is mode 5's, which does (cluster_ffsd_camera.py). Each has a Look: how wide, how
bright and in which colours it is drawn. Places are modelV2's, metres ahead of the camera in the car and to its right; the screen is the 1920 x 480 panel's.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

try:
  import cluster_layout2 as L2
  from cluster_ffsd_camera import Pose
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_camera import Pose

CENTER_X, HORIZON_Y = 960.0, 112.0
EYE_M = 7.0                    # the eye over the road
EGO_BEHIND_M = 13.2            # and behind our rear bumper: our picture is one from 28 degrees above
EGO_Y = 370.0                  # where our rear bumper stands on the panel
FOCAL = (EGO_Y - HORIZON_Y) * EGO_BEHIND_M / EYE_M
REAR_M, FRONT_M = -3.2, 2.0    # our bumpers from the camera in the car
EYE_X = REAR_M - EGO_BEHIND_M
NEAR_M, FAR_M = -7.4, 130.0    # the road from under the panel's lower edge to where it is gone
LEFT, RIGHT = 604.0, 1316.0    # the middle of the panel, as ever
SIDE_FADE = 118.0
FADE_FROM_M = 26.0
FADE_STEPS = np.array((0.0, 0.2, 0.4, 0.6, 0.8, 1.0))
ROWS = 48

LINE_M = 0.11
LINE_MIN_PX = 1.15             # a far line does not get thinner, only fainter
DOUBLE_M = 0.30                # between the middles of a double line
DASH_M, DASH_PERIOD_M = 3.0, 8.0
PATH_HALF_M = 0.86
PATH_FROM_M = 1.2              # under our bonnet
PATH_MIN_M, PATH_MAX_M = 9.0, 95.0
PATH_STOP_M = 6.0              # so far before the road's end it begins to go
FALLBACK_HALF_M = 5.4
EDGE_OUT_M = 0.42              # the road goes on a little past its last line
OPEN_SIDE_M = 3.0              # where its end is not known it is gone after this much more
CAR_SCALE, EGO_SCALE = 0.95, 0.92


ROAD, ROAD_ALPHA = (16, 17, 20), 0.55
EDGE, EDGE_ALPHA = (128, 114, 98), 0.42            # the road's edge: a blurred band
KERB, KERB_ALPHA, KERB_M, KERB_MIN_PX = (168, 158, 146), 0.5, 0.14, 1.0       # and, where it is known, its kerb before that
PAINT = {"white": (238, 232, 222), "yellow": (238, 172, 40), "blue": (70, 140, 255)}
LINE_ALPHA, MARK_ALPHA = 0.95, 0.944
MARK_UNDER = 0.32              # as much of a mark shows through the way that we are going to drive
EDGE_ACROSS, EDGE_LIGHT = np.array([-0.35, 0.05, 0.45, 0.8, 1.5]), np.array([0.0, 0.62, 1.0, 0.55, 0.0])
CAR, LEAD = (190, 179, 164), (232, 222, 208)       # matt clay
# our way, by who drives it (cluster_layout3.way_kind): its color near us, far away, and how much of it there is
WAYS = {"engaged": (120, 214, 255, 74, 182, 255, 0.98), "lateral": (124, 240, 208, 56, 206, 172, 0.92), "manual": (255, 255, 255, 240, 243, 250, 0.96)}
WAY_FADE_S = 0.35
SHADOW = 0.75
POST, POST_WHITE, POST_PLAIN = (226, 72, 36), (255, 252, 244), (142, 138, 132)


LAMP, LAMP_RIM, LAMP_ALPHA, LAMP_UP_M = (255, 252, 246), (255, 232, 204), 0.95, 0.7       # as high as they are on our car, which hides the road there
LAMP_AT_M, LAMP_ASIDE_M, LAMP_IN_M, LAMP_AHEAD_M, LAMP_BACK_M = (1.55, 0.86), 1.3, 0.6, (2.6, 4.2), 0.4
LAMP_RINGS, LAMP_LIGHT = np.array([0.0, 0.2, 0.4, 0.6, 0.8, 1.0]), np.array([1.0, 0.96, 0.72, 0.36, 0.10, 0.0])


def clip(v, lo, hi):
  """np.clip, which takes three times as long for as few numbers as we have."""
  return np.minimum(np.maximum(v, lo), hi)


def smooth(v, lo: float, hi: float):
  t = clip((np.asarray(v, float) - lo) / (hi - lo), 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


@dataclass(frozen=True, slots=True)
class Look:
  """How the road is drawn. The defaults are mode 3's."""
  paint: dict
  line_alpha: float = LINE_ALPHA
  line_m: float = LINE_M
  thin: float = 1.0                          # how much of LINE_MIN_PX and the like a far line keeps
  dash_line_m: float = LINE_M
  dash_m: float = DASH_M
  dash_period_m: float = DASH_PERIOD_M
  fade_from_m: float = FADE_FROM_M
  fade_power: float = 1.7
  aside: tuple[float, float, float] | None = None      # beyond the first, m from the middle of our lane, lines get fainter:
  #                                                      at the second, m, the third is left
  kerb: tuple = KERB
  kerb_alpha: float = KERB_ALPHA
  kerb_m: float = KERB_M
  band_across: tuple = tuple(EDGE_OUT_M + EDGE_ACROSS)       # the blurred band beside the road's end
  band_light: tuple = tuple(EDGE_LIGHT)
  band_alpha: float = EDGE_ALPHA
  band_px: tuple[float, float] | None = None           # it goes where it is no wider than this
  path_half_m: float = PATH_HALF_M
  path_near_m: tuple[float, float] | None = None       # from one colour to the other between these; None: along all of it
  car: tuple = CAR
  lead: tuple = LEAD
  car_scale: float = CAR_SCALE
  ego_scale: float = EGO_SCALE


CUSTOM = Look(PAINT)
# mode 5's, as an FSD screen at night
FFSD = Look({"white": (214, 202, 186), "yellow": (224, 164, 22), "blue": (70, 140, 255)}, line_alpha=1.0, line_m=0.12, thin=0.8,
            dash_line_m=0.19, dash_m=4.0, dash_period_m=6.4, fade_from_m=40.0, fade_power=1.2,
            aside=(9.0, 18.0, 0.5),
            kerb=(72, 65, 58), kerb_alpha=1.0, kerb_m=0.10,
            band_across=(0.0, 0.12, 0.45, 0.9), band_light=(0.0, 1.0, 0.45, 0.0), band_alpha=EDGE_ALPHA * 0.4, band_px=(8.0, 24.0),
            path_half_m=0.75, path_near_m=(2.6, 8.0),
            car=(202, 184, 162), lead=(202, 184, 162), car_scale=0.90, ego_scale=0.90)


class Eye:
  """From where the road is seen, and in which part of the panel."""
  moves = False
  look = CUSTOM
  focal, center = FOCAL, CENTER_X
  left, right, side = LEFT, RIGHT, SIDE_FADE
  bumper = EGO_Y                # the row that our rear bumper stands on
  near = NEAR_M                 # the road under the panel's lower edge
  least = EYE_X + 4.0           # what is nearer than that is drawn there, below the panel
  soft = 0.8 / (FOCAL * EYE_M)  # 0.8 px along the road, times the distance squared

  def __init__(self) -> None:
    self.grid = self.spaced(self.near, FAR_M, ROWS)
    self.grid_fade = self.far_fade(self.grid)

  def far_fade(self, x):
    """Bright near the car, softly gone towards the horizon."""
    t = clip((np.asarray(x, float) - self.look.fade_from_m) / (FAR_M - self.look.fade_from_m), 0.0, 1.0)
    return (1.0 - t) ** self.look.fade_power

  def deep(self, x):
    """How far away the road x metres ahead is, along the way that we look."""
    return x - EYE_X

  def ahead(self, z):
    """The other way round."""
    return z + EYE_X

  def project(self, x, y, up=0.0) -> np.ndarray:
    """Metres ahead, right and up -> ... x 2 on the panel."""
    z = np.maximum(np.asarray(x, float) - EYE_X, 1.0)
    out = np.empty((*np.broadcast_shapes(z.shape, np.shape(y), np.shape(up)), 2))
    out[..., 0] = CENTER_X + FOCAL * np.asarray(y, float) / z
    out[..., 1] = HORIZON_Y + FOCAL * (EYE_M - np.asarray(up, float)) / z
    return out

  def metre(self, x):
    """How many pixels a metre is there."""
    return self.focal / np.maximum(self.deep(np.asarray(x, float)), 1.0)

  def side_fade(self, px):
    px = np.asarray(px, float)
    return smooth(np.minimum(px - self.left, self.right - px), 0.0, self.side)

  def spaced(self, a: float, b: float, n: int) -> np.ndarray:
    """n distances, closer together where the panel shows more of the road, further apart where it shows less."""
    t = np.linspace(0.0, 1.0, n)
    za, zb = self.deep(a) ** -0.7, self.deep(b) ** -0.7
    return self.ahead((za + (zb - za) * t) ** (-1.0 / 0.7))

  def along(self, a: np.ndarray, b: np.ndarray, n: int) -> np.ndarray:
    """len(a) x (n + 2): from a to b, evenly on the panel, with a soft end at either side."""
    a, b = a[:, None], b[:, None]
    t = np.linspace(0.0, 1.0, n)[None]
    za, zb = self.deep(a) ** -0.7, self.deep(b) ** -0.7
    k = self.soft
    return np.concatenate([a - k * self.deep(a) ** 2, self.ahead((za + (zb - za) * t) ** (-1.0 / 0.7)), b + k * self.deep(b) ** 2], axis=1)

  def matrix(self, x: float, y: float, right: float, ahead: float, scale: float, back: float = 0.0) -> tuple[float, ...]:
    """Row by row, a model's (right, up, ahead) to the panel, as a projection: what comes out is divided by its distance.
    back: the model's origin is this far ahead of where it is put (a car that comes towards us is put by its front)."""
    # its place: across = y + mz * right + mx * ahead, along = x + mz * ahead - mx * right
    s = scale
    z = (-right * s, 0.0, ahead * s, x - EYE_X - back * s * ahead)
    across = (ahead * s, 0.0, right * s, y - back * s * right)
    up = (0.0, s, 0.0, 0.0)
    px = tuple(CENTER_X * z[i] + FOCAL * across[i] for i in range(4))
    py = tuple(HORIZON_Y * z[i] + FOCAL * ((EYE_M if i == 3 else 0.0) - up[i]) for i in range(4))
    return (*px, *py, *(-0.5 * v for v in z), *z)


PANEL = Eye()
project, metre, side_fade, spaced, far_fade = PANEL.project, PANEL.metre, PANEL.side_fade, PANEL.spaced, PANEL.far_fade
GRID, GRID_FADE = PANEL.grid, PANEL.grid_fade

# --- the camera that moves ---------------------------------------------------------------------------------------------
PANEL_H = 480.0
SIGHT_FOCAL = 620.0
SIGHT_SIDE_FADE = 60.0         # more of the lanes beside us than in mode 3
EGO_LENGTH_M = 5.23 * FFSD.ego_scale
EGO_MIDDLE_M = REAR_M + EGO_LENGTH_M * 0.5       # our car's, from the camera in it
BUMPER_SCALE = 77.7                              # pixels a metre has at our rear bumper from behind, twice as many as in mode 3
TILT = math.radians(23.0)                        # the camera's own axis, from behind
LEVEL_PITCH = math.radians(36.0)                 # looking down more than this at our car, it begins to turn to that
LOOK_DOWN = math.radians(90.0)
DEEP_NEAR_M, DEEP_FAR_M = 1.5, 400.0             # what the depth buffer holds


def to_see(pose: Pose, bumper: float, x: float, row: float) -> float:
  """The distance (as Pose.ln) from which a camera that looks like that has the road x metres ahead on that row of the panel."""
  off = lens(pose.pitch)
  tilt, q = pose.pitch - off, (bumper - SIGHT_FOCAL * math.tan(off) - row) / SIGHT_FOCAL
  away = (x - REAR_M) * (math.sin(tilt) - q * math.cos(tilt)) / (math.sin(off) + q * math.cos(off))
  return math.log(max(1e-3, away * math.cos(off) * BUMPER_SCALE / SIGHT_FOCAL))


def lens(pitch: float) -> float:
  """How far below the lens's middle the target of a camera is that looks down like that."""
  return pitch - TILT if pitch <= LEVEL_PITCH else (LEVEL_PITCH - TILT) * (1.0 - float(smooth(pitch, LEVEL_PITCH, LOOK_DOWN)))


def pitch_for(bumper: float, horizon: float) -> float:
  """How far down a camera behind our car looks at our rear bumper, with that and the horizon on these rows of the panel."""
  return min(LEVEL_PITCH, TILT + math.atan((bumper - horizon) / SIGHT_FOCAL - math.tan(TILT)))


class Sight(Eye):
  """The road from a pose. From behind the camera's axis always points as far down, whatever it looks at; the further down that is
  the more it turns to it. That is our rear bumper, which is always on the same row, bumper."""
  moves = True
  look = FFSD
  focal, side = SIGHT_FOCAL, SIGHT_SIDE_FADE

  def __init__(self, pose: Pose, bumper: float) -> None:
    pitch, yaw = pose.pitch, pose.yaw
    off = lens(pitch)
    away = self.focal / BUMPER_SCALE * math.exp(pose.ln) / math.cos(off)
    tilt, flat = pitch - off, away * math.cos(pitch)
    ct, st, cy, sy = math.cos(tilt), math.sin(tilt), math.cos(yaw), math.sin(yaw)
    # ahead, right, up
    self.eye = (REAR_M - flat * cy, -flat * sy, away * math.sin(pitch))
    self.axis, self.rise, self.across = (cy * ct, sy * ct, -st), (cy * st, sy * st, ct), (-sy, cy, 0.0)
    self.row, self.bumper = bumper - self.focal * math.tan(off), bumper
    ex, ey, ez = self.eye
    self.start = -(self.axis[0] * ex + self.axis[1] * ey + self.axis[2] * ez)
    self.soft = 0.8 / (self.focal * ez)
    self.near = self._at_row(PANEL_H + 10.0)
    self.least = self.near - 2.0
    super().__init__()

  def _at_row(self, y: float) -> float:
    """How far ahead the road is on that row of the panel's middle."""
    lift = (self.row - y) / self.focal
    down = self.axis[2] + lift * self.rise[2]
    reach = self.eye[2] / max(1e-3, -down)
    return max(-30.0, self.eye[0] + reach * (self.axis[0] + lift * self.rise[0]))

  def deep(self, x):
    return self.start + self.axis[0] * x

  def ahead(self, z):
    return (z - self.start) / self.axis[0]

  def _seen(self, way, x, y, up):
    ex, ey, ez = self.eye
    return way[0] * (x - ex) + way[1] * (y - ey) + way[2] * (up - ez)

  def project(self, x, y, up=0.0) -> np.ndarray:
    x, y, up = np.asarray(x, float), np.asarray(y, float), np.asarray(up, float)
    k = self.focal / np.maximum(self._seen(self.axis, x, y, up), 1.0)
    out = np.empty((*np.broadcast_shapes(x.shape, y.shape, up.shape), 2))
    out[..., 0] = CENTER_X + k * self._seen(self.across, x, y, up)
    out[..., 1] = self.row - k * self._seen(self.rise, x, y, up)
    return out

  def ground(self, p: np.ndarray, way: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Places on the road, ... x 2, on the panel, and how far a metre that way moves them there."""
    ex, ey, ez = self.eye
    x, y = np.maximum(p[..., 0], self.least) - ex, p[..., 1] - ey
    (a0, a1, a2), (c0, c1, _c2), (r0, r1, r2) = self.axis, self.across, self.rise
    k = self.focal / np.maximum(a0 * x + a1 * y - a2 * ez, 1.0)
    u, v = k * (c0 * x + c1 * y), -k * (r0 * x + r1 * y - r2 * ez)
    wx, wy = way[..., 0], way[..., 1]
    lean = (a0 * wx + a1 * wy) * k / self.focal
    at, moved = np.empty(p.shape), np.empty(p.shape)
    at[..., 0], at[..., 1] = CENTER_X + u, self.row + v
    moved[..., 0], moved[..., 1] = k * (c0 * wx + c1 * wy) - u * lean, -k * (r0 * wx + r1 * wy) - v * lean
    return at, moved

  def matrix(self, x: float, y: float, right: float, ahead: float, scale: float, back: float = 0.0) -> tuple[float, ...]:
    """As Eye's, with a depth for the depth buffer."""
    place = (x - back * scale * ahead, y - back * scale * right, 0.0)

    def seen(way):       # of the model's right, up, ahead and origin
      return (scale * (way[1] * ahead - way[0] * right), scale * way[2], scale * (way[0] * ahead + way[1] * right), self._seen(way, *place))
    z, across, rise = seen(self.axis), seen(self.across), seen(self.rise)
    px = tuple(CENTER_X * z[i] + self.focal * across[i] for i in range(4))
    py = tuple(self.row * z[i] - self.focal * rise[i] for i in range(4))
    # rlgl's flat projection takes 0 .. -1 to the depth buffer's near .. far
    n, f = DEEP_NEAR_M, DEEP_FAR_M
    deep = [-f / (f - n) * v for v in z]
    deep[3] += f * n / (f - n)
    return (*px, *py, *deep, *z)


def steady(path: np.ndarray) -> np.ndarray:
  """The model's path up to where no car could follow it: when it means to stop, its last points jump metres to the side within one.
  (Our tightest turn, 6 m, is 0.17 rad a metre, and there the camera, far before the rear axle, itself goes up to 0.27 rad to the side.)
  As steadyPath in the web's pretty_model.js."""
  heading, last = 0.0, 0
  for i in range(1, len(path)):
    dx, dy = path[i] - path[last]
    far = math.hypot(dx, dy)
    if far < 0.5:
      continue
    now = math.atan2(dy, dx)
    if abs(now - heading) > (0.1 if last else 0.35) + 0.2 * far:
      return path[:last + 1] if last else path[:2]
    heading, last = now, i
  return path


def steady_way(points) -> Way:
  """The same of the model's points, as a line."""
  return Way(steady(np.array([(p.forward_m, p.lateral_m) for p in points], float)))


class Way:
  """A line along the road: its lateral at any distance, straight on after its end."""
  __slots__ = ("slope", "x", "y")

  def __init__(self, points) -> None:
    """points: the model's, or an n x 2 array"""
    if isinstance(points, np.ndarray):
      self.x, self.y = points[:, 0], points[:, 1]
    else:
      self.x = np.fromiter((p.forward_m for p in points), float, len(points))
      self.y = np.fromiter((p.lateral_m for p in points), float, len(points))
    near = max(0, len(points) - 5)
    span = self.x[-1] - self.x[near]
    self.slope = (self.y[-1] - self.y[near]) / span if span > 1.0 else 0.0

  def at(self, x) -> np.ndarray:
    x = np.asarray(x, float)
    return np.interp(x, self.x, self.y) + np.maximum(0.0, x - self.x[-1]) * self.slope

  def direction(self, x: float) -> float:
    return float(self.at(x + 4.0) - self.at(max(0.0, x - 4.0))) / (x + 4.0 - max(0.0, x - 4.0))


class Middle:
  """The middle of our lane as it is seen now, a point for every metre of the way (0 beside the camera), and the road's lines
  beside it: truly parallel, so that they keep their distance and what is level with something stays so in a bend."""
  __slots__ = ("bend", "head", "s", "x", "y")

  def __init__(self, p: np.ndarray) -> None:
    n = min(10, len(p) - 1)
    first, last = p[0] - p[1], p[-1] - p[-1 - n]
    p = np.concatenate([p[:1] + first / np.hypot(*first) * 25.0, p, p[-1:] + last / np.hypot(*last) * 90.0])     # straight on
    d = p[1:] - p[:-1]
    size = np.hypot(d[:, 0], d[:, 1])
    way = np.concatenate([[0.0], np.cumsum(size)])
    head = np.arctan2(d[:, 1], d[:, 0])
    self.s, self.x, self.y = way - np.interp(0.0, p[:, 0], way), p[:, 0], p[:, 1]
    self.head = np.concatenate([head[:1], (head[1:] + head[:-1]) * 0.5, head[-1:]])       # to the right
    self.bend = np.gradient(self.head, self.s)

  def beside(self, s: np.ndarray, off: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """x, y and how much is seen of the places off metres to the right of the way at s. Inside a bend that is tighter than
    that there is nothing."""
    head = np.interp(s, self.s, self.head)
    return (np.interp(s, self.s, self.x) - np.sin(head) * off, np.interp(s, self.s, self.y) + np.cos(head) * off,
            smooth(1.0 - np.interp(s, self.s, self.bend) * off, 0.05, 0.3))

  def along(self, s: np.ndarray, values: np.ndarray) -> np.ndarray:
    """What there is one of for each of the points it was made of, there."""
    return np.interp(s, self.s[1:-1], values)

  def side(self, off, grid: np.ndarray = GRID) -> np.ndarray:
    """The same as a lateral on the grid."""
    x, y, _seen = self.beside(grid, np.float64(off))
    return np.interp(grid, np.maximum.accumulate(x), y)


def road_sides(view, state, grid: np.ndarray = GRID) -> tuple[np.ndarray, np.ndarray, bool]:
  """The road's edges on the grid as the model has them, and whether they are seen (else it is a band around our way)."""
  if view.left_edge and view.right_edge:
    left, right = Way(view.left_edge).at(grid), Way(view.right_edge).at(grid)
    if (right - left).min() > 2.0:
      return left, right, True
  middle = view.path or state.model_path
  at = Way(middle).at(grid) if len(middle) >= 2 else np.zeros(ROWS)
  return at - FALLBACK_HALF_M, at + FALLBACK_HALF_M, False


def rgba(color, alpha) -> np.ndarray:
  alpha = np.asarray(alpha, float)
  out = np.empty((*alpha.shape, 4))
  out[..., :3] = color
  out[..., 3] = clip(alpha, 0.0, 1.0) * 255.0
  return out


def band(eye: Eye, ys: np.ndarray, color, alpha: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """Places across the road (ys, a row for each of the grid's) and their alpha: points and colours, faded at the panel's sides."""
  points = eye.project(eye.grid[:, None], ys)
  return points, rgba(color, alpha * eye.side_fade(points[..., 0]))


def surface(eye: Eye, a: np.ndarray, b: np.ndarray, color, alpha: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """The ground between two lines (R x 2 on the panel), with a corner wherever the fade at the panel's sides bends: near the car
  the road is wider than what is shown of it."""
  steps = eye.side * FADE_STEPS
  cols = np.concatenate([eye.left + steps, eye.right - steps[::-1]])[None]
  px = np.concatenate([a[:, :1], np.clip(cols, a[:, :1], b[:, :1]), b[:, :1]], axis=1)
  py = a[:, 1:] + (b[:, 1:] - a[:, 1:]) * ((px - a[:, :1]) / np.maximum(b[:, :1] - a[:, :1], 1e-6))       # a row need not be level
  return np.stack([px, py], axis=-1), rgba(color, alpha[:, None] * eye.side_fade(px))


LIGHT_ALPHA, LIGHT_HALF = 0.80, 0.44         # the light on a lane to be in, and how far to its sides it goes, lanes
LIGHT_REST, LIGHT_SWEEP_S = 0.30, 1.6        # what of it is always there, and how long the rest takes from beside our car to far ahead
LIGHT_FRONT, LIGHT_TAIL = 0.16, 0.72         # of a sweep: how it comes up, and how long it goes on behind
LIGHT_ACROSS = LIGHT_HALF * np.concatenate([[-1.0], np.linspace(-0.92, 0.92, 14), [1.0]])       # as many for the fade at the field's sides
LIGHT_SOFT = np.concatenate([[0.0], np.ones(14), [0.0]])


def light_sweep(x: np.ndarray, now: float) -> np.ndarray:
  """How bright the light on a lane is that far ahead at that time: one wave after the other runs ahead of us, as fast near as far
  to the eye."""
  since = (now / LIGHT_SWEEP_S - np.log1p(np.maximum(x + 3.0, 0.0) / 14.0) / math.log1p(110.0 / 14.0)) % 1.0
  wave = np.maximum(smooth(since, 1.0 - LIGHT_FRONT, 1.0), clip(1.0 - since / LIGHT_TAIL, 0.0, 1.0) ** 1.6)
  return LIGHT_REST + (1.0 - LIGHT_REST) * wave


def light_along(x: np.ndarray, now: float) -> np.ndarray:
  """How much of the light on a lane there is that far ahead: from beside our car on, less far away."""
  return LIGHT_ALPHA * light_sweep(x, now) * clip((x + 3.0) / 9.0, 0.0, 1.0) ** 1.3 * (1.0 - 0.75 * clip((x - 20.0) / 75.0, 0.0, 1.0)) * (1.0 - smooth(x, 88.0, 118.0))


SOFT = np.array([0.0, 1.0, 1.0, 0.0])


def ribbon(eye: Eye, x: np.ndarray, y: np.ndarray, color: np.ndarray, alpha: np.ndarray, width: float | None = None,
           least: float = LINE_MIN_PX) -> tuple[np.ndarray, np.ndarray]:
  """Lines of paint through L x R places, each with its colour (L x 3) and alpha (L x R): L x R x 4 points and colours."""
  p, wide = eye.project(x, y), eye.metre(x)
  d = np.empty_like(p)
  d[:, 1:-1], d[:, 0], d[:, -1] = p[:, 2:] - p[:, :-2], p[:, 1] - p[:, 0], p[:, -1] - p[:, -2]
  lean = np.sqrt(1.0 + (d[..., 0] / np.where(np.abs(d[..., 1]) < 1e-3, 1e-3, d[..., 1])) ** 2)
  lean = np.minimum(lean, 8.0)
  # as wide as it is on the road, seen from its side; never thinner than a pixel or so
  width = eye.look.line_m if width is None else width
  half = np.maximum(width * wide, eye.look.thin * (least + np.minimum(0.6, wide / 60.0)) * lean) * 0.5
  inner, outer = np.maximum(half - 0.25 * lean, 0.1), half + 0.75 * lean
  half_field = (eye.right - eye.left) * 0.5
  gone = np.abs(p[..., 0] - CENTER_X) > half_field
  for step in (1, -1) if gone.any() else ():                 # a run that leaves the field ends right at its side
    i, k = np.nonzero(gone & ~np.roll(gone, -step, axis=1))
    i, k = i[(k + step >= 0) & (k + step < x.shape[1])], k[(k + step >= 0) & (k + step < x.shape[1])]
    last, way = p[i, k + step], p[i, k] - p[i, k + step]
    p[i, k] = last + way * ((CENTER_X + np.sign(p[i, k, 0] - CENTER_X) * half_field - last[:, 0]) / way[:, 0])[:, None]
  points = np.empty((*x.shape, 4, 2))
  points[..., 0] = p[..., 0, None] + np.stack([-outer, -inner, inner, outer], axis=-1)
  points[..., 1] = p[..., 1, None]
  colors = np.empty((*x.shape, 4, 4))
  colors[..., :3] = color[:, None, None]
  seen = alpha * eye.far_fade(x) * 255.0
  seen[:, 0] = seen[:, -1] = 0.0
  colors[..., 3] = seen[..., None] * SOFT * eye.side_fade(points[..., 0])
  return points, colors


def cut_up(eye: Eye, runs: list[tuple[float, float, float]]) -> list[tuple[np.ndarray, np.ndarray]]:
  """Runs of paint (from, to, how much of it is seen) -> [(L x R distances, L)], the long ones and the short ones apart."""
  runs = np.array([(max(a, eye.near), min(b, FAR_M), seen) for a, b, seen in runs], float).reshape(-1, 3)
  length = runs[:, 1] - runs[:, 0]
  out = []
  for wanted, n in ((length > 24.0, 34), ((length <= 24.0) & (length > 4.0), 10), ((length <= 4.0) & (length > 0.15), 4)):
    if wanted.any():
      a, b, seen = runs[wanted].T
      out.append((eye.along(a, b, n), seen))
  return out


def aside(eye: Eye, off: np.ndarray) -> np.ndarray:
  """How bright a line is that far to the side of the middle of our lane, on mode 5's road."""
  near, far, left = eye.look.aside
  return 1.0 - (1.0 - left) * np.clip((np.abs(off) - near) / (far - near), 0.0, 1.0)


def road_lines(eye: Eye, middle: Middle, strands: list[tuple], solid: list, dashed: list, shape=None) -> list[tuple[np.ndarray, np.ndarray]]:
  """All lines beside our lane's middle. strands: metres to its right, whether dashed, colour, alpha, and what else shape needs of
  it; solid and dashed: where there is paint on the ones and on the others (cut_up); shape: None when all of them run beside it all
  along, else what makes of (the strands, L x R places along the road, K x 1 x 1 metres, alphas, colours) the metres and alphas there."""
  out = []
  for dashes, runs in ((False, solid), (True, dashed)):
    mine = [strand for strand in strands if strand[1] == dashes and strand[3] > 0.004]
    if not mine:
      continue
    off, alpha = np.array([strand[0] for strand in mine])[:, None, None], np.array([strand[3] for strand in mine])[:, None, None]
    color = np.array([strand[2] for strand in mine], float)
    for s, seen in runs:
      at, left = (off, alpha) if shape is None else shape(mine, s, off, alpha, color)
      x, y, there = middle.beside(s, at)
      size = (-1, s.shape[1])
      level = (there * left * seen[:, None]).reshape(size)
      out.append(ribbon(eye, x.reshape(size), y.reshape(size), np.repeat(color, len(s), axis=0), level))
  return out


def beyond(eye: Eye, x: np.ndarray, points: np.ndarray, alpha: np.ndarray) -> np.ndarray:
  """The colours of the blurred band outside of the road's end, at its places across (the last axis)."""
  look = eye.look
  if look.band_px is not None:
    alpha = alpha * smooth(look.band_across[-1] * eye.metre(x), *look.band_px)
  return rgba(EDGE, alpha * look.band_alpha * eye.far_fade(x) * np.array(look.band_light) * eye.side_fade(points[..., 0]))


def road_edges(eye: Eye, middle: Middle, edges: list[tuple[float, float, float]], s: np.ndarray | None = None,
               share: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
  """The blurred bands just outside of the road's last lines: metres to the right of our middle, which side of it, alpha; the
  first and the last may be one for each place along the road. s: L x R, how far along the road, and how much is seen there;
  without it all of the grid."""
  off, out, alpha = (np.array(v)[..., None] if np.ndim(v[0]) else np.array(v)[:, None, None] for v in zip(*edges, strict=True))
  if share is not None:
    alpha = alpha * share[..., None]
  x, y, seen = middle.beside(eye.grid[:, None] if s is None else s[..., None], off + out * np.array(eye.look.band_across))
  points = eye.project(x, y)
  return points, beyond(eye, x, points, alpha * seen)


def kerbs(eye: Eye, middle: Middle, s: np.ndarray, off: np.ndarray, out: np.ndarray, alpha: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
  """The road's ends where they are known, L of them at the distances s (L or 1 x R): metres to the right of our middle (L x R),
  which side of it (L), alpha (L x R). The blurred bands begin right behind a thin line, which is fainter than any paint."""
  out = out[:, None, None]
  x, y, seen = middle.beside(s, off)
  line = ribbon(eye, x, y, np.array([eye.look.kerb] * len(off), float), alpha * eye.look.kerb_alpha * seen, eye.look.kerb_m, KERB_MIN_PX)
  x, y, seen = middle.beside(s[..., None], off[..., None] + out * np.array(eye.look.band_across))
  points = eye.project(x, y)
  return [(points, beyond(eye, x, points, alpha[..., None] * seen)), line]


# --- roads that go off to a side ---------------------------------------------------------------------------------------
SIDE_COLS = np.linspace(0.0, 1.0, 9)


def normals(p: np.ndarray) -> np.ndarray:
  """L x R x 2 lines on the ground -> to their right as they run (x ahead, y to the right), 1 m long."""
  step = np.diff(p, axis=1)
  d = np.empty_like(p)
  d[:, 1:-1] = step[:, 1:] + step[:, :-1]
  d[:, 0], d[:, -1] = 1.5 * step[:, 0] - 0.5 * step[:, 1], 1.5 * step[:, -1] - 0.5 * step[:, -2]       # as it bends there
  return np.stack([-d[..., 1], d[..., 0]], axis=-1) / np.maximum(np.hypot(d[..., 0], d[..., 1]), 1e-6)[..., None]


def on_ground(eye: Eye, p: np.ndarray) -> np.ndarray:
  return eye.project(np.maximum(p[..., 0], eye.least), p[..., 1])


def stroke(eye: Eye, p: np.ndarray, color, alpha: np.ndarray, width: float, least: float) -> tuple[np.ndarray, np.ndarray]:
  """As ribbon, for lines that run anywhere: L x R x 2 on the ground."""
  mid, wide = on_ground(eye, p), eye.metre(p[..., 0])
  aside = normals(p) * (width * 0.5)
  d = np.empty_like(mid)
  d[:, 1:-1], d[:, 0], d[:, -1] = mid[:, 2:] - mid[:, :-2], mid[:, 1] - mid[:, 0], mid[:, -1] - mid[:, -2]
  across = np.stack([-d[..., 1], d[..., 0]], axis=-1) / np.maximum(np.hypot(d[..., 0], d[..., 1]), 1e-6)[..., None]
  least = eye.look.thin * (least + np.minimum(0.6, wide / 60.0))
  half = np.maximum(np.abs(((on_ground(eye, p + aside) - on_ground(eye, p - aside)) * across).sum(axis=-1)), least) * 0.5
  inner, outer = np.maximum(half - 0.25, 0.1), half + 0.75
  points = mid[..., None, :] + across[..., None, :] * np.stack([-outer, -inner, inner, outer], axis=-1)[..., None]
  return points, rgba(color, (alpha * eye.far_fade(p[..., 0]))[..., None] * SOFT * eye.side_fade(points[..., 0]))


def ground_kerbs(eye: Eye, p: np.ndarray, out: np.ndarray, alpha: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
  """As kerbs, along L x R x 2 on the ground. out: on which side the road is not, 1 to the right as the line runs (L)."""
  off = p[..., None, :] + (normals(p) * out[:, None, None])[..., None, :] * np.array(eye.look.band_across)[:, None]
  points = on_ground(eye, off)
  return [(points, beyond(eye, off[..., 0], points, alpha[..., None])),
          stroke(eye, p, eye.look.kerb, alpha * eye.look.kerb_alpha, eye.look.kerb_m, KERB_MIN_PX)]


def ground_between(eye: Eye, near: np.ndarray, far: np.ndarray, alpha: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """The ground between two lines of as many points, R x 2."""
  p = near[:, None] + (far - near)[:, None] * SIDE_COLS[:, None]
  points = on_ground(eye, p)
  return points, rgba(ROAD, alpha[:, None] * ROAD_ALPHA * eye.far_fade(p[..., 0]) * eye.side_fade(points[..., 0]))


def dash_runs(travel: float) -> list[tuple[float, float, float]]:
  """The dashes of every dashed line, side by side: they only follow the way driven, wherever the real ones are."""
  first = math.floor((NEAR_M + travel - DASH_M) / DASH_PERIOD_M)
  last = math.ceil((FAR_M + travel) / DASH_PERIOD_M)
  return [(k * DASH_PERIOD_M - travel, k * DASH_PERIOD_M - travel + DASH_M, 1.0) for k in range(first, last)]


def way_left(along: np.ndarray) -> np.ndarray:
  """How much of our way is seen that far along it, 0..1: it goes from our bonnet on, clear there and nothing at its end."""
  return (1.0 - smooth(along, 0.05, 1.0)) ** 0.8


class WayPaint:
  """WAYS, on its way from one to the next when somebody else drives."""

  def __init__(self) -> None:
    self.last: float | None = None
    self.paint = np.array(WAYS["engaged"])

  def update(self, kind: str, now: float) -> np.ndarray:
    dt = 1.0 if self.last is None else now - self.last
    self.last = now
    k = 1.0 - math.exp(-3.0 * dt / WAY_FADE_S) if 0.0 <= dt < 1.0 else 1.0
    self.paint = self.paint + (np.array(WAYS[kind]) - self.paint) * k
    return self.paint


def path_strip(eye: Eye, way: Way, end: float, opacity: float, stop: tuple[float, float] | None = None, paint=WAYS["engaged"]) -> tuple[np.ndarray, np.ndarray]:
  """The way we are going to drive: a band half a lane wide that dissolves at its end. stop: (where the road ends before that, how
  much of that is seen)."""
  last = end if stop is None or stop[1] < 1.0 else max(PATH_FROM_M + 1.0, min(end, stop[0]))
  look = eye.look
  xs = eye.spaced(PATH_FROM_M, last, 26)
  k = eye.metre(xs)
  half = np.maximum(look.path_half_m, 2.2 / k)
  soft = 0.9 / k
  ys = way.at(xs)[:, None] + np.stack([-half - soft, -half, half, half + soft], axis=1)
  along = (xs - PATH_FROM_M) / (end - PATH_FROM_M)
  alpha = opacity * paint[6] * way_left(along) * smooth(xs, PATH_FROM_M - 0.1, PATH_FROM_M + 1.0)
  if stop is not None:
    alpha *= 1.0 - stop[1] * smooth(xs, stop[0] - PATH_STOP_M, stop[0])
  points = eye.project(xs[:, None], ys)
  colors = rgba(paint[:3], alpha[:, None] * np.array([0.0, 1.0, 1.0, 0.0]) * eye.side_fade(points[..., 0]))
  far = smooth(along, 0.1, 0.9) if look.path_near_m is None else smooth(xs, *look.path_near_m)
  colors[..., :3] += (np.array(paint[3:6]) - np.array(paint[:3])) * far[:, None, None]
  return points, colors


# --- road users ------------------------------------------------------------------------------------------------------
def car_place(forward: float, lateral: float) -> float:
  """How far ahead of the camera a road user's near end is drawn. forward is measured from our front bumper by the radar; in
  the next lane, where layout 2 draws a car of the blind spots beside us at about 0, it goes on to beside our rear end."""
  straight = forward + FRONT_M
  beside = np.interp(forward, [-4.5, 0.5, 7.0], [REAR_M - 5.2, REAR_M, 7.0 + FRONT_M]) if forward < 7.0 else straight
  k = float(smooth(abs(lateral), 1.7, 2.6))
  return straight + (float(beside) - straight) * k


def car_direction(car, lines: list[Way]) -> tuple[float, float]:
  """(right, ahead) of where it drives, of length 1. cluster_layout2 gives its angle for its own squeezed scene, up to 30
  degrees; past that the road's line next to it says it."""
  if abs(car.heading_deg) < L2.HEADING_MAX_DEG - 0.1:
    right = -math.tan(math.radians(car.heading_deg)) * L2.Z_SCALE
    if car.oncoming:
      right = -right
  elif lines:
    near = min(lines, key=lambda way: abs(float(way.at(car.forward_m)) - car.lateral_m))
    right = near.direction(car.forward_m) * (-1.0 if car.oncoming else 1.0)
  else:
    right = 0.0
  ahead = -1.0 if car.oncoming else 1.0
  size = math.hypot(right, ahead)
  return right / size, ahead / size


@lru_cache(maxsize=1)
def rounded_box() -> np.ndarray:
  a = np.linspace(0.0, 2.0 * math.pi, 25)
  c, s = np.cos(a), np.sin(a)
  return np.stack([np.sign(c) * np.abs(c) ** 0.55, np.sign(s) * np.abs(s) ** 0.55], axis=1)


def shadow_rings(eye: Eye, cars: list, strength: float, color=(0, 0, 0), grow: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
  """Soft shadows (or light) on the road under road users, each (x and y of its middle, right, ahead, half its width, half its
  length, alpha)."""
  unit, ring = rounded_box(), np.array([0.0, 0.72, 0.9, 1.08, 1.3])
  level = np.array([1.0, 1.0, 0.62, 0.22, 0.0]) if grow <= 1.0 else np.array([1.0, 0.72, 0.42, 0.16, 0.0])
  v = np.array(cars, float)
  across = v[:, None, None, 4] * unit[None, None, :, 0] * ring[None, :, None] * grow
  along = v[:, None, None, 5] * unit[None, None, :, 1] * ring[None, :, None] * (1.0 + (grow - 1.0) * 0.5)
  right, ahead = v[:, None, None, 2], v[:, None, None, 3]
  y = v[:, None, None, 1] + along * right + across * ahead
  x = v[:, None, None, 0] + along * ahead - across * right
  points = eye.project(np.maximum(x, eye.least), y)
  alpha = strength * v[:, None, None, 6] * level[None, :, None] * np.ones(points.shape[:-1])
  return points, rgba(color, alpha * eye.side_fade(points[..., 0]))


@lru_cache(maxsize=4)
def foot_blob() -> tuple[np.ndarray, np.ndarray]:
  """A post's shadow around its foot: triangles in metres (ahead, right) and how dark each corner is."""
  a = np.linspace(0.0, 2.0 * math.pi, 9)
  rim = np.stack([np.sin(a), np.cos(a)], axis=1)
  tri = np.stack([np.zeros((8, 2)), rim[:-1] * (0.42, 0.24), rim[1:] * (0.42, 0.24)], axis=1).reshape(-1, 2)
  return tri + (0.0, 0.05), np.tile([1.0, 0.0, 0.0], 8)


def post_shadows(eye: Eye, place: np.ndarray, alpha: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  tri, dark = foot_blob()
  at = place[:, None] + tri
  return eye.project(at[..., 0], at[..., 1]).reshape(-1, 2), rgba((0, 0, 0), alpha[:, None] * dark * SHADOW).reshape(-1, 4)


@lru_cache(maxsize=4)
def beam_field(lamps: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """The light in front of our headlamps: ahead, right, and how bright."""
  reach, strength = (22.0, 0.60) if lamps < 3 else (36.0, 0.72)
  t = np.linspace(0.0, 1.0, 9) ** 1.4
  r = 0.15 + reach * t
  angle = np.radians(np.array([-16.0, -9.0, -2.0, 6.0, 13.0, 20.0]))
  level = np.array([0.0, 0.42, 0.85, 1.0, 0.5, 0.0])
  side = np.array([-1.0, 1.0])[:, None, None]
  x = FRONT_M - 0.7 + r[None, :, None] * np.cos(angle)
  y = side * (0.66 + r[None, :, None] * np.sin(angle) + 0.12 * level)
  return x + np.zeros_like(y), y, strength * ((1.0 - t) ** 2.6)[None, :, None] * level * np.ones(y.shape)


@lru_cache(maxsize=4)
def lamp_field(lamps: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """The light at our front corners, for each side rings around the lamp: ahead, right, and how bright."""
  ahead = LAMP_AHEAD_M[0 if lamps < 3 else 1]
  a = np.linspace(0.0, 2.0 * math.pi, 25)
  c, s = np.cos(a), np.sin(a)
  ring = LAMP_RINGS[:, None]
  x = LAMP_AT_M[0] + ring * c * np.where(c > 0.0, ahead, LAMP_BACK_M)
  y = LAMP_AT_M[1] + ring * s * np.where(s > 0.0, LAMP_ASIDE_M, LAMP_IN_M)
  level = np.repeat(LAMP_LIGHT[:, None], len(a), axis=1) * LAMP_ALPHA
  side = np.array([-1.0, 1.0])[:, None, None]
  return np.stack([x, x]), y * side, np.stack([level, level])


def corner_lights(eye: Eye, lamps: int) -> tuple[np.ndarray, np.ndarray]:
  x, y, alpha = lamp_field(lamps)
  colors = rgba(LAMP, alpha)
  colors[..., :3] += (np.array(LAMP_RIM, float) - np.array(LAMP, float)) * LAMP_RINGS[:, None, None]
  return eye.project(x, y, LAMP_UP_M), colors


def beams(eye: Eye, lamps: int) -> tuple[np.ndarray, np.ndarray]:
  x, y, alpha = beam_field(lamps)
  return eye.project(x, y), rgba((255, 247, 232), alpha)


# --- posts -----------------------------------------------------------------------------------------------------------
POST_M = 0.10
# up a post, 0 its foot, 1 its top: the bands' edges lie on two rows of the same place, one of each colour
POST_ROWS = np.array([0.0, 0.40, 0.40, 0.55, 0.55, 0.68, 0.68, 0.83, 0.83, 0.97, 1.0])
POST_BANDS = np.array([0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 0], bool)
POST_ACROSS = np.array([-1.0, -1.0, -0.1, 1.0, 1.0])     # the outer two are its soft sides
POST_LIGHT = np.array([0.78, 0.78, 1.12, 0.60, 0.60])


def post_order(eye: Eye, marks) -> tuple[np.ndarray, np.ndarray]:
  """(n x 2 places ahead and to the right, how much of each is seen)"""
  posts = marks.posts
  place = marks.now.seen(posts.world + posts.off)
  px = eye.project(place[:, 0], place[:, 1])[:, 0]
  alpha = marks.amount * posts.shown * eye.side_fade(px) * eye.far_fade(place[:, 0]) ** 0.6 * (place[:, 0] > eye.near)
  return place, alpha


def post_shapes(eye: Eye, place: np.ndarray, height: np.ndarray, striped: np.ndarray, alpha: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """n x R x C: round posts, lit from the left, with soft sides."""
  k = eye.metre(place[:, 0])
  half = np.maximum(POST_M * k, 2.0) * 0.5
  foot = eye.project(place[:, 0], place[:, 1])
  top = eye.project(place[:, 0], place[:, 1], height)
  n = len(place)
  points = np.empty((n, len(POST_ROWS), len(POST_ACROSS), 2))
  off = half[:, None] * POST_ACROSS
  off[:, 0] -= 0.7
  off[:, -1] += 0.7
  narrow = np.where(POST_ROWS == 1.0, 0.55, 1.0)                 # a rounded top
  points[..., 0] = foot[:, None, None, 0] + ((top - foot)[:, 0, None] * POST_ROWS)[..., None] + off[:, None, :] * narrow[None, :, None]
  points[..., 1] = foot[:, None, None, 1] + ((top - foot)[:, 1, None] * POST_ROWS)[..., None]
  body = np.where(striped[:, None], np.array([POST]), np.array([POST_PLAIN])).astype(float)
  white = np.array(POST_WHITE, float)
  rows = np.where((POST_BANDS[None] & striped[:, None])[..., None], white, body[:, None])
  colors = np.empty((*points.shape[:-1], 4))
  colors[..., :3] = np.minimum(255.0, rows[:, :, None] * POST_LIGHT[:, None])
  colors[..., 3] = alpha[:, None, None] * 255.0
  colors[:, :, [0, -1], 3] = 0.0
  return points, colors


# --- small boxes -----------------------------------------------------------------------------------------------------
@lru_cache(maxsize=128)
def rounded(w: float, h: float, r: float) -> tuple[np.ndarray, np.ndarray]:
  """The triangles of a box with round corners around 0, 0, and the alpha of their corners: its edge is soft."""
  r = min(r, w * 0.5, h * 0.5)
  a = np.radians(np.arange(0.0, 90.1, 22.5))
  turn = np.concatenate([a + k * math.pi / 2.0 for k in range(4)])
  way = np.stack([np.cos(turn), np.sin(turn)], axis=1)
  corner = np.repeat(np.array([[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]]), len(a), axis=0) * (w * 0.5 - r, h * 0.5 - r)
  n = len(turn)
  inside, outside = corner + way * max(0.0, r - 0.5), corner + way * (r + 0.5)
  points = np.concatenate([np.zeros((1, 2)), inside, outside])
  k, after = np.arange(n), (np.arange(n) + 1) % n
  tri = np.concatenate([np.stack([np.zeros(n, int), 1 + k, 1 + after], axis=1).reshape(-1),
                        np.stack([1 + k, 1 + after, 1 + n + after, 1 + k, 1 + n + after, 1 + n + k], axis=1).reshape(-1)])
  return points[tri], (tri <= n).astype(float)


def box(cx: float, cy: float, w: float, h: float, r: float, color, alpha: float) -> tuple[np.ndarray, np.ndarray]:
  points, soft = rounded(round(w, 1), round(h, 1), round(r, 1))
  return points + (cx, cy), rgba(color, soft * alpha)


# --- the traffic light -----------------------------------------------------------------------------------------------
SIGNAL_UP_M = 5.2
SIGNAL_W_M, SIGNAL_MIN_PX, SIGNAL_MAX_PX = 2.9, 54.0, 80.0
LAMPS = ((255, 58, 48), (255, 190, 40), (44, 226, 118))


def signal_box(eye: Eye, x: float, y: float, top: float, aside: float) -> tuple[float, float, float]:
  """(middle x, middle y, width) of the light on the panel, always facing us. top: what the turn pill leaves; aside: half the
  width of what hangs under the pill, which the light stands clear of."""
  width = float(np.clip(SIGNAL_W_M * float(eye.metre(x)), SIGNAL_MIN_PX, SIGNAL_MAX_PX))
  px, py = eye.project(x, y, SIGNAL_UP_M)
  if aside > 0.0:
    px = max(float(px), CENTER_X + aside + width * 0.5 + 12.0)
  return float(np.clip(px, LEFT + 70.0, RIGHT - 70.0)), max(float(py), top + width * 0.2), width
