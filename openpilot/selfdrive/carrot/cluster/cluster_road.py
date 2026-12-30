"""The HLV cluster's road (ClusterHudDisplayMode 5): where everything stands and in which colours. No raylib here; cluster_ffsd_draw.py
draws it.

In true perspective, and next to nothing but the lines on a black road: the rest of this cluster is always dark. Eye is a place that it is
seen from, Sight one that moves (cluster_ffsd_camera.py). A Look says how wide, how bright and in which colours it is drawn. Places are
modelV2's, metres ahead of the camera in the car and to its right; the screen is the 1920 x 480 panel's.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from functools import lru_cache

import numpy as np

try:
  from cluster_ffsd_camera import Pose, mix
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_camera import Pose, mix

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
ROWS = 48

LINE_M = 0.11
LINE_MIN_PX = 1.15             # a far line does not get thinner, only fainter
DOUBLE_M = 0.30                # between the middles of a double line
DASH_M, DASH_PERIOD_M = 3.0, 8.0
PATH_HALF_M = 0.86
PATH_MIN_M, PATH_MAX_M = 9.0, 95.0
PATH_STOP_M = 6.0              # so far before the road's end it begins to go
EDGE_OUT_M = 0.42              # the road goes on a little past its last line
CAR_SCALE, EGO_SCALE = 0.95, 0.92


EDGE, EDGE_ALPHA = (128, 114, 98), 0.42            # the road's edge: a blurred band
KERB, KERB_ALPHA, KERB_M, KERB_MIN_PX = (168, 158, 146), 0.5, 0.14, 1.0       # and, where it is known, its kerb before that
PAINT = {"white": (238, 232, 222), "yellow": (238, 172, 40), "blue": (70, 140, 255)}
LINE_ALPHA, MARK_ALPHA = 0.95, 0.944
MARK_UNDER = 0.32              # as much of a mark shows through the way that we are going to drive
EDGE_ACROSS, EDGE_LIGHT = np.array([-0.35, 0.05, 0.45, 0.8, 1.5]), np.array([0.0, 0.62, 1.0, 0.55, 0.0])
CAR, LEAD = (190, 179, 164), (232, 222, 208)       # matt clay
# our way, by who drives it (cluster_layout3.way_kind): its color near us, far away, and how much of it there is
WAYS = {"engaged": (78, 168, 232, 46, 140, 218, 0.92), "lateral": (124, 240, 208, 56, 206, 172, 0.92), "manual": (255, 255, 255, 240, 243, 250, 0.96)}
WAY_FADE_S = 0.35
SHADOW = 0.75
POST, POST_WHITE, POST_PLAIN = (226, 72, 36), (255, 252, 244), (142, 138, 132)


def clip(v, lo, hi):
  """np.clip, which takes three times as long for as few numbers as we have."""
  return np.minimum(np.maximum(v, lo), hi)


def smooth(v, lo: float, hi: float):
  t = clip((np.asarray(v, float) - lo) / (hi - lo), 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


@dataclass(frozen=True, slots=True)
class Look:
  """How the road is drawn."""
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
# as an FSD screen at night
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


# --- the camera that moves ---------------------------------------------------------------------------------------------
PANEL_H = 480.0
SIGHT_FOCAL = 620.0
SIGHT_LEFT, SIGHT_RIGHT = 470.0, 1450.0        # as wide as there is room between the speed and the next turn
SIGHT_SIDE_FADE = 130.0        # and lines go out slowly there: nothing is to look cut off
EGO_LENGTH_M = 5.23 * FFSD.ego_scale
EGO_MIDDLE_M = REAR_M + EGO_LENGTH_M * 0.5       # our car's, from the camera in it
BUMPER_SCALE = 77.7                              # pixels a metre has at our rear bumper from behind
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


def stand(pose: Pose, bumper: float) -> tuple[tuple[float, float, float], ...]:
  """Where a camera stands, ahead, right and up, which way it looks, which way is up and which right on its picture; and the row of its middle."""
  pitch, yaw = pose.pitch, pose.yaw
  off = lens(pitch) if pose.off is None else pose.off
  away = SIGHT_FOCAL / BUMPER_SCALE * math.exp(pose.ln) / math.cos(off)
  tilt, flat = pitch - off, away * math.cos(pitch)
  ct, st, cy, sy = math.cos(tilt), math.sin(tilt), math.cos(yaw), math.sin(yaw)
  return ((REAR_M - flat * cy, -flat * sy, away * math.sin(pitch)), (cy * ct, sy * ct, -st), (cy * st, sy * st, ct), (-sy, cy, 0.0),
          bumper - SIGHT_FOCAL * math.tan(off))


def spare(pose: Pose, bumper: float, corners: np.ndarray, top: float, side: float) -> float:
  """How many pixels there are left around these places (n x 3) up to that row at the top and so far from the sides of the field."""
  eye, axis, rise, across, row = stand(pose, bumper)
  seen = (corners - eye) @ np.array((axis, across, rise)).T
  k = SIGHT_FOCAL / np.maximum(seen[:, 0], 1.0)
  x, y = CENTER_X + k * seen[:, 1], row - k * seen[:, 2]
  return float(min(x.min() - SIGHT_LEFT - side, SIGHT_RIGHT - side - x.max(), y.min() - top))


def upright(pose: Pose, over: Pose, t: float) -> Pose:
  """From a pose to one that has an off of its own."""
  off = lens(pose.pitch)
  return replace(mix(pose, over, t), off=off + ((over.off or 0.0) - off) * t)


class Sight(Eye):
  """The road from a pose. From behind the camera's axis always points as far down, whatever it looks at; the further down that is
  the more it turns to it. That is our rear bumper, which is always on the same row, bumper."""
  moves = True
  look = FFSD
  focal, left, right, side = SIGHT_FOCAL, SIGHT_LEFT, SIGHT_RIGHT, SIGHT_SIDE_FADE

  def __init__(self, pose: Pose, bumper: float) -> None:
    self.eye, self.axis, self.rise, self.across, self.row = stand(pose, bumper)
    self.bumper = bumper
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


def rgba(color, alpha) -> np.ndarray:
  alpha = np.asarray(alpha, float)
  out = np.empty((*alpha.shape, 4))
  out[..., :3] = color
  out[..., 3] = clip(alpha, 0.0, 1.0) * 255.0
  return out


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


def aside(eye: Eye, off: np.ndarray) -> np.ndarray:
  """How bright a line is that far to the side of the middle of our lane, on mode 5's road."""
  near, far, left = eye.look.aside
  return 1.0 - (1.0 - left) * np.clip((np.abs(off) - near) / (far - near), 0.0, 1.0)


def beyond(eye: Eye, x: np.ndarray, points: np.ndarray, alpha: np.ndarray) -> np.ndarray:
  """The colours of the blurred band outside of the road's end, at its places across (the last axis)."""
  look = eye.look
  if look.band_px is not None:
    alpha = alpha * smooth(look.band_across[-1] * eye.metre(x), *look.band_px)
  return rgba(EDGE, alpha * look.band_alpha * eye.far_fade(x) * np.array(look.band_light) * eye.side_fade(points[..., 0]))


# --- roads that go off to a side ---------------------------------------------------------------------------------------


def on_ground(eye: Eye, p: np.ndarray) -> np.ndarray:
  return eye.project(np.maximum(p[..., 0], eye.least), p[..., 1])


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


# --- road users ------------------------------------------------------------------------------------------------------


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
