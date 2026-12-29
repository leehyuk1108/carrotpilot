"""ClusterHudDisplayMode 4: the custom cluster (layout 3) over the comma's camera picture, with cluster_ar's road drawn in it.

A mixin of the renderer beside cluster_layout3_draw. The picture and all that is drawn on the road take the place of
layout 3's scene, its side lights for the blind spots and its lane-change curtain; the rest stays as it is there.
"""
from __future__ import annotations

from dataclasses import replace
from functools import lru_cache
import math
import time

import numpy as np
import pyray as rl

try:
  import cluster_ar as AR
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  import cluster_map as MAP
  import cluster_reverse as RV
  from cluster_ar import S, X, ArRoad, smoothstep
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_ar as AR
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_map as MAP
  from openpilot.selfdrive.carrot.cluster import cluster_reverse as RV
  from openpilot.selfdrive.carrot.cluster.cluster_ar import S, X, ArRoad, smoothstep

W, H = L3.DESIGN_W, L3.PANEL_H
GREEN, ICE = (48, 209, 140), (190, 215, 240)
AMBER, ORANGE, RED, WHITE = (255, 166, 38), (255, 150, 30), (255, 64, 58), (255, 255, 255)
HORIZON_Y = 176.0        # where the road's vanishing point stands on the panel
MAX_VERTICES = 30000
FADE_S = 0.5             # the picture coming over the drawn scene, and going
FADE_STALE_S = 0.2       # and going because it stands still
ROUTE_STALE_S = 7.0      # the way on comes every 2 s (tools/jetlink/hud_map.py)
TOLD_S = 1.0             # what the car does is taken from mode 5's words for no longer than this
GUIDED_S, THERE_S = 3.0, 2.0       # the map does not go for less than this without guidance, or without a known place
TURN_FROM_M = 120.0      # the arrows at a turn
MAP_CX, MAP_CY = 1650.0, (340.0, 356.0)     # the car on the map: alone, and under a turn that stands bare
MAP_RISE, MAP_TOP, MAP_FADE = (345.0, 215.0), (78.0, 208.0), (40.0, 24.0)   # likewise how high it goes, where it begins and is all there
MAP_EYE_M = 170.0                  # the map is seen from this far behind the car
MAP_ROAD = (206, 216, 232)
MAP_ROUTE = (92, 170, 255)
MUSIC_Y, MUSIC_COVER, MUSIC_GAP = 412.0, 46.0, 14.0    # the song in one line under the map
MUSIC_TITLE, MUSIC_ARTIST, MUSIC_TEXT_W = 26.0, 20.0, 300.0

PICTURE_VERTEX = """
attribute vec3 vertexPosition;
attribute vec2 vertexTexCoord;
attribute vec4 vertexColor;
varying vec2 fragTexCoord;
varying vec4 fragColor;
uniform mat4 mvp;
void main() {
    fragTexCoord = vertexTexCoord;
    fragColor = vertexColor;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
"""
# BT.601, limited range, as the comma's encoder writes it. At night the dark parts are raised.
PICTURE_FRAGMENT = """
#ifdef GL_ES
precision mediump float;
#endif
varying vec2 fragTexCoord;
varying vec4 fragColor;
uniform sampler2D texture0;
uniform sampler2D texture1;
uniform sampler2D texture2;
uniform vec2 night;
void main() {
    float y = 1.164383 * (texture2D(texture0, fragTexCoord).r - 0.062745);
    float u = texture2D(texture1, fragTexCoord).r - 0.501961;
    float v = texture2D(texture2, fragTexCoord).r - 0.501961;
    vec3 rgb = clamp(vec3(y + 1.596027 * v, y - 0.391762 * u - 0.812968 * v, y + 2.017232 * u), 0.0, 1.0);
    rgb = clamp((pow(rgb, vec3(night.x)) - 0.02) * night.y, 0.0, 1.0);
    gl_FragColor = vec4(rgb * 0.94, fragColor.a);
}
"""


def mix(a, b, t: float) -> tuple[int, int, int]:
  t = max(0.0, min(1.0, t))
  return tuple(int(p + (q - p) * t) for p, q in zip(a[:3], b[:3], strict=True))


def rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
  cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
  return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                   [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                   [-sp, sr * cp, cr * cp]])


class View:
  """From the road to the panel through the camera, which fills the panel's whole width."""

  def __init__(self, rpy, focal: float, width: int, height: int, lift: float = 0.0) -> None:
    view = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])
    self.m = np.array([[focal, 0.0, width / 2], [0.0, focal, height / 2], [0.0, 0.0, 1.0]]) @ view @ rotation(*rpy)
    self.rows = self.m.tolist()
    ahead = self.m @ np.array([1.0, 0.0, 0.0])
    self.u0, self.v0 = float(ahead[0] / ahead[2]), float(ahead[1] / ahead[2])
    slack = height * 0.05          # for Steady
    self.k = max(W * 0.5 / max(1.0, min(self.u0, width - self.u0)), HORIZON_Y / max(1.0, self.v0 - slack),
                 (H - HORIZON_Y) / max(1.0, height - self.v0 - slack)) * 1.003
    self.focal, self.size, self.lift = focal, (width, height), lift

  def picture(self) -> tuple[float, float, float, float]:
    """Where the whole picture lies on the panel. lift takes the car's nodding out of it."""
    return (W * 0.5 - self.u0 * self.k, HORIZON_Y - (self.v0 + self.lift) * self.k, self.size[0] * self.k, self.size[1] * self.k)

  def points(self, x, y, z) -> np.ndarray:
    """... x 2 panel coordinates; x is at least a few metres ahead."""
    x, y, z = np.asarray(x, float), np.asarray(y, float), np.asarray(z, float)
    across, down, deep = (a * x + b * y + c * z for a, b, c in self.rows)
    deep = np.maximum(deep, 0.5)
    out = np.empty((*deep.shape, 2))
    out[..., 0], out[..., 1] = W * 0.5 + (across / deep - self.u0) * self.k, HORIZON_Y + (down / deep - self.v0) * self.k
    return out

  def metre(self, x):
    """How many panel pixels a metre is, x metres ahead."""
    return self.focal * self.k / np.maximum(np.asarray(x, float), 1.0)


def rgba(color, alpha) -> np.ndarray:
  """alpha of any shape -> ... x 4, 0-255."""
  alpha = np.asarray(alpha, float)
  out = np.empty((*alpha.shape, 4))
  out[..., :3] = color[:3]
  out[..., 3] = np.clip(alpha, 0.0, 1.0) * 255.0
  return out


@lru_cache(maxsize=256)
def corners(rows: int, cols: int, count: int = 1) -> np.ndarray:
  """The two triangles of every field of a grid of points, or of several grids one after the other."""
  at = np.arange(count * rows * cols).reshape(count, rows, cols)
  p00, p01, p10, p11 = at[:, :-1, :-1], at[:, :-1, 1:], at[:, 1:, :-1], at[:, 1:, 1:]
  return np.stack([p00, p01, p11, p00, p11, p10], axis=-1).reshape(-1)


class Canvas:
  """Collects coloured surfaces and hands them to the GPU at once: thousands of single rlgl calls from Python would take
  longer than the frame."""

  def __init__(self) -> None:
    self.points: list[np.ndarray] = []
    self.colors: list[np.ndarray] = []
    self.alpha = 1.0
    self.mesh = None
    self.material = None

  def at(self, alpha: float) -> None:
    """How much is seen of what comes from now on."""
    if alpha != self.alpha:
      self.draw()
      self.alpha = alpha

  def add(self, triangles: tuple[np.ndarray, np.ndarray]) -> None:
    self.points.append(triangles[0])
    self.colors.append(triangles[1])

  def grid(self, points: np.ndarray, colors: np.ndarray) -> None:
    """(L x) R x C points and their colours, a surface between neighbours."""
    *count, r, c = points.shape[:-1]
    if r < 2 or c < 2 or colors[..., 3].max() < 0.5:
      return
    self._take(points, colors, corners(r, c, math.prod(count)))

  def strips(self, points: np.ndarray, colors: np.ndarray, first: np.ndarray) -> None:
    """Many lines at once: R x C points as in grid, with a surface only from the rows in first to the next one."""
    seen = colors[..., 3].max(axis=1) >= 0.5
    first = first[seen[first] | seen[first + 1]]
    c = points.shape[1]
    self._take(points, colors, (first[:, None] * c + corners(2, c)).reshape(-1))

  def _take(self, points: np.ndarray, colors: np.ndarray, index: np.ndarray) -> None:
    """As the GPU wants them before they are many."""
    self.points.append(np.take(points.reshape(-1, 2).astype(np.float32), index, axis=0))
    colors = colors.reshape(-1, 4)
    self.colors.append(np.take(colors if self.alpha < 1.0 else colors.astype(np.uint8), index, axis=0))

  def stroke(self, points: np.ndarray, width, colors: np.ndarray, glow=0.0, glow_alpha=0.38, feather: float = 1.0) -> None:
    """A line (or L x n x 2: several) of its own width at each point, with soft edges and, if asked, light around it.
    glow_alpha: one, or L of them."""
    n = points.shape[-2]
    if n < 2:
      return
    d = np.empty_like(points)
    d[..., 1:-1, :] = points[..., 2:, :] - points[..., :-2, :]
    d[..., 0, :], d[..., -1, :] = points[..., 1, :] - points[..., 0, :], points[..., -1, :] - points[..., -2, :]
    size = np.maximum(np.hypot(d[..., 0], d[..., 1]), 1e-6)
    half, glow = np.asarray(width, float) * 0.5, np.asarray(glow, float)
    lit = bool(glow.any())
    off = np.empty((*points.shape[:-1], 6 if lit else 4))
    off[..., -2 if lit else -1], off[..., -3 if lit else -2] = half + feather, half
    if lit:
      off[..., -1] = half + feather + glow
    k = off.shape[-1] // 2
    off[..., :k] = -off[..., :k - 1:-1]
    ramp = np.zeros((*np.shape(glow_alpha), 2 * k))
    ramp[..., k - 1:k + 1] = 1.0
    if lit:
      ramp[..., 1] = ramp[..., 4] = glow_alpha
    p = np.empty((*off.shape, 2))
    p[..., 0] = points[..., 0, None] - (d[..., 1] / size)[..., None] * off
    p[..., 1] = points[..., 1, None] + (d[..., 0] / size)[..., None] * off
    c = np.empty((*off.shape, 4))
    c[...] = colors[..., None, :]
    c[..., 3] *= ramp[..., None, :] if ramp.ndim > 1 else ramp
    self.grid(p, c)

  def glow(self, cx: float, cy: float, rx: float, ry: float, stops, alpha: float = 1.0, a0: float = 0.0, a1: float = 360.0,
           segments: int = 40) -> None:
    """_l3_radial of the custom cluster."""
    fracs = tuple(sorted({0.0, 1.0, *(f for f, _ in stops)}))
    points, ring = ellipse(fracs, a0, a1, segments)
    paint = np.array([L3.with_alpha(L3.stop_color(stops, f), alpha) for f in fracs], float)
    if paint[:, 3].max() > 0.0:
      self.points.append(points * (rx, ry) + (cx, cy))
      self.colors.append(paint[ring])

  def draw(self) -> None:
    if not self.points:
      return
    points, colors = np.concatenate(self.points), np.concatenate(self.colors)
    self.points, self.colors = [], []
    if self.alpha < 1.0:
      colors[:, 3] *= self.alpha
    if self.mesh is None:
      self._make()
    rl.rl_draw_render_batch_active()      # what was drawn before stays below
    for first in range(0, len(points), MAX_VERTICES):
      self._draw(points[first:first + MAX_VERTICES], colors[first:first + MAX_VERTICES].astype(np.uint8))

  def _draw(self, points: np.ndarray, paint: np.ndarray) -> None:
    n = len(points)
    xyz = np.zeros((n, 3), np.float32)
    xyz[:, :2] = points
    ffi = rl.ffi
    rl.update_mesh_buffer(self.mesh, 0, ffi.cast("void *", xyz.ctypes.data), xyz.nbytes, 0)
    rl.update_mesh_buffer(self.mesh, 3, ffi.cast("void *", paint.ctypes.data), paint.nbytes, 0)
    self.mesh.vertexCount, self.mesh.triangleCount = n, n // 3
    rl.rl_disable_backface_culling()
    try:
      rl.draw_mesh(self.mesh, self.material, rl.matrix_identity())
    finally:
      rl.rl_enable_backface_culling()

  def _make(self) -> None:
    mesh = rl.Mesh()
    mesh.vertexCount, mesh.triangleCount = MAX_VERTICES, MAX_VERTICES // 3
    ffi = rl.ffi
    mesh.vertices = ffi.cast("float *", rl.mem_alloc(MAX_VERTICES * 12))
    mesh.colors = ffi.cast("unsigned char *", rl.mem_alloc(MAX_VERTICES * 4))
    held = ffi.new("Mesh *", mesh)
    rl.upload_mesh(held, True)
    self.mesh, self.material = held[0], rl.load_material_default()
    self._held = held

  def close(self) -> None:
    if self.mesh is not None:
      rl.unload_mesh(self.mesh)
      rl.unload_material(self.material)
      self.mesh = self.material = None


@lru_cache(maxsize=32)
def ellipse(fracs: tuple, a0: float, a1: float, segments: int) -> tuple[np.ndarray, np.ndarray]:
  """The triangles of rings around 0, 0 with the radii fracs, and the ring that each corner lies on."""
  a = np.radians(np.linspace(a0, a1, segments + 1))
  points = np.asarray(fracs)[:, None, None] * np.stack([np.cos(a), np.sin(a)], axis=1)
  index = corners(len(fracs), segments + 1)
  return points.reshape(-1, 2)[index], np.repeat(np.arange(len(fracs)), segments + 1)[index]


def behind(road: ArRoad, x, y):
  """0 where the car ahead covers the road: beyond it, and seen past neither of its sides."""
  if road.lead is None:
    return 1.0
  d, side = road.lead
  beside = np.abs(y / x - side / d) * d
  return 1.0 - road.lead_alpha * smoothstep((x - d + 0.3) / 0.8) * smoothstep((1.35 - beside) / 0.35)


OWN = np.array([False, True, True, False])           # of the model's four lines, those of the car's lane
LINES_FAR = 1.0 - smoothstep((X - 28.0) / 45.0)


def lane_lines(c: Canvas, view: View, road: ArRoad, tint=None, dim=(1.0, 1.0, 1.0, 1.0)) -> None:
  p = smoothstep((np.asarray(road.probs) - 0.18) / 0.35) * dim
  shown = np.flatnonzero(p > 0.02)
  if not len(shown):
    return
  own, y, metre = OWN[shown][:, None], road.lanes[shown], view.metre(X)
  alpha = p[shown][:, None] * np.where(own, 0.92, 0.42) * LINES_FAR * behind(road, X, y)
  width = np.minimum(np.maximum(metre * np.where(own, 0.10, 0.06), 1.1), np.where(own, 5.0, 3.0))
  c.stroke(view.points(X, y, road.z), width, rgba(tint or WHITE, alpha), glow=np.minimum(width * 2.2, 11.0) * own, glow_alpha=0.20 * own[:, 0])


PATH_CROSS, PATH_ALPHA = np.array([-0.95, -0.55, -0.2, 0.2, 0.55, 0.95]), np.array([0.40, 0.17, 0.09, 0.09, 0.17, 0.40])


def path_band(c: Canvas, view: View, road: ArRoad, near, far, k: float = 1.0, end: float | None = None) -> None:
  """Where the car is about to go: the model's path, as far as the model says, with the shape it has in a turn."""
  stop = float(min(60.0, end if end is not None else road.length))
  if road.lead is not None and end is None:
    away, at = AR.nearest(road.way, *road.lead)
    stop += (min(stop, at - 0.5) - stop) * road.lead_alpha * float(smoothstep((1.9 - away) / 0.6))
  if stop < 7.0:
    return
  s = np.linspace(2.2, math.sqrt(stop), 34) ** 2
  x, y = np.interp(s, S, road.way[:, 0]), np.interp(s, S, road.way[:, 1])
  z = np.interp(x, X, road.z)
  f = k * smoothstep((s - 5.0) / 3.5) * (1.0 - smoothstep((s - stop * 0.4) / (stop * 0.6))) * np.cumprod(x > 3.0)
  forth, right = np.gradient(x), np.gradient(y)
  size = np.maximum(np.hypot(forth, right), 1e-6)
  out_x, out_y = -right / size, forth / size        # a metre to the right of it
  near, far = np.asarray(near, float), np.asarray(far, float)
  mixed = np.floor(near + (far - near) * smoothstep((s - 6.0) / max(1.0, stop - 6.0))[:, None])
  colors = np.empty((len(s), 6, 4))
  colors[..., :3], colors[..., 3] = mixed[:, None], PATH_ALPHA * f[:, None] * 255.0
  points = view.points(x[:, None] + out_x[:, None] * PATH_CROSS, y[:, None] + out_y[:, None] * PATH_CROSS, z[:, None])
  c.grid(points, colors)
  bright = np.concatenate([mixed + (255.0 - mixed) * 0.42, (f * 255.0)[:, None]], axis=1)
  metre = view.metre(x)
  c.stroke(points[:, (0, -1)].swapaxes(0, 1), np.minimum(np.maximum(metre * 0.05, 1.0), 3.4), bright,
           glow=9.0 * np.minimum(np.maximum(metre / 90.0, 0.2), 1.0))


def blind_side(c: Canvas, view: View, road: ArRoad, side: int, color, alpha: float, danger: float, pulse: float) -> None:
  """The lane beside: its floor in colour from the line outwards and, when the car wants there, a wall on the line."""
  line = road.right if side > 0 else road.left
  x = np.linspace(math.sqrt(4.6), math.sqrt(38.0), 34) ** 2
  y, z = np.interp(x, X, line), np.interp(x, X, road.z)
  t, a = np.array([0.0, 0.12, 0.35, 0.7, 1.0]), np.array([1.0, 0.70, 0.40, 0.16, 0.0])
  f = 1.0 - smoothstep((x - 8.0) / 28.0)
  strong = alpha * (0.72 - (0.22 - 0.16 * pulse) * danger)
  across = y[:, None] + side * 3.3 * t[None, :]
  c.grid(view.points(x[:, None], across, z[:, None]), rgba(color, strong * a[None, :] * f[:, None]))
  hidden = behind(road, x, y)
  if danger > 0.0:
    up, w = np.array([0.0, 0.10, 0.35, 0.7, 1.0]), np.array([1.0, 0.55, 0.26, 0.08, 0.0])
    c.grid(view.points(x[:, None], y[:, None], z[:, None] - 0.95 * up[None, :]),
           rgba(color, danger * alpha * (0.42 + 0.22 * pulse) * w[None, :] * (f * hidden)[:, None]))
  c.stroke(view.points(x, y, z), np.clip(view.metre(x) * (0.13 + 0.03 * danger), 1.2, 7.0), rgba(mix(color, WHITE, 0.10), alpha * f * hidden),
           glow=np.clip(view.metre(x) * 0.3, 2.0, 16.0))


def lead_mark(c: Canvas, view: View, road: ArRoad, color, hot: float, pulse: float, alpha: float = 1.0) -> tuple[float, float] | None:
  """A bow under the car ahead. The return is where its distance goes."""
  if road.lead is None:
    return None
  d, side = road.lead
  z = float(np.interp(d, X, road.z))
  (x0, y0), (x1, y1) = view.points([d, d], [side - 0.95, side + 0.95], z)
  w = max(40.0, (x1 - x0)) * (1.0 + 0.10 * hot)
  cx, cy = (x0 + x1) * 0.5, (y0 + y1) * 0.5
  if hot > 0.02:
    cy = min(cy, 436.0)
  t = np.linspace(0.0, 1.0, 29)
  bow, e = min(20.0, w * 0.07), min(8.0, max(3.2, w * 0.027)) * (1.0 + 0.6 * hot)
  points = np.stack([cx - w * 0.5 + w * t, cy + (1.0 - (2.0 * t - 1.0) ** 2) * bow], axis=1)
  a = alpha * road.lead_alpha * smoothstep(np.minimum(t, 1.0 - t) / 0.14)
  if hot > 0.02:   # its light on the car
    up = np.linspace(0.0, 1.0, 5)
    rise = (26.0 + 26.0 * pulse) * hot + w * 0.10 * hot
    c.grid(points[None, :, :] - np.stack([np.zeros_like(up), up * rise], axis=1)[:, None, :],
           rgba(color, 0.42 * hot * a[None, :] * ((1.0 - up) ** 1.6)[:, None]))
  c.stroke(points, e, rgba(color, 0.96 * a), glow=e * 2.6 + 10.0 * hot, glow_alpha=0.30)
  return cx, cy + bow + e * 0.5


def stop_line(c: Canvas, view: View, road: ArRoad, x: float, alpha: float) -> tuple[float, float]:
  """Where the car stops for a red light: a line across the lane with light standing on it. The return is for its distance."""
  left, right, z = (float(np.interp(x, X, v)) for v in (road.left, road.right, road.z))
  t = np.linspace(0.0, 1.0, 20)
  y = left + 0.1 + (right - left - 0.2) * t
  a = alpha * smoothstep(np.minimum(t, 1.0 - t) * 19.0 / 2.5)
  up, w = np.array([0.0, 0.25, 0.95]), np.array([0.75, 0.36, 0.0])
  c.grid(view.points(x, y[:, None], z - up[None, :]), rgba(RED, a[:, None] * w[None, :]))
  dx, w = np.array([-0.32, -0.24, 0.24, 0.32]), np.array([0.0, 1.0, 1.0, 0.0])
  c.grid(view.points(x + dx[None, :], y[:, None], z), rgba(mix(RED, WHITE, 0.18), a[:, None] * w[None, :]))
  at = view.points(x - 0.2, (left + right) * 0.5, z)
  return float(at[0]), float(at[1])


def side_light(c: Canvas, color, alpha: float, width: float = 430.0) -> None:
  """A warning's light from both ends of the panel."""
  t = np.linspace(0.0, 1.0, 14)
  paint = np.stack([rgba(color, alpha * (1.0 - t) ** 2.6)] * 2)
  for x in (t * width, W - t * width):
    c.grid(np.stack(np.meshgrid(x, [0.0, H]), axis=2), paint)


@lru_cache(maxsize=2)
def shade(background) -> tuple[np.ndarray, np.ndarray]:
  """Darkens the picture where the speed, the guidance and the clock stand."""
  c = Canvas()
  t = np.linspace(0.0, 1.0, 14)
  paint = np.stack([rgba(background, 0.80 * (1.0 - t) ** 1.25)] * 2)
  for x in (t * 640.0, W - t * 640.0):
    c.grid(np.stack(np.meshgrid(x, [0.0, H]), axis=2), paint)
  t = np.linspace(0.0, 1.0, 9)
  c.grid(np.stack(np.meshgrid([0.0, W], t * 150.0), axis=2), rgba(background, np.stack([0.56 * (1.0 - t) ** 1.6] * 2, axis=1)))
  c.grid(np.stack(np.meshgrid([0.0, W], H - t * 84.0), axis=2), rgba(background, np.stack([0.5 * (1.0 - t) ** 1.3] * 2, axis=1)))
  return np.concatenate(c.points), np.concatenate(c.colors)


def turn_arrows(c: Canvas, view: View, road: ArRoad, distance: float, right: bool, phase: float, alpha: float) -> None:
  """Three arrow heads over the road where it turns off, running that way."""
  x = max(12.0, distance)
  ahead = view.points(x, np.interp(x, X, road.path), np.interp(x, X, road.z))
  h = max(46.0, min(120.0, float(view.metre(x)) * 2.6))
  q = 1.0 if right else -1.0
  cx, cy = float(ahead[0]), float(ahead[1]) - h * 0.95
  h *= 0.82
  w, gap = h * 0.17, h * 0.40
  cx += q * h * 0.2
  if road.lead is not None and road.lead[0] < x + 4.0:   # beside the car ahead
    d, side = road.lead
    edge = view.points(d, side + q * 1.15, float(np.interp(d, X, road.z)))
    k = road.lead_alpha
    cx += (float(edge[0]) + q * 16.0 - cx) * k
    cy += (float(edge[1]) - float(view.metre(d)) * 0.95 - cy) * k
  across, ramp = np.array([-1.5, 0.0, w, w + 1.5]), np.array([0.0, 1.0, 1.0, 0.0])
  for i in range(3):
    lit = 0.38 + 0.57 * float(smoothstep(1.0 - abs(((phase - i * 0.2) % 1.0) - 0.4) / 0.4))
    x0 = cx + q * gap * i
    tips = np.array([[x0, cy - h * 0.5], [x0 + q * h * 0.34, cy], [x0, cy + h * 0.5]])
    points = tips[:, None, :] + np.stack([across * q, np.zeros(4)], axis=1)[None, :, :]
    c.grid(points, rgba((120, 190, 255), np.stack([ramp * lit * alpha] * 3)))


def on_map(ahead: np.ndarray, right: np.ndarray, low: float = 0.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """Panel points of places on the leaning map, how large things are there (1 at the car) and how much of them is seen.
  low: 1 under a turn that stands bare."""
  cy, rise, top, fade = (a + (b - a) * low for a, b in (MAP_CY, MAP_RISE, MAP_TOP, MAP_FADE))
  size = MAP_EYE_M / np.maximum(MAP_EYE_M + ahead, 20.0)
  x, y = MAP_CX + right * size * 1.35, cy - (1.0 - size) * rise
  seen = ((1.0 - smoothstep((ahead - 230.0) / 260.0)) * smoothstep((y - top) / fade) * smoothstep((ahead + 34.0) / 30.0)
          * (1.0 - smoothstep((np.abs(x - MAP_CX) - 130.0) / 115.0)))
  return np.stack([x, y], axis=1), size, seen


def map_roads(c: Canvas, car: MAP.CarOnMap, roads: MAP.Roads, low: float = 0.0) -> None:
  if not len(roads.first):
    return
  ahead, right = car.flat(roads.places)
  near = (ahead > -40.0) & (ahead < 495.0) & (np.abs(right) < 640.0)
  first = roads.first[near[roads.first] | near[roads.first + 1]]
  if not len(first):
    return
  roads = MAP.part_of(roads, first)
  first = roads.first
  ahead, right = car.flat(roads.places)
  points, size, seen = on_map(ahead, right, low)
  # the road's own right-hand side as it looks there, a metre of it
  s, k = math.sin(car.heading), math.cos(car.heading)
  nx, ny = roads.normals.T
  side = on_map(ahead + nx * s - ny * k, right + nx * k + ny * s, low)[0] - points
  side /= np.maximum(np.hypot(side[:, 0], side[:, 1]), 1e-6)[:, None]
  half = roads.widths * np.clip(size * 1.25, 0.35, 2.0) * 0.5
  across = np.stack([-half - 1.0, -half, half, half + 1.0], axis=1)
  grid = points[:, None, :] + side[:, None, :] * across[:, :, None]
  light = roads.lights[:, None]
  color = np.asarray(L3.BG[:3], float) + (np.asarray(MAP_ROAD, float) - L3.BG[:3]) * light   # mixed here, not by the GPU: no knots at the crossings
  paint = np.empty((len(points), 4, 4))
  paint[:, :, :3], paint[:, :, 3] = color[:, None, :], 255.0 * seen[:, None] * np.array([0.0, 1.0, 1.0, 0.0])
  c.strips(grid, paint, first)


def map_route(c: Canvas, car: MAP.CarOnMap, route: np.ndarray, low: float = 0.0) -> None:
  line = MAP.route_ahead(car, route)
  if line is None:
    return
  points, size, seen = on_map(line[:, 0], line[:, 1], low)
  if (last := int(np.count_nonzero(np.cumsum(seen <= 0.0) == 0))) >= 2:
    size = np.clip(size, 0.3, 2.0)[:last]
    c.stroke(points[:last], 11.0 * size, rgba(MAP_ROUTE, seen[:last]), glow=9.0 * size, glow_alpha=0.28)


@lru_cache(maxsize=1)
def map_car() -> tuple[np.ndarray, np.ndarray]:
  """The car's arrow, around (0, 0)."""
  c = Canvas()
  tip, right, notch, left = np.array([[0.0, -15.0], [11.0, 12.0], [0.0, 6.0], [-11.0, 12.0]]) * 1.35 * (1.0, 0.72)
  c.grid(np.array([[tip, right], [left, notch]]), np.full((2, 2, 4), 255.0))
  for a, b in ((tip, right), (right, notch), (notch, left), (left, tip)):     # its soft edge
    way = (b - a) / np.hypot(*(b - a))
    out = np.array([way[1], -way[0]]) * 1.2
    c.grid(np.array([[a, b], [a + out, b + out]]), np.array([[[255.0] * 4] * 2, [[255.0, 255.0, 255.0, 0.0]] * 2]))
  return np.concatenate(c.points), np.concatenate(c.colors)


def map_place(c: Canvas, low: float = 0.0) -> None:
  cy = MAP_CY[0] + (MAP_CY[1] - MAP_CY[0]) * low
  c.glow(MAP_CX, cy, 40.0, 29.0, [(0.0, (*MAP_ROUTE, 120)), (1.0, (*MAP_ROUTE, 0))])
  points, colors = map_car()
  c.add((points + (MAP_CX, cy), colors))


class CameraPicture:
  """The camera's picture on the GPU: its three planes, put together and brightened by the shader."""

  def __init__(self) -> None:
    self.textures: list = []
    self.shader = None
    self.key = None
    self.gamma = None

  def prepare(self, picture: AR.Picture) -> None:
    self._upload(picture)
    if self.shader is None:
      self._make_shader()

  def show(self, picture: AR.Picture, view: View, alpha: float) -> None:
    """picture: the one last prepared."""
    want = 1.0 if picture.light > 70.0 else 0.62 + 0.38 * picture.light / 70.0
    self.gamma = want if self.gamma is None else self.gamma + 0.05 * (want - self.gamma)
    x, y, w, h = view.picture()
    width, height = picture.size
    rl.begin_shader_mode(self.shader)
    try:
      for name, texture in zip(("texture1", "texture2"), self.textures[1:], strict=True):
        rl.set_shader_value_texture(self.shader, self.places[name], texture)
      night = rl.ffi.new("float[2]", [self.gamma, 1.0 + 0.12 * min(1.0, (1.0 - self.gamma) / 0.03)])
      rl.set_shader_value(self.shader, self.places["night"], night, rl.ShaderUniformDataType.SHADER_UNIFORM_VEC2)
      rl.draw_texture_pro(self.textures[0], rl.Rectangle(0.0, 0.0, width, height), rl.Rectangle(x, y, w, h), rl.Vector2(0.0, 0.0),
                          0.0, rl.Color(255, 255, 255, int(255 * alpha)))
    finally:
      rl.end_shader_mode()

  def _upload(self, picture: AR.Picture) -> None:
    height = picture.size[1]
    key = picture.size, picture.strides
    if key != self.key:
      self._drop()
      for stride, rows in zip(picture.strides, (height, height // 2, height // 2), strict=True):
        image = rl.Image(None, int(stride), int(rows), 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_GRAYSCALE)
        texture = rl.load_texture_from_image(image)
        self.textures.append(texture)
        if not rl.is_texture_valid(texture):
          self._drop()
          raise RuntimeError("no texture for the camera picture")
        rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
        rl.set_texture_wrap(texture, rl.TextureWrap.TEXTURE_WRAP_CLAMP)
      self.key = key
    for texture, plane in zip(self.textures, picture.planes, strict=True):
      rl.update_texture(texture, rl.ffi.cast("void *", rl.ffi.from_buffer("const unsigned char[]", plane)))

  def _make_shader(self, fragment: str | None = None, names=("texture1", "texture2", "night")) -> None:
    from cluster_renderer import RAYLIB_DESKTOP_CORE_GL_VERSIONS, desktop_core_glsl
    vertex, fragment = PICTURE_VERTEX, fragment or PICTURE_FRAGMENT
    if rl.rl_get_version() in RAYLIB_DESKTOP_CORE_GL_VERSIONS:
      vertex, fragment = desktop_core_glsl(vertex, vertex=True), desktop_core_glsl(fragment, vertex=False)
    shader = rl.load_shader_from_memory(vertex, fragment)
    self.places = {name: rl.get_shader_location(shader, name) for name in names}
    if not rl.is_shader_valid(shader) or min(self.places.values()) < 0:
      rl.unload_shader(shader)
      raise RuntimeError("no shader for the camera picture")
    self.shader = shader

  def _drop(self) -> None:
    for texture in self.textures:
      rl.unload_texture(texture)
    self.textures, self.key = [], None

  def close(self) -> None:
    self._drop()
    if self.shader is not None:
      rl.unload_shader(self.shader)
      self.shader = None


NO_ROUTE = np.empty((0, 2))


class ArView:
  """What the mode keeps between frames."""

  def __init__(self) -> None:
    self.video = None
    self.canvas, self.picture = Canvas(), CameraPicture()
    self.roads, self.ease = AR.RoadFilter(), AR.Ease()
    self.frame: AR.Picture | None = None
    self.road: ArRoad | None = None          # as it lies in this picture; None: nothing is drawn on it
    self.rpy = (0.0, 0.0, 0.0)
    self.shown = 0.0                         # the picture's share
    self.over = 0.0                          # that of the driving screen over the reversing and the sport one
    self.last: float | None = None
    self.until = 0.0                         # how long the picture may stand still
    self.retry = self.broken = 0.0
    self.turn: tuple[float, float] | None = None   # how far the turn is by now, and as last told
    self.car, self.near = MAP.CarOnMap(), MAP.Nearby()
    self.ground: MAP.RoadMap | None = None       # what is known of the roads: longer than a video, which may have to be opened anew
    self.shift: float | None = None              # of this computer's clock from the comma's
    self.pictures = True                     # what the video was opened for: the map alone in mode 5
    self.dark = 1.0                          # the dark ground under the map, which mode 5's screen is by itself
    self.map_shown = 0.0
    self.guided = self.there = -math.inf         # when it last was so
    self.route = NO_ROUTE

  @property
  def amount(self) -> float:
    return float(smoothstep(self.shown)) * self.over

  @property
  def on_road(self) -> float:
    """How much of what is drawn on the road is there."""
    return self.ease["road"] if self.road is not None else 0.0

  def update(self, state, now: float, wanted: bool, around: bool = False) -> None:
    """wanted: the camera's picture and the map; around: the map alone."""
    dt = 0.0 if self.last is None else max(0.0, min(0.2, now - self.last))
    self.last, self.over = now, 1.0
    clock = time.monotonic()
    if self.video is not None and getattr(self.video, "failed", False):
      self.video.close()
      self.video, self.retry = None, clock + 10.0
    alone = around and not wanted and self.shown < 1e-6        # the last picture goes first
    if self.video is not None and self.pictures != wanted and (wanted or alone):
      self.video.close()
      self.video = None
    if (wanted or alone) and self.video is None and AR.open_video is not None and clock >= self.retry:
      try:
        self.pictures = wanted
        self.video = AR.open_video(wanted)
        if self.ground is not None:
          self.video.map = self.ground
      except OSError as exc:
        self.retry = clock + 5.0
        print(f"No camera picture: {exc!r}", flush=True)
    frame = self.video.latest() if self.video is not None else None
    if state.ar is not None and (self.roads.last is None or state.ar.frame_id != self.roads.last.frame_id):
      self.roads.update(state.ar)
    if (frame is not None and frame is not self.frame and frame.size in AR.FOCAL and self._age(frame, clock) < AR.PICTURE_STALE_S
        and self._prepared(frame, clock)):
      clock = time.monotonic()                         # that may have taken a while, and there is no way back to the one before
      if self._age(frame, clock) < AR.PICTURE_STALE_S:
        self.until = max(self.until, frame.until)
      self.frame = frame
    here = self.frame is not None and clock < self.until
    age = self._age(self.frame, clock) if self.frame is not None and self.frame.settled else math.inf
    if wanted and here:
      self.shown = min(1.0, self.shown + dt / FADE_S)
    else:
      self.shown = max(0.0, self.shown - dt / (FADE_S if here else FADE_STALE_S))
    road = self.roads.at(self.frame.t) if self.frame is not None and age < AR.PICTURE_PAUSE_S else None
    self.road = road
    if road is not None:
      self.rpy = road.rpy
    self._turn(state, dt)
    self._map(state, wanted or around, clock, dt)
    if wanted or around:
      self.dark = float(wanted) if self.map_shown <= 0.0 else max(0.0, min(1.0, self.dark + (dt if wanted else -dt) / FADE_S))
    if not wanted and self.shown < 1e-6:               # the mode begins anew with new pictures
      self.frame, self.road, self.until, self.shown = None, None, 0.0, 0.0
      if self.map_shown <= 0.0 and not around:
        if self.video is not None:
          self.video.close()
        self.video = self.ground = None
    light = AR.alert_light(state.alert)
    has = self.road is not None
    self.ease.update(dt, road=road is not None, engaged=state.cruise_display_state == "engaged",
                     left=state.left_blindspot, right=state.right_blindspot,
                     left_danger=state.left_blindspot and state.left_signal, right_danger=state.right_blindspot and state.right_signal,
                     close=has and self.road.close, crash=light == "red", driver=light == "orange")
    if not has:      # at once: a distance must not stand on a picture it is not true of
      self.ease.values["road"] = 0.0

  def _age(self, frame, clock: float) -> float:
    if frame is None:
      return math.inf
    behind = self.roads.last.t - frame.t if self.roads.last is not None else 0.0   # the model is further already: it came late
    return max(clock - frame.taken, behind)

  def _prepared(self, frame, clock: float) -> bool:
    """On the graphics card, ready to be drawn. While that fails the drawn scene stays."""
    if clock < self.broken:
      return False
    try:
      self.picture.prepare(frame)
    except Exception as exc:
      print(f"No camera picture: {exc!r}", flush=True)
      self.picture.close()
      self.frame, self.shown, self.broken = None, 0.0, clock + 30.0
      return False
    return True

  def _map(self, state, wanted: bool, clock: float, dt: float) -> None:
    """Shown while navigation guides, and only then. It goes by the clock and not by the pictures, so it stays when they do not come."""
    if state.guiding or L2.guidance_visible(state.route_guidance):
      self.guided = clock
    self.ground = roads = getattr(self.video, "map", None) or self.ground
    shift = getattr(self.video, "shift", None)
    if shift is None and self.shift is None and self.frame is not None:
      shift = self.frame.taken - self.frame.t
    self.shift = self.shift if shift is None else shift
    if roads is not None and self.shift is not None:
      speed, yaw = self._goes(state, clock - self.shift)
      self.route = roads.route if clock - roads.route_at < ROUTE_STALE_S else NO_ROUTE
      if (self.car.update(roads.at, clock - self.shift, clock, speed, yaw, self.route)
          and roads.known(self.car.place)):
        self.there = clock
    shown = wanted and clock - self.guided < GUIDED_S and clock - self.there < THERE_S
    self.map_shown = min(1.0, self.map_shown + dt / FADE_S) if shown else max(0.0, self.map_shown - dt / FADE_S)

  @staticmethod
  def _goes(state, t: float) -> tuple[float, float | None]:
    """m/s, less than 0 in reverse, and rad/s to the right, None: nobody tells. t: now by the comma's clock."""
    told = state.ffsd
    if state.ar is None and told is not None and told.car is not None and abs(t - told.car[0]) < TOLD_S:   # or the comma has begun anew
      return told.car[1], -told.turn[1] if told.turn is not None and abs(t - told.turn[0]) < TOLD_S else None
    speed, yaw = (state.ar.speed, state.ar.yaw_rate if state.ar.yaw_known else None) if state.ar is not None else (state.speed_kph / 3.6, None)
    return -speed if RV.reversing(state) else speed, yaw

  def _turn(self, state, dt: float) -> None:
    """Navigation tells the distance in steps; the arrows stand still on the road in between."""
    guidance = state.route_guidance
    told = float(guidance.turn_distance_m) if guidance is not None else 0.0
    if told <= 0.0:
      self.turn = None
      return
    at = told if self.turn is None or abs(told - self.turn[0]) > 60.0 else self.turn[0] - state.speed_kph / 3.6 * dt
    if self.turn is not None and told != self.turn[1]:
      at += (told - at) * 0.35
    self.turn = max(1.0, at), told

  def close(self) -> None:
    if self.video is not None:
      self.video.close()
      self.video = None
    self.picture.close()
    self.canvas.close()


class ArDrawMixin:
  ar_mode = False          # ClusterHudDisplayMode 4

  @property
  def ar_possible(self) -> bool:
    return self.ar_mode and AR.open_video is not None

  def set_ar_mode(self, on: bool) -> None:
    self.ar_mode = bool(on)

  def _ar_begin(self, state) -> None:
    ar = self.__dict__.get("_ar")
    if ar is None:
      if AR.open_video is None or not (self.ar_mode or self.ffsd_mode):
        return
      ar = self.__dict__["_ar"] = ArView()
    ar.update(state, self._l2_now(), self.ar_mode, self.ffsd_mode)

  def _ar_close(self) -> None:
    ar = self.__dict__.pop("_ar", None)
    if ar is not None:
      ar.close()

  def _ar_amount(self) -> float:
    """How much of the screen is the camera's: 0 in every other mode."""
    ar = self.__dict__.get("_ar")
    return ar.amount if ar is not None else 0.0

  def _ar_curtain(self, collision: bool) -> bool:
    """Whether the light along the top is drawn: over the picture only for a car we would hit, when the road cannot show it."""
    return self._ar_amount() < 0.5 or (collision and self.__dict__["_ar"].on_road < 0.5)

  def _ar_leave(self, driving: float) -> None:
    """The reversing or the sport screen takes over; driving is what is left of the driving screen."""
    ar = self.__dict__.get("_ar")
    if ar is not None:
      ar.over = max(0.0, min(1.0, driving))

  def _ar_scene(self, state, view, amount: float) -> None:
    ar = self.__dict__["_ar"]
    frame, road, ease, canvas = ar.frame, ar.road, ar.ease, ar.canvas
    now = self._l2_now()
    pulse = 0.5 + 0.5 * math.sin(now * 2.0 * math.pi * 1.5)
    ar.marks = []
    lens = View(ar.rpy, AR.FOCAL[frame.size], *frame.size, frame.lift)
    ar.picture.show(frame, lens, amount)
    close, crash, driver = ease["close"], ease["crash"], ease["driver"]
    if road is not None and (seen := ease["road"]) > 0.0:
      canvas.at(amount * seen)
      base = mix(ICE, GREEN, ease["engaged"])
      stop, hot = road.stop_alpha, max(close, crash)
      near, far = mix(base, RED, crash), mix(mix(base, RED if stop > close else AMBER, max(close, stop)), RED, crash)
      sides = [(q, ease[name], mix(ORANGE, RED, ease[f"{name}_danger"]), ease[f"{name}_danger"])
               for q, name in ((-1, "left"), (1, "right"))]
      for q, alpha, color, danger in sides:
        if alpha > 0.0:
          blind_side(canvas, lens, road, q, color, alpha, danger, pulse)
      lane_lines(canvas, lens, road, dim=(1.0, 1.0 - sides[0][1], 1.0 - sides[1][1], 1.0))
      gap = 1.0
      if road.lead is not None:        # no room for it behind a car this near
        gap = 1.0 - (1.0 - float(smoothstep((road.lead[0] - 11.0) / 6.0))) * road.lead_alpha
      path_band(canvas, lens, road, near, far, (1.0 + 0.3 * hot) * (1.0 - 0.4 * driver) * gap,
                end=road.stop + AR.BUMPER_M - 0.6 if stop > 0.0 else None)
      if stop > 0.0:
        x = road.stop + AR.BUMPER_M
        alpha = stop * float(smoothstep((x - 3.5) / 1.5))
        if alpha > 0.0:
          at = stop_line(canvas, lens, road, x, alpha)
          ar.marks.append((at[0], at[1] + 7.0, road.stop, 30.0, (255, 110, 100), alpha * seen))
      # a car beyond the line where this one stops is not the one to mind
      beyond = 1.0 - stop if road.lead is not None and road.lead[0] > road.stop + AR.BUMPER_M else 1.0
      tone = mix(mix(WHITE, AMBER, close), RED, crash)
      under = lead_mark(canvas, lens, road, tone, hot, pulse, beyond)
      if under is not None:
        size = (22.0 + 12.0 * float(smoothstep((48.0 - road.lead[0]) / 30.0))) * (1.0 + 0.14 * hot)
        ar.marks.append((under[0], under[1], road.lead_m, size, mix(mix(WHITE, AMBER, close), WHITE, crash), road.lead_alpha * beyond * seen))
      guidance = view.guidance
      if guidance is not None and view.nav > 0.0 and ar.turn is not None and ar.turn[0] <= TURN_FROM_M:
        icon = L2.turn_icon(guidance.turn_info)
        if "right" in icon or "left" in icon:
          near = float(smoothstep((TURN_FROM_M - ar.turn[0]) / 15.0))
          turn_arrows(canvas, lens, road, ar.turn[0], "right" in icon, now * 0.83 % 1.0, near * view.nav * (1.0 - crash))
    canvas.at(amount)
    canvas.add(shade(L3.BG))
    if (lost := 1.0 - ar.on_road) > 0.0:   # no road to show a car beside us on: the lights of the custom cluster do
      canvas.draw()
      self._l3_bsd(state, replace(view, bsd_left=view.bsd_left * lost * amount, bsd_right=view.bsd_right * lost * amount))
    self._ar_map()
    canvas.at(amount)
    if crash > 0.0:
      side_light(canvas, RED, crash * (0.62 + 0.26 * pulse))
    if driver > 0.0:
      side_light(canvas, ORANGE, driver * (0.44 + 0.20 * pulse))
    canvas.draw()

  def _ar_map_amount(self) -> float:
    ar = self.__dict__.get("_ar")
    return float(smoothstep(ar.map_shown)) * ar.over if ar is not None and ar.car.place is not None else 0.0

  def _ar_glow(self, *glow) -> bool:
    """Draws an _l3_radial while the camera's picture or mode 5's road is there, which leaves no time to do it a triangle at a time."""
    canvas = self.__dict__["_ar"].canvas if self._ar_amount() > 0.0 else self.__dict__.get("_road_canvas") if self.ffsd_mode else None
    if canvas is None:
      return False
    canvas.at(1.0)
    canvas.glow(*glow)
    canvas.draw()
    return True

  def _ar_map_alone(self) -> None:
    """While there is no picture."""
    self._ar_map()
    if (ar := self.__dict__.get("_ar")) is not None:
      ar.canvas.draw()

  def _ar_map(self) -> None:
    """The roads around on a dark ground without an edge. The row of fuel, temperature and time over it is drawn later."""
    alpha = self._ar_map_amount()
    if alpha <= 0.0:
      return
    ar, dark = self.__dict__["_ar"], L3.BG[:3]
    low = 1.0 - float(smoothstep(ar.dark))          # mode 4 has its turn at the top centre
    canvas = ar.canvas
    canvas.at(alpha)
    if ar.dark > 0.0:
      canvas.at(alpha * float(smoothstep(ar.dark)))
      canvas.glow(MAP_CX, MAP_CY[0] - 50.0, 430.0, 340.0, [(0.0, (*dark, 225)), (0.5, (*dark, 190)), (1.0, (*dark, 0))])
      canvas.at(alpha)
    if ar.ground is not None:
      map_roads(canvas, ar.car, ar.near.find(ar.car, ar.ground.roads), low)
    map_route(canvas, ar.car, ar.route, low)
    map_place(canvas, low)

  def _ar_music(self, state, view, song, small: float, top: float, scale: float) -> None:
    """The song on its way from its own place (L3.music_place) to one line under the map (small 1)."""
    title, artist = song
    cx, k = L3.MUSIC_CX, float(small)

    def between(a, b):
      return a + (b - a) * k
    title_w, artist_w = (self._l3_measure(text, size, weight)[0]
                         for text, size, weight in ((title, MUSIC_TITLE, "semibold"), (artist, MUSIC_ARTIST, "regular")))
    text_w = min(MUSIC_TEXT_W, max(title_w, artist_w))
    left = cx - (MUSIC_COVER + MUSIC_GAP + text_w) * 0.5
    size = between(L3.COVER * scale, MUSIC_COVER)
    x, y = between(cx - L3.COVER * scale * 0.5, left), between(top, MUSIC_Y)
    self._ar_cover(state, x, y, size, 1.0 - k)
    for text, weight, color, big, line, end, cy, end_cy in (
        (title, "semibold", L3.WHITE, L3.TITLE_SIZE * scale, title_w, MUSIC_TITLE, top + (L3.TITLE_CY - L3.COVER_Y) * scale, MUSIC_Y + 13.0),
        (artist, "regular", L3.TEXT_MUTED, L3.ARTIST_SIZE * scale, artist_w, MUSIC_ARTIST, top + (L3.ARTIST_CY - L3.COVER_Y) * scale, MUSIC_Y + 37.0)):
      box = between(L3.MUSIC_W, MUSIC_TEXT_W)
      now = between(big, end)
      wide = min(box, line * now / end)
      self._l3_marquee(text, between(cx - wide * 0.5, left + MUSIC_COVER + MUSIC_GAP), between(cy, end_cy), now, color, weight, view.t,
                       box_w=box, align="left")

  def _ar_cover(self, state, x: float, y: float, size: float, shadow: float) -> None:
    round_ = 16.0 * size / L3.COVER if size > 100.0 else max(9.0, 16.0 * size / L3.COVER)
    for i, spread in enumerate((18.0, 12.0, 7.0, 3.0)):
      self._l2_rounded(x - spread, y + 14.0 - spread, size + 2 * spread, size + 2 * spread, round_ + spread,
                       fill=(0, 0, 0, int((22 + 10 * i) * shadow)))
    texture = self._l3_cover_texture(state.phone_media)
    if texture is not None:
      rl.draw_texture_pro(texture, rl.Rectangle(0, 0, texture.width, texture.height), rl.Rectangle(x, y, size, size), rl.Vector2(0, 0), 0.0, rl.WHITE)
    elif size > 100.0:
      self._l3_placeholder_cover(x, y, size)
    else:
      self._l2_rounded(x, y, size, size, round_, fill=(51, 65, 85, 255))
      k, note = size / MUSIC_COVER, rl.Color(226, 232, 240, 240)
      rl.draw_circle_v(rl.Vector2(x + 20.0 * k, y + 30.0 * k), 5.0 * k, note)
      rl.draw_rectangle_rec(rl.Rectangle(x + 23.0 * k, y + 13.0 * k, 2.2 * k, 17.5 * k), note)
      rl.draw_rectangle_rec(rl.Rectangle(x + 23.0 * k, y + 13.0 * k, 8.5 * k, 3.0 * k), note)

  def _ar_engage(self, state, view, amount: float) -> None:
    """A light along the bottom, in the colour of what is wrong, and the distances written on the road."""
    ar = self.__dict__["_ar"]
    ease, canvas = ar.ease, ar.canvas
    pulse = 0.5 + 0.5 * math.sin(self._l2_now() * 2.0 * math.pi * 1.5)
    crash, driver = ease["crash"], ease["driver"]
    warn = max(crash, driver)
    canvas.at(amount)
    if warn > 0.0:
      y = np.linspace(0.0, 1.0, 5)
      paint = rgba(mix(ORANGE, RED, crash), np.stack([warn * (0.38 + 0.2 * pulse) * y ** 1.3] * 2, axis=1))
      canvas.grid(np.stack(np.meshgrid([0.0, W], H - 100.0 + 100.0 * y), axis=2), paint)
    for q, name in ((-1.0, "left"), (1.0, "right")):
      if (alpha := ease[name] * ease["road"]) > 0.0:
        x, y = np.linspace(230.0, 960.0, 16), np.linspace(0.0, 1.0, 8)
        across = 0.6 * smoothstep((x - 230.0) / 260.0) * (1.0 - 0.45 * smoothstep((x - 420.0) / 540.0))
        paint = rgba(mix(ORANGE, RED, ease[f"{name}_danger"]), alpha * across[None, :] * (y ** 1.4)[:, None])
        canvas.grid(np.stack(np.meshgrid(W * 0.5 + q * x, H - 92.0 + 92.0 * y), axis=2), paint)
    canvas.draw()
    for cx, y, metres, size, color, alpha in getattr(ar, "marks", ()):
      self._ar_distance(cx, y, metres, size, color, alpha * amount, H - 22.0 + (L3.ROUTE_Y - 6.0 - H) * view.nav)

  def _ar_distance(self, cx: float, y: float, metres: float, size: float, color, alpha: float, bottom: float) -> None:
    cy = y + size * 0.75
    alpha *= 1.0 - float(smoothstep((cy + size * 0.45 - bottom) / 10.0))
    if alpha <= 0.02:
      return
    value, unit = (f"{metres:.0f}", "m") if self.is_metric else (f"{metres * 3.28084:.0f}", "ft")
    wide = self._l3_measure(value, size, "semibold_num")[0]
    x = cx - (wide + 4.0 + self._l3_measure(unit, size * 0.56, "medium")[0]) * 0.5
    dark = L3.BG[:3]
    self._l3_radial(cx, cy, size * 2.6, size * 1.05, [(0.0, (*dark, int(184 * alpha))), (0.45, (*dark, int(128 * alpha))), (1.0, (*dark, 0))],
                    0.0, 360.0)
    self._l3_text(value, x, cy, size, (*color[:3], int(255 * alpha)), "semibold_num", anchor="left")
    self._l3_text(unit, x + wide + 4.0, cy + size * 0.12, size * 0.56, (*color[:3], int(210 * alpha)), "medium", anchor="left")
