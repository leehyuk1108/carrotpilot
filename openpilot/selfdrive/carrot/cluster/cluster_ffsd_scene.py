"""The FFSD cluster's road (ClusterHudDisplayMode 5) as it is drawn: everything of a frame by one clock, and the surfaces that it is made of.
No raylib here; cluster_ffsd_draw.py draws it.

What goes by is blurred as it would be on a film that is exposed for SHUTTER_S. A dash is no box with cut ends: it swells out of
nothing and goes into nothing, and gets narrower with it; far away, where a dash is no longer than a pixel, what is left is an even
faint line. A line that moves sideways, while we turn or change lanes, gets soft sides instead.
"""
from __future__ import annotations

import math

import numpy as np

try:
  import cluster_layout2 as L2
  import cluster_road as R
  from cluster_ffsd_camera import Spring
  from cluster_ffsd_cars import Before, Seen, Traffic, ahead_of_us
  from cluster_ffsd_road import BUMPER_M, OPEN_SOFT_M, Glide, Ground, Route
  from cluster_ffsd_world import Motion, told_of
  from cluster_roadmarks import STRANDS, courses, joined, with_corners
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_road as R
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_camera import Spring
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_cars import Before, Seen, Traffic, ahead_of_us
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_road import BUMPER_M, OPEN_SOFT_M, Glide, Ground, Route
  from openpilot.selfdrive.carrot.cluster.cluster_ffsd_world import Motion, told_of
  from openpilot.selfdrive.carrot.cluster.cluster_roadmarks import STRANDS, courses, joined, with_corners

SHUTTER_S = 1.0 / 12.0
STILL_M, BLUR_MAX_M = 0.9, 2.4         # a dash's end goes over this length while we stand, and at most
PIXELS = 1.5                           # and over as many pixels, however far away
DASH_THIN = 0.35                       # as wide as this share of it where it begins
HATCH_SOFT_M = 0.05                     # hatched ground stays sharp: its stripes would run into one, and its rim fall into pieces
MARK_STILL_M, MARK_BLUR, MARK_BLUR_MAX_M, MARK_LEAST = 0.25, 0.6, 1.2, 0.6
SIDE_BLUR_MAX_M, SIDE_LEAST = 0.8, 0.45
BEND_BLUR_M = 0.06                     # a line that bends goes aside slowly: it is to stay a line
FEATHER_PX = 1.5
DASH_ROWS = np.array([-1.0, -0.66, -0.36, -0.08, 0.2, 0.52, 1.0])       # of a dash's end, as shares of half of its length
DASH_ROWS_FAR = np.array([-1.0, -0.35, 0.3, 1.0])
DASH_FAR_M = 34.0
STOP_OVER_M = 3.0, 14.0        # as near as this the road's end no longer hides our way beyond it
PATH_STEPS = np.linspace(0.0, 1.0, 30)
TRAIL_MPS, TRAIL_S, TRAIL_MAX_M, TRAIL_ALPHA = (7.0, 16.0), 1.0 / 24.0, 1.5, 0.25
SWAY_S, SWAY_MAX, SWAY_RATE = 0.07, math.radians(3.0), 3.0         # the camera comes a little after the car in a turn


class Scene:
  """Everything on the road at the moment that is shown."""

  def __init__(self) -> None:
    self.motion, self.ground, self.traffic = Motion(), Ground(), Traffic()
    self.cars: list[Seen] = []
    self.comers, self.before = Before(), []        # and who of them is to be seen whole
    self.end: Glide | None = None
    self.led = -1, 0.0                   # by whom, and where he was
    self.way = 0.0                       # how much of our way is seen
    self.sway = Spring()
    self.dt = 0.0

  def update(self, state, now: float) -> None:
    told = state.ffsd if state.ffsd is not None else told_of(state, now)
    self.dt = dt = self.motion.step(now, told)
    self.ground.update(state, self.motion, told, dt, now)
    self.cars = self.traffic.update(state, told, self.motion, self.ground, dt)
    self.before = self.comers.update(self.cars, self.ground, self.motion.t, dt, self.motion.speed, self.motion.turn)
    self._route_end(dt)
    self.sway.to(max(-SWAY_MAX, min(SWAY_MAX, self.motion.turn * SWAY_S)), SWAY_RATE, dt)

  def _route_end(self, dt: float) -> None:
    """How far from our bumper the way that we are going to drive is drawn: as far as the model knows it, or to the car ahead."""
    route = self.ground.route
    known = route.known(self.motion.t)
    self.way = L2.approach(0.0 if dt <= 0.0 else self.way, float(known), dt, L2.GLOW_FADE_S)
    if route.told is not None and not known and self.way <= 0.0:
      route = self.ground.route = Route()
    if route.told is None:
      self.end, self.led = None, (-1, 0.0)
      return
    want, moved = min(R.PATH_MAX_M, max(R.PATH_MIN_M, route.length)), 0.0
    lead = ahead_of_us(self.cars, self.ground)
    if lead is not None and lead.x - BUMPER_M < want:
      # it goes with him as he is drawn, whatever speed he is told to have
      want, moved = max(R.PATH_MIN_M, lead.x - BUMPER_M + 0.4), lead.x - self.led[1] if lead.uid == self.led[0] else 0.0
    self.led = (-1, 0.0) if lead is None else (lead.uid, lead.x)
    if self.end is None or dt <= 0.0:
      self.end = Glide(want)
    self.end.to(want, 2.5, dt, moved)


# --- how it is blurred -----------------------------------------------------------------------------------------------
def dash_blur(speed: float, pixel) -> np.ndarray:
  """Over which length a dash comes and goes. pixel: metres along the road that a pixel covers there."""
  b = abs(speed) * SHUTTER_S
  near = min(BLUR_MAX_M, math.hypot(b, STILL_M))
  return np.sqrt(near * near + (PIXELS * np.asarray(pixel, float)) ** 2)


def _twice(s: np.ndarray, paint: float, period: float) -> np.ndarray:
  """Paint of that length every so many metres, summed up along the road twice."""
  k = np.floor(s / period)
  r = s - k * period
  whole = paint * period * k * (k - 1.0) * 0.5 + k * (paint * period - paint * paint * 0.5)
  return whole + k * paint * r + np.where(r < paint, r * r * 0.5, paint * paint * 0.5 + paint * (r - paint))


def dash_share(s: np.ndarray, blur: np.ndarray, paint: float, period: float) -> np.ndarray:
  """How much of a dashed line there is at s, seen through a box of half of blur, twice."""
  h = blur * 0.5
  return R.clip((_twice(s + h, paint, period) - 2.0 * _twice(s, paint, period) + _twice(s - h, paint, period)) / (h * h), 0.0, 1.0)


def aside_speed(motion: Motion, p: np.ndarray, n: np.ndarray) -> np.ndarray:
  """How fast the ground at p goes by along n, m/s."""
  return np.abs((motion.turn * p[..., 1] - motion.speed) * n[..., 0] + motion.turn * p[..., 0] * n[..., 1])


def side_blur(speed: np.ndarray) -> np.ndarray:
  return np.minimum(SIDE_BLUR_MAX_M, speed * SHUTTER_S)


# --- the surfaces ----------------------------------------------------------------------------------------------------
RAMP = np.array([0.0, 1.0, 1.0, 0.0])


class Rows:
  """Lines on the ground, each a row of points and one after the other in the same arrays, so that all of them are made at once."""
  __slots__ = ("first", "last", "size", "within")

  def __init__(self, size: list[int]) -> None:
    self.size = np.array(size)
    self.last = np.cumsum(self.size) - 1
    self.first = self.last - self.size + 1
    self.within = np.ones(int(self.last[-1]) + 1, bool)            # from these there is a surface to the next one
    self.within[self.last] = False

  def step(self, v: np.ndarray, bent: bool = False) -> np.ndarray:
    """Which way each line runs at its points, N x 2. bent: at its ends as it bends there."""
    d = np.empty_like(v)
    d[1:-1] = v[2:] - v[:-2]
    a, b = self.first, self.last
    d[a], d[b] = v[a + 1] - v[a], v[b] - v[b - 1]
    if bent:
      d[a], d[b] = 1.5 * d[a] - 0.5 * (v[a + 2] - v[a + 1]), 1.5 * d[b] - 0.5 * (v[b - 1] - v[b - 2])
    return d

  def across(self, v: np.ndarray, bent: bool = False) -> np.ndarray:
    """To their right as they run on the ground, 1 long."""
    d = self.step(v, bent)
    out = np.empty_like(d)
    out[:, 0], out[:, 1] = -d[:, 1], d[:, 0]
    out /= np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)[:, None]
    return out


def strands(eye: R.Sight, rows: Rows, p: np.ndarray, n: np.ndarray, width, color: np.ndarray, alpha: np.ndarray, blur, least,
            feather: float = FEATHER_PX) -> tuple[np.ndarray, np.ndarray]:
  """Lines through N places on the ground, n: which way is right there. width, m, blur, m, the least width, px, and alpha for
  each; color N x 3 or one. N x 4 points and colours for Canvas.strips."""
  mid, moves = eye.ground(p, n)
  half_field = (eye.right - eye.left) * 0.5 + 2.0
  gone = np.abs(mid[:, 0] - R.CENTER_X) > half_field
  if gone.any():                         # what leaves the field ends right at its side
    for step, edge in ((1, rows.within[:-1] & ~gone[:-1] & gone[1:]), (-1, rows.within[:-1] & gone[:-1] & ~gone[1:])):
      k = np.flatnonzero(edge) + (step > 0)
      last, way = mid[k - step], mid[k] - mid[k - step]
      mid[k] = last + way * ((R.CENTER_X + np.sign(mid[k, 0] - R.CENTER_X) * half_field - last[:, 0]) / way[:, 0])[:, None]
  across = rows.across(mid)
  metre = np.maximum(np.abs((moves * across).sum(axis=1)), 1e-3)
  wide = np.maximum(width * metre, eye.look.thin * (least + np.minimum(0.6, metre / 60.0)))
  moved = blur * metre
  soft = np.hypot(moved, np.minimum(feather, wide))
  inner, outer = np.abs(wide - soft) * 0.5, (wide + soft) * 0.5
  points = mid[:, None] + across[:, None] * np.stack([-outer, -inner, inner, outer], axis=1)[..., None]
  colors = np.empty((len(p), 4, 4))
  colors[..., :3] = color[:, None] if color.ndim > 1 else color
  peak = R.clip(wide / np.maximum(moved, 1e-3), SIDE_LEAST, 1.0)
  seen = R.clip(alpha * peak * eye.far_fade(p[:, 0]), 0.0, 1.0) * 255.0
  colors[..., 1:3, 3] = seen[:, None] * eye.side_fade(points[:, 1:3, 0])
  colors[..., ::3, 3] = 0.0
  return points, colors


def share_left(s: np.ndarray, spans: list[tuple[float, float, float, float]], soft: np.ndarray) -> np.ndarray | float:
  """How much is left at s of what has these openings (Ground.open_now), whose ends go over a length of soft."""
  left = 1.0
  for a, b, opened, least in spans:
    if opened > 0.0:
      over = np.maximum(soft, least)
      left = np.minimum(left, 1.0 - opened * (R.smooth((s - a) / over, -0.5, 0.5) - R.smooth((s - b) / over, -0.5, 0.5)))
  return left


class Places:
  """Places along our road that lines are drawn through: how far along (R), and what there is of the road there."""
  __slots__ = ("pixel", "s", "seen", "sharp", "soft")

  def __init__(self, scene: Scene, eye: R.Sight, s: np.ndarray, soft: float, told: list | None = None) -> None:
    """told: courses of lines, with whose corners there are more of them."""
    gap = np.abs(np.gradient(s, axis=-1)) if s.ndim == 1 else np.zeros(1)
    if told:
      more = with_corners(s, told)
      s, gap = more, np.interp(more, s, gap)
    self.s, self.seen = s, scene.ground.sample(s)
    self.pixel = eye.deep(np.maximum(self.seen.p[..., 0], eye.least)) ** 2 / (eye.focal * eye.eye[2])      # metres along the road
    self.soft = np.maximum(np.sqrt(soft * soft + (PIXELS * self.pixel) ** 2), 1.5 * gap)
    self.sharp = PIXELS * self.pixel                                 # nothing along the road may change over less than this


def solid_rows(scene: Scene, eye: R.Sight) -> Places:
  ground = scene.ground
  soft = max(OPEN_SOFT_M, min(BLUR_MAX_M, math.hypot(scene.motion.speed * SHUTTER_S, STILL_M)))
  return Places(scene, eye, ground.at + eye.grid, soft, ground.courses())


def dash_rows(scene: Scene, eye: R.Sight) -> tuple[Places, np.ndarray]:
  """Rows through every dash from one middle between two dashes to the next, and how much paint there is at each."""
  ground, look = scene.ground, eye.look
  q, a = look.dash_period_m, look.dash_m
  first, last = math.floor((ground.at + eye.near) / q), math.ceil((ground.at + R.FAR_M) / q)
  turn = math.ceil((ground.at + DASH_FAR_M) / q)
  speed, half = scene.motion.speed, (q - a) * 0.5
  parts = []
  for k, rows in ((np.arange(first, min(turn, last)), DASH_ROWS), (np.arange(max(first, turn), last), DASH_ROWS_FAR)):
    if not len(k):
      continue
    x = k * q + a * 0.5 - ground.at
    deep = np.maximum(eye.deep(np.maximum(x, eye.least)), 1.0)
    h = np.minimum(dash_blur(speed, deep * deep / (eye.focal * eye.eye[2])) * 0.5, a * 0.5)[:, None] * rows
    s = np.concatenate([(k * q)[:, None] + np.maximum(h, -half), (k * q + a)[:, None] - np.maximum(h, -half)[:, ::-1]], axis=1)
    s = np.concatenate([(k * q - half)[:, None], s], axis=1)
    parts.append(s.reshape(-1))
  s = np.concatenate([*parts, [last * q - half]])
  rows = Places(scene, eye, s, 0.0)
  return rows, dash_share(s - math.floor(ground.at / q) * q, dash_blur(speed, rows.pixel), a, q)


class Drawn:
  """All lines of a frame. A line: its points R x 2, how much is seen at each, how wide, m, or one for each point, its colour and
  the least width, px."""

  def __init__(self) -> None:
    self.bands: list[tuple] = []                  # (points, alpha, on which side the road is not: 1 to the right as it runs)
    self.kerbs: list[tuple] = []                  # the same, with a line there
    self.solid: list[tuple] = []                  # (points, alpha, colour, how far it may be blurred to its sides, m)
    self.dashed: list[tuple] = []
    self.width: np.ndarray | None = None          # of the dashed ones at each point

  def surfaces(self, scene: Scene, eye: R.Sight) -> list[tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Points, colours and from which rows on: for Canvas.strips."""
    ends, paint, look, out = [*self.bands, *self.kerbs], [*self.solid, *self.dashed], eye.look, []
    if not ends and not paint:
      return out
    size = [len(line[0]) for line in ends + paint]
    rows = Rows(size)
    p, alpha = (np.concatenate([line[i] for line in ends + paint]) for i in (0, 1))
    n = rows.across(p, True)
    if ends:
      count = int(rows.last[len(ends) - 1]) + 1
      sign = np.repeat([line[2] for line in ends], size[:len(ends)])
      off = p[:count, None] + (n[:count] * sign[:, None])[:, None] * np.array(look.band_across)[:, None]
      points = R.on_ground(eye, off)
      out.append((points, R.beyond(eye, off[..., 0], points, alpha[:count, None]), np.flatnonzero(rows.within[:count])))
    first = len(self.bands)                       # those have no line
    if first < len(size):
      start = int(rows.first[first])
      size, kerbs = size[first:], len(self.kerbs)
      rows, p, n, alpha = Rows(size), p[start:], n[start:], alpha[start:]
      color = np.repeat(np.array([look.kerb] * kerbs + [line[2] for line in paint], float), size, axis=0)
      share = np.repeat([look.kerb_alpha] * kerbs + [look.line_alpha] * len(paint), size)
      width = np.repeat([look.kerb_m] * kerbs + [look.line_m] * len(paint), size)
      least = np.repeat([R.KERB_MIN_PX] * kerbs + [R.LINE_MIN_PX] * len(paint), size)
      if self.dashed:
        width[-len(self.dashed) * len(self.width):] = np.tile(self.width, len(self.dashed))
      blur = np.minimum(side_blur(aside_speed(scene.motion, p, n)), np.repeat([SIDE_BLUR_MAX_M] * kerbs + [line[3] for line in paint], size))
      points, colors = strands(eye, rows, p, n, width, color, alpha * share, blur, least)
      out.append((points, colors, np.flatnonzero(rows.within)))
    return out


def lines(scene: Scene, eye: R.Sight, solid: Places, drawn: Drawn) -> None:
  """All painted lines along our road."""
  ground, look = scene.ground, eye.look
  mine = {False: [], True: []}
  shaped = bool(ground.courses())
  for line in ground.lines:
    for drawn_as in (line, *line.past):
      alpha = line.seen * line.alpha * ground.known * drawn_as.share
      whole, goes = sum(drawn_as.colors.values()), drawn_as is not line or line.told is None
      color = [sum(look.paint[name][i] * share for name, share in drawn_as.colors.items()) / whole for i in range(3)]
      for style, share in drawn_as.styles.items():
        for aside, dashes in STRANDS[style]:
          if alpha * share > 0.004:
            mine[dashes].append((line.row, aside * R.DOUBLE_M, color, alpha * share, drawn_as.course, goes))
  beside, gaps = ground.beside_now(), ground.open_now()
  for dashes, told in mine.items():
    if not told:
      continue
    if dashes:
      places, share = dash_rows(scene, eye)
      drawn.width = look.dash_line_m * (DASH_THIN + (1.0 - DASH_THIN) * share)
      soft = np.maximum(dash_blur(scene.motion.speed, places.pixel), OPEN_SOFT_M)
    else:
      places, share, soft = solid, 1.0, solid.soft
    share = share * share_left(places.s, gaps, soft)
    row, aside, color, alpha, course, goes = zip(*told, strict=True)
    off = places.seen.along(beside[list(row)]) + np.array(aside)[:, None]
    alpha = np.array(alpha)[:, None]
    if shaped:
      bent, left = courses(course, places.s, places.sharp)
      off = off + bent
      alpha = joined(off, alpha * left, np.array(color), goes)
    p, there = places.seen.beside(off)
    alpha = alpha * share * there * R.aside(eye, off)
    most = [BEND_BLUR_M if one is not None and one.bends else SIDE_BLUR_MAX_M for one in course]
    (drawn.dashed if dashes else drawn.solid).extend(zip(p, alpha, color, most, strict=True))


def kerbs(scene: Scene, eye: R.Sight, solid: Places, drawn: Drawn) -> None:
  """Where our road ends on either side: a thin line and a blurred band behind it. Only the band beside a last line whose kerb is not known."""
  ground = scene.ground
  beside, ends = ground.beside_now(), []
  for i, sign in enumerate((-1.0, 1.0)):
    last = [line for line in ground.lines if line.edge > 0.0 and (line.place > 0) == (i == 1)] if ground.kerb[i] < 1.0 else ()
    if ground.kerb[i] <= 0.0 and not last:
      continue
    left = share_left(solid.s, ground.mouths_now(i), solid.soft)
    if ground.kerb[i] > 0.0:
      ends.append((beside[i], sign, solid.seen.along(ground.kerb_now(i)) * left, drawn.kerbs, None))
    for line in last:
      for look in (line, *line.past):
        alpha = line.edge * line.seen * line.alpha * ground.known * (1.0 - ground.kerb[i]) * left * look.share
        ends.append((beside[line.row], sign, alpha, drawn.bands, look.course))
  if ends:
    off, course = solid.seen.along(np.stack([end[0] for end in ends])), [end[4] for end in ends]
    bent, there_too = courses(course, solid.s, solid.sharp) if any(one is not None for one in course) else (0.0, None)
    p, there = solid.seen.beside(off + bent)
    if there_too is not None:
      there = there * there_too
    for i, (_off, sign, alpha, to, _course) in enumerate(ends):
      to.append((p[i], alpha * there[i], sign))
  end = ground.end_now()
  if end is not None and end[1] > 0.0:                             # the far kerb of the road that ours meets there
    seen = ground.sample(np.array(end[:1]))
    left, right = (float(v[0]) for v in seen.along(beside[:2]))
    left, right = left if ground.kerb[0] > 0.5 else -1.5 * ground.width, right if ground.kerb[1] > 0.5 else 1.5 * ground.width
    drawn.kerbs.append((seen.p + seen.n * np.linspace(left, right, 17)[:, None], np.full(17, end[1] * ground.known), -1.0))


def side_roads(scene: Scene, eye: R.Sight, drawn: Drawn) -> None:
  """The kerbs of the roads that go off to a side, and the yellow lines in their middle."""
  ground, joined = scene.ground, []
  for side in ground.roads.values():
    near, far, _inner = side.seen(ground.now)
    alpha = side.shown * ground.amount * side.told.fade
    if alpha.max() < 0.004:
      continue
    # to which side of the line as it runs the other one is
    d = near[1:] - near[:-1]
    over = far[:-1] - near[:-1]
    right = 1.0 if float((d[:, 0] * over[:, 1] - d[:, 1] * over[:, 0]).sum()) > 0.0 else -1.0
    drawn.kerbs += [(near, alpha, -right), (far, alpha, right)]
    joined += [(near[0], far[0], alpha[0])]
    at = side.told.line_from
    if at < len(near) - 2:
      drawn.solid.append(((near[at:] + far[at:]) * 0.5, alpha[at:], eye.look.paint["yellow"], SIDE_BLUR_MAX_M))
  if ground.joined > 0.0 and len(joined) == 2:
    a, b = joined[0][1], joined[1][1]
    (x, y), (u, v) = b - a, joined[0][0] - a                       # the near side of it is where the road is
    drawn.kerbs.append((np.linspace(a, b, 17), np.full(17, ground.joined * min(joined[0][2], joined[1][2])), -1.0 if x * v - y * u > 0.0 else 1.0))


def road_lines(scene: Scene, eye: R.Sight) -> list[tuple[np.ndarray, np.ndarray, np.ndarray]]:
  """Where our road and the others end, and what lines there are on them."""
  ground, drawn = scene.ground, Drawn()
  if ground.known > 0.0 and len(ground.point):
    solid = solid_rows(scene, eye)
    kerbs(scene, eye, solid, drawn)
  if ground.roads and ground.amount > 0.0:
    side_roads(scene, eye, drawn)
  if ground.known > 0.0 and len(ground.point):
    lines(scene, eye, solid, drawn)
  return drawn.surfaces(scene, eye)


def lane_light(scene: Scene, eye: R.Sight, now: float) -> tuple[np.ndarray, np.ndarray] | None:
  """The light on the lanes to be in, L x R x C: under all that is painted there, and no further than to where our road ends."""
  ground = scene.ground
  lit = ground.lit.now()
  if not lit or ground.known <= 0.0 or not len(ground.point):
    return None
  s = ground.at + eye.grid
  seen = ground.sample(s)
  lane, alpha = (np.array(v, float) for v in zip(*lit, strict=True))
  off = ((lane[:, None] + R.LIGHT_ACROSS) * ground.width)[:, None]                      # L x 1 x C
  k = R.clip((1.0 - seen.bend[:, None] * off - 0.05) / 0.25, 0.0, 1.0)
  p = seen.p[:, None] + seen.n[:, None] * off[..., None]
  along = R.light_along(seen.p[:, 0], now) * seen.clear * ground.known
  end = ground.end_now()
  if end is not None:
    along = along * (1.0 - end[1] * R.smooth(s, end[0] - 4.0, end[0]))
  points = R.on_ground(eye, p)
  light = alpha[:, None, None] * along[:, None] * k * k * (3.0 - 2.0 * k) * R.LIGHT_SOFT * eye.side_fade(points[..., 0])
  return points, R.rgba(ground.lit.color, light)


MARK_ROWS = np.array([0.0, 0.34, 0.66, 1.0])
MARKS_FAR_FADE = (30.0, 74.0)


def marks(scene: Scene, eye: R.Sight) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
  """What is painted on the road: K x 8 x 4 points and colours, one grid for each piece, and which of them lie on our way."""
  ground, look = scene.ground, eye.look
  paint, now = ground.paint, ground.now
  if not len(paint.of) or ground.amount <= 0.0:
    return None
  shown = (ground.amount * paint.shown * paint.left * paint.faint)[paint.of]
  use = shown > 0.004
  if not use.any():
    return None
  piece, of, shown = paint.piece[use], paint.of[use], shown[use]
  off = paint.off[of]
  k = len(piece)
  start = now.seen(np.concatenate([piece[:, :2] + off, piece[:, 5:7] + off])).reshape(2, k, 2)
  c, s = math.cos(now.heading), math.sin(now.heading)
  turn = np.array([[c, s], [-s, c]])
  way, length = np.stack([piece[:, 2:4] @ turn, piece[:, 7:9] @ turn]), np.stack([piece[:, 4], piece[:, 9]])
  # far away nothing of it is seen
  near = start[..., 0].min(axis=0) < MARKS_FAR_FADE[1]
  if not near.any():
    return None
  start, way, length, of, shown, piece = start[:, near], way[:, near], length[:, near], of[near], shown[near], piece[near]
  k = len(piece)
  deep = np.maximum(eye.deep(np.maximum(start[..., 0].mean(axis=0), eye.least)), 1.0)
  pixel = deep * deep / (eye.focal * eye.eye[2])
  hatch = paint.faint[of] < 1.0
  blur = np.where(hatch, HATCH_SOFT_M, min(MARK_BLUR_MAX_M, MARK_STILL_M + MARK_BLUR * abs(scene.motion.speed) * SHUTTER_S))
  soft = np.sqrt(blur * blur + pixel * pixel)
  outer, inner = (length + soft) * 0.5, np.abs(length - soft) * 0.5
  at = outer[..., None] + (inner - outer)[..., None] * MARK_ROWS
  at = np.concatenate([-at, at[..., ::-1]], axis=-1) + length[..., None] * 0.5                     # 2 x K x 8, along each side
  level = MARK_ROWS * MARK_ROWS * (3.0 - 2.0 * MARK_ROWS)
  peak = R.clip(length / soft, MARK_LEAST, 1.0)[..., None] * np.concatenate([level, level[::-1]])
  if hatch.any():                       # where the next one of a rim begins this one does not end: no softness between them, and as strong as both there
    whole = paint.shown
    for end, rows, place in ((0, slice(0, 4), 0.0), (1, slice(4, 8), length)):
      other = paint.beside[of, end]
      on = other >= 0
      if on.any():
        at[:, on, rows] = place if end == 0 else place[:, on, None]
        peak[:, on, rows] = (0.5 + 0.5 * whole[other[on]] / np.maximum(whole[of[on]], 1e-3))[:, None]
  sides = start[:, :, None] + way[:, :, None] * at[..., None]                                          # 2 x K x 8 x 2
  across = sides[1] - sides[0]
  wide = np.maximum(np.hypot(across[..., 0], across[..., 1]), 1e-3)[..., None]
  across = across / wide
  metre = eye.metre(np.maximum(sides[0][..., 0], eye.least))[..., None]
  moved = side_blur(aside_speed(scene.motion, sides[0], across))[..., None]
  moved = np.where(hatch[:, None, None], 0.0, moved)
  rim = np.hypot(moved, FEATHER_PX / metre) * 0.5
  ends = piece[:, 10:12, None, None]
  left, right = rim * ends[:, 0], rim * ends[:, 1]
  into_left, into_right = np.minimum(left, wide * 0.48), np.minimum(right, wide * 0.48)
  p = np.stack([sides[0] - across * left, sides[0] + across * into_left, sides[1] - across * into_right, sides[1] + across * right], axis=2)
  points = R.on_ground(eye, p)
  base = np.array([look.paint.get(color, look.paint["white"]) for color in paint.colors], float)
  colors = np.empty((k, 8, 4, 4))
  colors[..., :3] = base[of][:, None, None]
  a, b = peak[0], peak[1]
  thin = R.clip(wide[..., 0] / np.maximum(2.0 * rim[..., 0], 1e-3), SIDE_LEAST, 1.0) if (moved > 0.05).any() else 1.0
  alpha = np.stack([a * (1.0 - ends[:, 0, 0]), a * 1.0, b * 1.0, b * (1.0 - ends[:, 1, 0])], axis=-1)
  alpha[..., 1:3] *= np.asarray(thin)[..., None]
  colors[..., 3] = (alpha * (shown * R.MARK_ALPHA)[:, None, None] * (1.0 - R.smooth(p[..., 0], *MARKS_FAR_FADE)) * eye.side_fade(points[..., 0]) * 255.0)
  on_way = np.abs(ground.route.beside(p[:, ::7, 1:3, 0]) - p[:, ::7, 1:3, 1]).min(axis=(1, 2)) < look.path_half_m + 0.3
  return points, colors, on_way


def route(scene: Scene, eye: R.Sight, opacity: float, paint=R.WAYS["engaged"]) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
  """The way that we are going to drive: a band from our bumper on that dissolves at its end."""
  ground, look = scene.ground, eye.look
  if opacity <= 0.0 or scene.end is None or ground.route.told is None:
    return None
  end = max(2.0, scene.end.value)
  s = PATH_STEPS ** 1.35 * end
  p, rows = ground.route.at(s), Rows([len(s)])
  n = rows.across(p, True)
  alpha = opacity * scene.way * paint[6] * R.way_left(s / end) * R.smooth(s, -0.1, 0.9)
  stop = ground.end_now()
  if stop is not None and stop[1] > 0.0:
    # where we are about to go over it, it is no end of ours
    x = float(ground.sample(np.array([stop[0]])).p[0, 0])
    alpha = alpha * (1.0 - stop[1] * float(R.smooth(x, *STOP_OVER_M)) * R.smooth(p[:, 0], x - R.PATH_STOP_M, x))
  color = np.array(paint[:3]) + (np.array(paint[3:6]) - np.array(paint[:3])) * R.smooth(p[:, 0], *look.path_near_m)[:, None]
  points, colors = strands(eye, rows, p, n, 2.0 * look.path_half_m, color, alpha, side_blur(aside_speed(scene.motion, p, n)) * 0.5, 4.0)
  # it does not fade towards the horizon as paint does
  colors[..., 3] = alpha[:, None] * RAMP * eye.side_fade(points[..., 0]) * 255.0
  return points, colors, np.arange(len(s) - 1)


def trails(eye: R.Sight, cars: list[tuple[Seen, float, float, float]], color) -> tuple[np.ndarray, np.ndarray] | None:
  """Of cars that go by us fast, (car, half its width, its length, alpha) each: a little of them before and behind them."""
  mine = []
  for car, half, length, alpha in cars:
    t = min(1.0, (abs(car.speed) - TRAIL_MPS[0]) / (TRAIL_MPS[1] - TRAIL_MPS[0]))
    k = t * t * (3.0 - 2.0 * t) * alpha * TRAIL_ALPHA if t > 0.0 else 0.0
    if k > 0.01:
      mine.append((car.x, car.y, car.right, car.ahead, half * 0.9, length, min(TRAIL_MAX_M, abs(car.speed) * TRAIL_S), k))
  if not mine:
    return None
  v = np.array(mine)
  x, y, right, ahead, half, length, reach, k = (v[:, i, None, None] for i in range(8))
  sign = np.where(ahead < 0.0, -1.0, 1.0)            # he is put by his end that is nearer to us
  at = np.array([[0.0, 0.33, 0.66, 1.0]])[..., None]
  level = np.array([1.0, 0.55, 0.2, 0.0])[None, :, None] * np.array([0.0, 1.0, 1.0, 0.0])
  aside = half * np.array([-1.0, -0.6, 0.6, 1.0])
  parts = []
  for base, way in ((0.0, -1.0), (length, 1.0)):
    along = (base + way * at * reach) * sign
    parts.append(np.stack(np.broadcast_arrays(x + along * ahead - aside * right, y + along * right + aside * ahead), axis=-1))
  p = np.concatenate(parts)
  points = eye.project(np.maximum(p[..., 0], eye.least), p[..., 1], 0.55)
  return points, R.rgba(color, np.concatenate([k * level] * 2) * eye.side_fade(points[..., 0]))
